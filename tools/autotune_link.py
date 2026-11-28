#!/usr/bin/env python3
"""Link analysis of an autotune run whose u/y came from the plant's side (stamped).

Run the tuner with u from the plant's echo of the duty it APPLIED and y from the plant's
stamped feedback (Unity: u_topic /unity/controller_state, y_topic /unity/joint_states;
rover: the MCU's echo + stamped encoder data, once the elec side provides them). The node
then also logs what ROS sent (/mobility/effort_cmd) and what the controller saw
(/mobility/joint_states). This tool compares the two views per joint:

  plant fit      applied u -> stamped y, on the plant's clock: the plant WITHOUT the link
  end-to-end fit sent u    -> seen y,    on the ROS clock:   what the controller lives with
  link delay     = end-to-end delay - plant delay   (round trip through the link)
  feedback jitter: (arrival - stamp) - min over all messages: how late each sample is
                 beyond the fastest one, and how bursty the delivery is

  python3 tools/autotune_link.py ~/.ros/mobility_autotune/autotune_unity_<stamp>.npz
"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..",
                                "mobility_core"))
from mobility_core.tuning import sysid  # noqa: E402

TS = 0.01


def series(d, key, off, foreign):
    a = d[key].copy() if key in d.files else np.zeros((0, 2))
    if foreign and len(a):
        a[:, 0] += off
    return a


def fit(kind, u, y, r, t0, t1):
    su = (u[:, 0] >= t0) & (u[:, 0] <= t1)
    sy = (y[:, 0] >= t0) & (y[:, 0] <= t1)
    if su.sum() < 50 or sy.sum() < 50:
        return None
    g = sysid.make_grid(u[su, 0], y[sy, 0], TS)
    ug = sysid.resample(u[su, 0], u[su, 1], g)
    yg = sysid.resample(y[sy, 0], y[sy, 1], g)
    rg = None
    if kind == "integrating":
        yg = np.unwrap(yg)
        if r is not None and len(r):
            sr = (r[:, 0] >= t0) & (r[:, 0] <= t1)
            if sr.sum() >= 50:
                rg = sysid.resample(r[sr, 0], r[sr, 1], g)
    try:
        return sysid.fit(kind, ug, yg, TS, max_delay=0.3, rate=rg)
    except ValueError:
        return None


def main(path):
    d = np.load(path)
    rep = json.load(open(path[:-4] + ".json"))
    off = float(d["clock_offset"][0])
    fu, fy = (bool(x) for x in d["foreign"])
    print(f"## {os.path.basename(path)} ({rep['domain']}): u on "
          f"{'plant' if fu else 'ROS'} clock, y on {'plant' if fy else 'ROS'} clock")
    for sig in ("u", "y"):
        a = d[f"arrivals_{sig}"] if f"arrivals_{sig}" in d.files else np.zeros((0, 2))
        if len(a) > 10:
            lat = (a[:, 0] - a[:, 1]) - np.min(a[:, 0] - a[:, 1])
            gaps = np.diff(a[:, 0])
            print(f"   {sig} delivery: {len(a)} msgs, lateness beyond the fastest: "
                  f"median {np.median(lat) * 1e3:.0f} ms, p95 {np.percentile(lat, 95) * 1e3:.0f} "
                  f"ms, max {lat.max() * 1e3:.0f} ms; "
                  f"{100 * np.mean(gaps < 0.002):.0f} % arrive < 2 ms after the previous (bursts)")
    # How often the controller actually produced a new duty (ROS side, effort_cmd).
    uc = d["fl_drive/uc"] if "fl_drive/uc" in d.files else np.zeros((0, 2))
    if len(uc) > 10:
        gaps = np.diff(uc[:, 0])
        print(f"   controller output: {len(uc)} msgs, interval median {np.median(gaps) * 1e3:.0f} "
              f"ms, p95 {np.percentile(gaps, 95) * 1e3:.0f} ms")
    phases = d["phases"]
    names = {0: ("drive", "fopdt"), 1: ("steer", "integrating")}
    for k, (t0, t1) in enumerate(phases):
        loop, kind = names.get(k, ("?", "fopdt"))
        print(f"   -- {loop} identification window {t1 - t0:.1f} s")
        joints = [x for x in rep["joints"] if x.endswith(f"_{loop}")] or \
            [f"{w}_{loop}" for w in ("fl", "fr", "bl", "br")]
        if loop == "drive":
            # On the ground the 4 wheels are one plant: fit the common mode (mean of the 4),
            # as the tuner does (drive_common_mode).
            for name, ku, ky, fclk in (("plant", "u", "y", (fu, fy)),
                                       ("end-to-end", "uc", "yr", (False, False))):
                us = [series(d, f"{j}/{ku}", off, fclk[0]) for j in joints]
                ys = [series(d, f"{j}/{ky}", off, fclk[1]) for j in joints]
                if min(len(a) for a in us + ys) < 50:
                    print(f"   common mode {name}: no data")
                    continue
                g = np.arange(max(a[0, 0] for a in us + ys), min(a[-1, 0] for a in us + ys),
                              TS)
                um = np.mean([sysid.resample(a[:, 0], a[:, 1], g) for a in us], axis=0)
                ym = np.mean([sysid.resample(a[:, 0], a[:, 1], g) for a in ys], axis=0)
                m = fit("fopdt", np.column_stack([g, um]), np.column_stack([g, ym]), None,
                        t0, t1)
                print(f"   common mode {name:10s}: " + ("no fit" if m is None else
                      f"K {m.K:5.2f} tau {m.tau * 1e3:4.0f} ms delay {m.theta * 1e3:4.0f} ms "
                      f"R2 {m.r2:.2f}"))
        for j in joints:
            plant = fit(kind, series(d, f"{j}/u", off, fu), series(d, f"{j}/y", off, fy),
                        series(d, f"{j}/r", off, fy), t0, t1)
            e2e = fit(kind, series(d, f"{j}/uc", off, False), series(d, f"{j}/yr", off, False),
                      series(d, f"{j}/rr", off, False), t0, t1)

            def desc(m):
                return "no fit" if m is None else (f"K {m.K:5.2f} tau {m.tau * 1e3:4.0f} ms "
                                                   f"delay {m.theta * 1e3:4.0f} ms R2 {m.r2:.2f}")
            link = "" if plant is None or e2e is None else \
                f" | link delay {1e3 * (e2e.theta - plant.theta):+.0f} ms"
            print(f"   {j:9s} plant: {desc(plant)} | end-to-end: {desc(e2e)}{link}")


if __name__ == "__main__":
    for f in sys.argv[1:]:
        main(f)
