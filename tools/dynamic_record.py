#!/usr/bin/env python3
"""Record what the dynamic-PID scorecard needs from a running stack, to an .npz.

  setpoints (/mobility/wheel_setpoints), measurements (/mobility/joint_states),
  duty (/mobility/effort_cmd), slope diagnostics (/mobility/slope_ff, if published) and
  ground truth (/odom: pitch, roll, body speed; Unity's RoverImu / Gazebo).
Times are the ROS clock (use_sim_time true in lockstep). Stops on Ctrl-C or --duration.

  python3 tools/dynamic_record.py out.npz --duration 120
  python3 tools/dynamic_record.py --analyse out.npz [--baseline base.npz]
"""
import argparse
import json
import math
import os
import sys

import numpy as np


def record(path, duration):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String

    rclpy.init()
    node = Node("dynamic_record", parameter_overrides=[
        Parameter("use_sim_time", Parameter.Type.BOOL, True)])
    data = {k: [] for k in ("sp", "js", "u", "slope", "odom", "slip", "stall")}

    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    def js_cb(key):
        def cb(m):
            vals = m.velocity if key in ("sp", "js") else m.effort
            pos = list(m.position) if key in ("sp", "js") else []
            data[key].append((now(), list(m.name), list(vals), pos))
        return cb
    node.create_subscription(JointState, "/mobility/wheel_setpoints", js_cb("sp"), 50)
    node.create_subscription(JointState, "/mobility/joint_states", js_cb("js"), 50)
    node.create_subscription(JointState, "/mobility/effort_cmd", js_cb("u"), 50)
    node.create_subscription(String, "/mobility/slope_ff",
                             lambda m: data["slope"].append((now(), m.data)), 10)
    node.create_subscription(String, "/mobility/slip",
                             lambda m: data["slip"].append((now(), m.data)), 10)
    node.create_subscription(String, "/mobility/stall",
                             lambda m: data["stall"].append((now(), m.data)), 10)

    def odom_cb(m):
        q = m.pose.pose.orientation
        # pitch (ROS, + = nose down) and roll from the quaternion
        sinp = 2 * (q.w * q.y - q.z * q.x)
        pitch = math.asin(max(-1.0, min(1.0, sinp)))
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        data["odom"].append((now(), pitch, roll, m.twist.twist.linear.x, m.pose.pose.position.x,
                             m.pose.pose.position.z, m.pose.pose.position.y,
                             m.twist.twist.linear.y))
    node.create_subscription(Odometry, "/odom", odom_cb, 50)
    import signal
    import time
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
    t_end = None
    last_n, last_wall = 0, time.monotonic()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if duration and data["js"]:
                t_end = t_end or now() + duration
                if now() > t_end:
                    break
            if len(data["js"]) != last_n:
                last_n, last_wall = len(data["js"]), time.monotonic()
            elif last_n and time.monotonic() - last_wall > 10.0:
                break              # the stack stopped publishing (run over)
    except KeyboardInterrupt:
        pass
    save(path, data)
    node.destroy_node()
    rclpy.try_shutdown()


def save(path, data):
    out = {}
    for key in ("sp", "js", "u"):
        rows = data[key]
        if not rows:
            continue
        names = rows[-1][1]
        out[f"{key}_names"] = np.array(names)
        out[f"{key}_t"] = np.array([r[0] for r in rows])
        out[f"{key}_v"] = np.array([[dict(zip(r[1], r[2])).get(n, np.nan) for n in names]
                                    for r in rows])
        if key != "u":
            out[f"{key}_p"] = np.array([[dict(zip(r[1], r[3])).get(n, np.nan) for n in names]
                                        if r[3] else [np.nan] * len(names) for r in rows])
    if data["odom"]:
        o = np.array(data["odom"])
        for i, k in enumerate(("t", "pitch", "roll", "vx", "x", "z", "y", "vy")):
            out[f"odom_{k}"] = o[:, i]
    if data["slip"]:
        out["slip_t"] = np.array([r[0] for r in data["slip"]])
        out["slip_json"] = np.array([r[1] for r in data["slip"]])
    if data["stall"]:
        out["stall_t"] = np.array([r[0] for r in data["stall"]])
        out["stall_json"] = np.array([r[1] for r in data["stall"]])
    if data["slope"]:
        out["slope_t"] = np.array([r[0] for r in data["slope"]])
        out["slope_json"] = np.array([r[1] for r in data["slope"]])
    np.savez(path, **out)
    print(f"saved {path}: " + ", ".join(f"{k}{np.shape(v)}" for k, v in out.items()))


def drive_metrics(d, t0=None, t1=None):
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "mobility_core"))
    from mobility_core.dynamic import trace_metrics
    names = list(d["js_names"])
    drives = [n for n in names if n.endswith("_drive")]
    t = d["js_t"]
    sel = np.ones(len(t), bool)
    if t0 is not None:
        sel &= t >= t0
    if t1 is not None:
        sel &= t <= t1
    t = t[sel]
    res = {}
    for j in drives:
        y = d["js_v"][sel, names.index(j)]
        sp = np.interp(t, d["sp_t"], d["sp_v"][:, list(d["sp_names"]).index(j)])
        u = np.interp(t, d["u_t"], d["u_v"][:, list(d["u_names"]).index(j)])
        ok = np.isfinite(y) & np.isfinite(sp) & np.isfinite(u)
        res[j] = trace_metrics(t[ok], sp[ok], y[ok], u[ok], scale=0.5 / 0.14985)
        res[j]["dip"] = float(np.max(np.abs(sp[ok] - y[ok]))) * 0.14985
    return res


def ramp_events(path, r=0.14985):
    """Slope runs (scripted_drive sequence slope): wheel-mean speed error around the ramp
    events, from Unity's ground-truth pitch. -> {event: dict(mean, max, rms) in cm/s}, plus
    hold_p95 (parked on the slope) and hill-start rollback (cm)."""
    d = dict(np.load(path))
    names = list(d["js_names"])
    dr = [n for n in names if n.endswith("_drive")]
    t, ot = d["js_t"], d["odom_t"]
    pitch = np.degrees(np.interp(t, ot, d["odom_pitch"]))
    roll = np.degrees(np.interp(t, ot, d["odom_roll"]))
    if np.ptp(roll) > np.ptp(pitch):
        pitch = roll        # side slope, climbing to the right: right side up = roll < 0
    sp = np.stack([np.interp(t, d["sp_t"], d["sp_v"][:, list(d["sp_names"]).index(j)])
                   for j in dr], 1).mean(1)
    y = np.nanmean(np.stack([d["js_v"][:, names.index(j)] for j in dr], 1), 1)
    x = np.interp(t, ot, d["odom_x"])
    e = (sp - y) * r * 100.0

    def first(cond, after):
        idx = np.where(cond & (t > after))[0]
        return t[idx[0]] if len(idx) else None
    out = {}
    sp_abs = np.stack([np.abs(np.interp(t, d["sp_t"], d["sp_v"][:, list(d["sp_names"]).index(j)]))
                       for j in dr], 1).mean(1)
    hold = np.where((sp_abs < 0.05) & (pitch < -0.8 * abs(pitch.min())))[0]
    t_up = first(pitch < -3, 0.0)
    t_dn = first(pitch > 3, (t_up or 0.0) + 1)
    t_bot = first(np.abs(pitch) < 1, (t_dn or 0.0) + 1)
    t_stop = t[hold[0]] if len(hold) else None
    t_start = first(sp > 0.05, t[hold[-1]] - 0.05) if len(hold) else None
    for name, t0 in (("enter_up", t_up), ("stop_on_slope", t_stop), ("hill_start", t_start),
                     ("enter_down", t_dn), ("exit_down", t_bot)):
        if t0 is None:
            continue
        m = (t >= t0) & (t < t0 + 3.0)
        if m.sum() < 3:
            continue
        out[name] = dict(mean=float(np.mean(e[m])), max=float(np.max(np.abs(e[m]))),
                         rms=float(np.sqrt(np.mean(e[m] ** 2))))
        if name == "hill_start":
            out[name]["rollback_cm"] = float((x[m].min() - x[m][0]) * 100.0)
    if len(hold) > 10:
        hm = np.zeros(len(t), bool)
        hm[hold] = True
        hm &= t > t[hold[0]] + 1.0
        # drift: largest body travel inside one parked stretch (ground truth x and y)
        y_ = np.interp(t, ot, d["odom_y"]) if "odom_y" in d else np.zeros_like(x)
        idx = np.where(hm)[0]
        drift = 0.0
        for seg in np.split(idx, np.where(np.diff(idx) > 5)[0] + 1):
            if len(seg) > 1:
                drift = max(drift, float(np.hypot(np.ptp(x[seg]), np.ptp(y_[seg]))))
        out["hold"] = dict(p95=float(np.percentile(np.abs(e[hm]), 95)), drift_cm=drift * 100.0)
    return out


def slip_report(d, r=0.14985, thresh=0.1):
    """Detector vs truth: truth slip = mean wheel ground speed differs from Unity's true
    body speed by more than thresh m/s (wheels straight-ish: compares along x and y)."""
    names = list(d["js_names"])
    dr = [n for n in names if n.endswith("_drive")]
    st = [n.replace("_drive", "_steer") for n in dr]
    t = d["slip_t"]
    wv = np.stack([np.interp(t, d["js_t"], d["js_v"][:, names.index(j)]) for j in dr], 1) * r
    ang = np.stack([np.interp(t, d["js_t"], d["js_p"][:, names.index(j)]) for j in st], 1)
    vx_w, vy_w = (wv * np.cos(ang)).mean(1), (wv * np.sin(ang)).mean(1)
    vx_t = np.interp(t, d["odom_t"], d["odom_vx"])
    vy_t = np.interp(t, d["odom_t"], d["odom_vy"]) if "odom_vy" in d else 0 * vx_t
    raw = np.hypot(vx_w - vx_t, vy_w - vy_t) > thresh
    # sustained for 0.3 s (the wheel-hull ripple alone crosses 0.1 m/s for a moment)
    dtt = float(np.median(np.diff(t))) if len(t) > 1 else 0.1
    n = max(1, int(round(0.3 / dtt)))
    truth = np.array([raw[max(0, k - n + 1):k + 1].all() for k in range(len(raw))])
    det = np.array([json.loads(str(x))["any"] for x in d["slip_json"]])
    stuck = np.array([json.loads(str(x))["stuck"] for x in d["slip_json"]])
    tp, fp, fn = (truth & det).sum(), (~truth & det).sum(), (truth & ~det).sum()
    dt = float(np.median(np.diff(t))) if len(t) > 1 else 0.1
    print(f"  slip truth {truth.sum() * dt:.1f} s, detected {det.sum() * dt:.1f} s: hit "
          f"{tp * dt:.1f} s, missed {fn * dt:.1f} s, false {fp * dt:.1f} s; stuck flagged "
          f"{stuck.sum() * dt:.1f} s; worst truth slip {np.hypot(vx_w - vx_t, vy_w - vy_t).max():.2f} m/s")
    if truth.any():
        t0 = t[np.argmax(truth)]
        td = t[np.argmax(det & (t >= t0 - 0.5))] if (det & (t >= t0 - 0.5)).any() else None
        print(f"  first truth slip at {t0:.1f} s, first detection after it: "
              + (f"{td - t0:+.2f} s" if td is not None else "never"))


def analyse(path, baseline=None):
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "mobility_core"))
    from mobility_core.dynamic import compare
    d = dict(np.load(path))
    m = drive_metrics(d)
    print(f"== {os.path.basename(path)}")
    for j, r in m.items():
        print(f"  {j:9} IAE_n {r['iae_n']:.4f} e_p95 {r['e_p95']:.3f} rad/s  dip {r['dip']:.3f} m/s "
              f"sat {r['sat_frac']:.3f} osc {r['osc_flips_per_s']:.2f}/s chatter {r['chatter']:.4f}")
    if "odom_pitch" in d:
        print(f"  true pitch range {math.degrees(d['odom_pitch'].min()):.1f} .. "
              f"{math.degrees(d['odom_pitch'].max()):.1f} deg, roll "
              f"{math.degrees(d['odom_roll'].min()):.1f} .. "
              f"{math.degrees(d['odom_roll'].max()):.1f} deg; x travelled "
              f"{d['odom_x'].max() - d['odom_x'].min():.2f} m; height gain "
              f"{d['odom_z'].max() - d['odom_z'].min():.2f} m")
    if "slope_json" in d and "odom_pitch" in d:
        est, tru, duty = [], [], []
        for t, s in zip(d["slope_t"], d["slope_json"]):
            j = json.loads(str(s))
            if not j.get("ready"):
                continue
            est.append((j["pitch_deg"], j["roll_deg"]))
            tru.append((math.degrees(np.interp(t, d["odom_t"], d["odom_pitch"])),
                        math.degrees(np.interp(t, d["odom_t"], d["odom_roll"]))))
            duty.append(max(abs(v) for v in j["duty"].values()) if j["duty"] else 0.0)
        if est:
            err = np.abs(np.array(est) - np.array(tru)).max(1)
            print(f"  pitch/roll estimate error (worse of the two): p50 {np.median(err):.2f} p95 "
                  f"{np.percentile(err, 95):.2f} max {err.max():.2f} deg; slope duty max "
                  f"{max(duty):.3f}")
    if "odom_pitch" in d and max(abs(np.degrees(d["odom_pitch"])).max(),
                                 abs(np.degrees(d["odom_roll"])).max()) > 5:
        for k, v in ramp_events(path).items():
            print(f"  {k:14} " + "  ".join(f"{a} {b:+.2f}" for a, b in v.items())
                  + "  (cm/s; cm)")
    if "slip_json" in d and "odom_vx" in d:
        slip_report(d)
    if baseline:
        mb = drive_metrics(dict(np.load(baseline)))
        for j in m:
            c = compare(mb[j], m[j])
            print(f"  vs baseline {j:9} J {c['J']:.2f} ratios "
                  + " ".join(f"{k} {v:.2f}" for k, v in c["ratios"].items())
                  + f" violations {[v[0] for v in c['violations']] or '-'}"
                  + f" accept {c['accept']}")
    return m


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("path")
    ap.add_argument("--duration", type=float, default=0.0)
    ap.add_argument("--analyse", action="store_true")
    ap.add_argument("--baseline", default="")
    a = ap.parse_args()
    if a.analyse:
        analyse(a.path, a.baseline or None)
    else:
        record(a.path, a.duration)
