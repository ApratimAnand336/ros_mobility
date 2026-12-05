#!/usr/bin/env python3
"""Offline stress test of the standalone ADRC (mobility_core.dynamic.eso) against today's
PID, on one drive loop and one steer loop, across delay, feedback rate, b0 error and the
two bandwidths. No ROS. Honest by design: the plant has what hurts the ESO (Coulomb
friction / steering scrub, back-EMF the ESO must learn as "disturbance", sample-and-hold
feedback, pure delay, duty clamp), and the PID baseline uses Unity's own gains.

Plants (motor model as in Unity's MobilityBridge):
  drive: one wheel carrying a quarter of the 107.5 kg rover, J 0.65 kg m^2, viscous 0.5,
         Coulomb 1 N m; true b0 = stall torque / J ~ 111 rad/s^2 per duty.
         Scenario: speed steps 0 -> 3 -> -2 rad/s, then a 25-deg-slope load step (16.6 N m)
         while holding 3 rad/s, then the load released.
  steer: J 0.29, Coulomb scrub 20 N m (~0.14 duty), true b0 ~ 500 rad/s^2 per duty.
         Scenario: angle steps 0 -> 0.5 -> -0.5 -> 0 rad, a ramp, then a parked hold.

Stability verdict per run: UNSTABLE if the error diverges or oscillates (> 4 sign flips/s
of the error beyond the noise band while the setpoint is steady, or |error| still above
50 % of the step 1 s after it); else the IAE is compared with the PID baseline.

  python3 tools/eso_sim.py                 # full sweep tables (drive, steer)
  python3 tools/eso_sim.py --loop drive --delay 0.03 --hold 0.05
"""
import argparse
import itertools
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "mobility_core"))
from mobility_core import JointPlant, MotorParams, PID, PIDGains, PlantParams  # noqa: E402
from mobility_core.dynamic import (ADRC, ADRCGains, DisturbanceObserver,  # noqa: E402
                                   ESOAddConfig, trace_metrics)

CTRL_DT = 0.01
PHYS_DT = 0.001
PLANTS = {
    "drive": (MotorParams(gear_ratio=50.0, max_torque=300.0),
              PlantParams(inertia=0.65, viscous=0.5, coulomb=1.0)),
    "steer": (MotorParams(gear_ratio=100.0, max_torque=150.0),
              PlantParams(inertia=0.29, viscous=0.5, coulomb=20.0)),
}
PID_GAINS = {
    "drive": PIDGains(kp=0.1, ki=0.6, kv=0.0625, i_limit=0.4, hold_i_limit=0.3),
    "steer": PIDGains(kp=5.5, ki=1.0, kd=0.04, kr=0.15, i_limit=0.3, deadzone=0.002,
                      angular=True),
}


def true_b0(loop):
    m, p = PLANTS[loop]
    return m.gear_ratio * m.kt * m.v_bus / m.resistance / p.inertia


def scenario(loop):
    if loop == "drive":
        def sp(t):
            return 0.0 if t < 0.5 else 3.0 if t < 4.0 else -2.0 if t < 7.0 else 3.0
        def load(t):
            return -16.6 if 10.0 <= t < 13.0 else 0.0
        return 16.0, sp, load
    def sp(t):
        if t < 0.5: return 0.0
        if t < 3.0: return 0.5
        if t < 5.5: return -0.5
        if t < 8.0: return 0.0
        if t < 10.0: return 0.4 * (t - 8.0) / 2.0 * 2   # ramp to 0.4 rad over 2 s
        return 0.4
    return 14.0, sp, (lambda t: 0.0)


def run(loop, ctrl, delay=0.0, hold=0.01, seed=0, noise=None):
    rng = np.random.default_rng(seed)
    motor, pp = PLANTS[loop]
    plant = JointPlant(motor, pp)
    dur, sp_fn, load_fn = scenario(loop)
    noise = (0.02 if loop == "drive" else 0.0005) if noise is None else noise
    n_delay = int(round(delay / CTRL_DT))
    buf = []
    held, next_sample = 0.0, 0.0
    u = 0.0
    steps = int(round(CTRL_DT / PHYS_DT))
    log = {k: [] for k in ("t", "sp", "y", "u")}
    t = 0.0
    sp_prev = sp_fn(0.0)
    while t < dur:
        for _ in range(steps):
            plant.step(u, PHYS_DT, load_torque=load_fn(t))
            t += PHYS_DT
        y_true = plant.vel if loop == "drive" else plant.pos
        if t + 1e-9 >= next_sample:          # sensor sample-and-hold at 1/hold Hz
            held = y_true + rng.normal(0, noise)
            next_sample += hold
        buf.append(held)
        y_meas = buf[-1 - n_delay] if len(buf) > n_delay else buf[0]
        sp = sp_fn(t)
        sp_rate = (sp - sp_prev) / CTRL_DT
        sp_prev = sp
        u = ctrl.update(sp, y_meas, CTRL_DT, setpoint_rate=sp_rate)
        log["t"].append(t); log["sp"].append(sp); log["y"].append(y_true); log["u"].append(u)
        if not math.isfinite(u) or abs(y_true) > 1e4:
            break
    return {k: np.asarray(v) for k, v in log.items()}


def verdict(lg, loop):
    t, sp, y, u = lg["t"], lg["sp"], lg["y"], lg["u"]
    if len(t) < 10 or not np.all(np.isfinite(y)):
        return "DIVERGED", {}
    scale = 3.0 if loop == "drive" else 0.5
    m = trace_metrics(t, sp, y, u, scale=scale, band=0.05 * scale)
    e = np.abs(sp - y)
    late = e[t > t[-1] - 1.0]
    bad = []
    if m["osc_flips_per_s"] == m["osc_flips_per_s"] and m["osc_flips_per_s"] > 4:
        bad.append(f"osc {m['osc_flips_per_s']:.1f}/s")
    tol = 0.3 if loop == "drive" else 0.05          # rad/s ; rad (~3 deg)
    if late.max() > tol:
        bad.append(f"off {late.max():.2f}")
    # load rejection (drive): IAE while the slope load acts and 1 s after
    if loop == "drive":
        w = (t >= 10.0) & (t < 14.0)
        m["iae_load"] = float(np.sum(e[w]) * CTRL_DT)
    if m["sat_frac"] > 0.3:
        bad.append(f"sat {m['sat_frac']:.0%}")
    return ("UNSTABLE " + ", ".join(bad)) if bad else "ok", m


def true_tau(loop):
    m, p = PLANTS[loop]
    damping = m.gear_ratio ** 2 * m.kt * m.ke / m.resistance + p.viscous
    return p.inertia / damping


class PidEso:
    """Today's PID (ki scaled) + the ESO add-on, as in WheelController."""

    def __init__(self, loop, wo, b0_err, ki_scale):
        import dataclasses
        g = PID_GAINS[loop]
        self.pid = PID(dataclasses.replace(g, ki=g.ki * ki_scale))
        self.obs = DisturbanceObserver(ESOAddConfig(
            order=1 if loop == "drive" else 2, b0=true_b0(loop) * b0_err,
            tau=true_tau(loop), wo=wo, angular=(loop == "steer")))
        self.u = 0.0

    def update(self, sp, y, dt, setpoint_rate=0.0):
        ua = self.obs.update(y, self.u, dt)
        self.u = self.pid.update(sp, y, dt, setpoint_rate=setpoint_rate, u_add=ua)
        return self.u


def sweep_addon(loop, links, wos, b0_errs, ki_scales):
    print(f"\n== {loop} PID + ESO add-on (model-assisted: b0 {true_b0(loop):.0f}, tau "
          f"{true_tau(loop) * 1e3:.0f} ms); cell = 'ok' + IAE ratio vs PID alone"
          + (" (whole run / load step)" if loop == "drive" else "") + "; X = unstable")
    for delay, hold in links:
        base_lg = run(loop, make(loop, "pid"), delay, hold)
        bv, bm = verdict(base_lg, loop)
        print(f"-- link: delay {delay * 1e3:.0f} ms, feedback every {hold * 1e3:.0f} ms;"
              f"  PID alone: {bv}, IAE {bm.get('iae', float('nan')):.3f}")
        print("   b0x  ki x " + "".join(f"{f'wo {w:g}':>16}" for w in wos))
        for b0e, ks in itertools.product(b0_errs, ki_scales):
            cells = []
            for wo in wos:
                v, m = verdict(run(loop, PidEso(loop, wo, b0e, ks), delay, hold), loop)
                if v == "ok" and bm:
                    c = f"ok {m['iae'] / bm['iae']:.2f}"
                    if loop == "drive":
                        c += f"/{m['iae_load'] / bm['iae_load']:.2f}"
                    cells.append(c)
                elif v == "ok":
                    cells.append(f"ok {m['iae']:.2f}")
                else:
                    cells.append(v.replace("UNSTABLE ", "X ")[:15])
            print(f"   {b0e:<4g} {ks:<5g}" + "".join(f"{c:>16}" for c in cells))


def make(loop, kind, wc=None, wo=None, b0_err=1.0):
    if kind == "pid":
        import dataclasses
        return PID(dataclasses.replace(PID_GAINS[loop]))
    return ADRC(ADRCGains(order=1 if loop == "drive" else 2, b0=true_b0(loop) * b0_err,
                          wc=wc, wo=wo, angular=(loop == "steer")))


def sweep(loop, links, wcs, wo_ratios, b0_errs):
    print(f"\n== {loop}: true b0 {true_b0(loop):.0f}; cell = 'ok' + IAE ratio vs today's PID"
          + (" (whole run / load step)" if loop == "drive" else "")
          + ", < 1 better; X = unstable (osc = oscillation, off = not settled, sat)")
    for delay, hold in links:
        base_lg = run(loop, make(loop, "pid"), delay, hold)
        bv, bm = verdict(base_lg, loop)
        print(f"-- link: delay {delay * 1e3:.0f} ms, feedback every {hold * 1e3:.0f} ms;"
              f"  PID: {bv}, IAE {bm.get('iae', float('nan')):.3f}")
        if bv != "ok":
            bm = dict(bm)
        hdr = "   b0x  wc\\wo " + "".join(f"{f'{r:g}x':>16}" for r in wo_ratios)
        print(hdr)
        for b0e, wc in itertools.product(b0_errs, wcs):
            cells = []
            for r in wo_ratios:
                v, m = verdict(run(loop, make(loop, "adrc", wc, wc * r, b0e), delay, hold), loop)
                if v == "ok":
                    c = f"ok {m['iae'] / bm['iae']:.2f}"
                    if loop == "drive":
                        c += f"/{m['iae_load'] / bm['iae_load']:.2f}"
                    cells.append(c)
                else:
                    cells.append(v.replace("UNSTABLE ", "X ")[:15])
            print(f"   {b0e:<4g} {wc:<6g}" + "".join(f"{c:>16}" for c in cells))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--loop", default="drive,steer")
    ap.add_argument("--addon", action="store_true", help="PID + ESO add-on sweep")
    a = ap.parse_args()
    links = [(0.0, 0.01), (0.03, 0.01), (0.03, 0.05), (0.08, 0.05)]
    if a.addon:
        for loop in a.loop.split(","):
            sweep_addon(loop, links, [5, 10, 20, 40, 80], [0.5, 1.0, 2.0], [1.0, 0.25])
        return
    for loop in a.loop.split(","):
        wcs = [5, 10, 20] if loop == "drive" else [4, 8, 16]
        sweep(loop, links, wcs, [2, 4, 8], [0.5, 1.0, 2.0])


if __name__ == "__main__":
    main()
