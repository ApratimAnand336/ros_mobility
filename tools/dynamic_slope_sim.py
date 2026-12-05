#!/usr/bin/env python3
"""Offline harness for the slope feedforward (DYNAMIC_PID.md, step 2). No ROS.

A longitudinal rover model (rigid, no lateral motion) on a terrain profile, with the
stack's own pieces: 4 drive PIDs (mobility_core.pid, gains from unity.yaml), the motor
model, SlopeEstimator + SlopeFeedforward, and a simulated IMU (gyro + specific force with
noise, bias and optional vibration). Feedback reaches the controller through a delay.

Scenarios (all seeded):
  hill      flat -> ramp up -> flat -> ramp down -> flat at constant speed
  stopgo    flat ground, hard starts and stops (the reviewer's worry: fake slope)
  hillstop  drive onto the ramp, stop on it, hold, drive on
  slip      on the ramp, the wheels spin (measured wheel speed 1.6x the true one) for 2 s
Estimator variants:
  base      PID only (today)
  truth     slope ff from the true gravity direction (upper bound)
  naive     ff from accelerometer tilt + gyro, no own-acceleration removal
  comp      ff from SlopeEstimator as designed (own acceleration removed, gated)
Each run is scored with mobility_core.dynamic.scorecard against `base`.

  python3 tools/dynamic_slope_sim.py                 # table of all scenarios x variants
  python3 tools/dynamic_slope_sim.py --kerr 1.3      # k_slope 30 % too high
  python3 tools/dynamic_slope_sim.py --plot out.png  # traces (matplotlib)
"""
import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "mobility_core"))
from mobility_core import MotorParams, PID, PIDGains  # noqa: E402
from mobility_core.dynamic import (G, SlopeEstimator, SlopeEstimatorConfig,  # noqa: E402
                                   SlopeFeedforward, SlopeFFConfig, compare,
                                   k_slope_from_motor, trace_metrics)
from mobility_core.geometry import WheelStation  # noqa: E402
from mobility_core.motor_model import motor_torque  # noqa: E402

DT = 0.005            # physics
CTRL_DT = 0.01        # controller and IMU rate (100 Hz)
STOPGO_ACC = 1.5      # m/s^2, setpoint ramp in the stopgo scenario
STATIONS = [WheelStation("fl", 0.5, 0.4), WheelStation("fr", 0.5, -0.4),
            WheelStation("bl", -0.5, 0.4), WheelStation("br", -0.5, -0.4)]


class Params:
    mass = 107.5                # kg: the Unity URDF total (the real rover: unknown)
    r = 0.14985                 # m, geometry.yaml
    j_wheel = 0.05              # kg m^2 per wheel at the joint (incl. reflected motor)
    viscous = 0.5               # N m s/rad per wheel (JointPlant default)
    coulomb = 1.0               # N m per wheel
    c_rr = 0.03                 # rolling resistance
    fb_delay = 0.03             # s, feedback delay to the controller
    vib = 0.3                   # m/s^2 RMS accelerometer vibration while moving
    gains = dict(kp=0.1, ki=0.6, kd=0.0, kv=0.0625, ks=0.0, i_limit=0.4, hold_i_limit=0.3)


def terrain(kind, deg):
    """-> slope(x) in rad, + = uphill when driving +x. Smooth (0.6 m) transitions."""
    a = math.radians(deg)

    def ramp(x, x0, x1):  # 0 before x0, 1 after x1, smoothstep between
        if x <= x0:
            return 0.0
        if x >= x1:
            return 1.0
        s = (x - x0) / (x1 - x0)
        return s * s * (3 - 2 * s)
    if kind == "flat":
        return lambda x: 0.0
    return lambda x: a * (ramp(x, 3.0, 3.6) - ramp(x, 8.0, 8.6)
                          - ramp(x, 11.0, 11.6) + ramp(x, 16.0, 16.6))


def setpoint_profile(kind):
    """-> (duration, sp(t) in m/s)."""
    if kind == "hill":
        return 30.0, lambda t: min(0.8, 0.8 * t / 1.0)
    if kind == "stopgo":
        # Hard but realistic: the kinematics' limiter ramps speed, here at ACC m/s^2
        # (start and stop), 1.2 m/s cruise, 4 s cycle. Sustained acceleration is what
        # fools a tilt estimate (a short spike fails the |f| ~ G check anyway).
        def sp(t):
            ph = (t - 0.5) % 5.0 if t > 0.5 else -1.0
            if ph < 0:
                return 0.0
            up = min(1.2, STOPGO_ACC * ph)
            down = max(0.0, 1.2 - STOPGO_ACC * (ph - 2.5)) if ph > 2.5 else 1.2
            return min(up, down)
        return 20.0, sp
    if kind == "hillstop":
        def sp(t):
            if t < 1.0:
                return 0.6 * t
            if t < 8.0:
                return 0.6
            if t < 14.0:
                return 0.0
            return 0.6
        return 24.0, sp
    if kind == "slip":
        return 25.0, lambda t: min(0.8, 0.8 * t / 1.0)
    raise ValueError(kind)


def run(scenario, variant, deg=15.0, kerr=1.0, seed=0, P=Params, motor=None):
    rng = np.random.default_rng(seed)
    motor = motor or MotorParams()
    dur, sp_fn = setpoint_profile(scenario)
    slope = terrain("flat" if scenario == "stopgo" else "hill", deg)
    m_eff = P.mass + 4 * P.j_wheel / P.r ** 2
    k_true = k_slope_from_motor(P.mass, P.r, motor)
    pids = [PID(PIDGains(**P.gains)) for _ in range(4)]
    est = SlopeEstimator(SlopeEstimatorConfig(compensate_accel=(variant != "naive")))
    ff = SlopeFeedforward(STATIONS, SlopeFFConfig(k_slope=k_true * kerr if variant != "base"
                                                  else 0.0))
    gyro_bias = rng.normal(5e-5, 1e-5)
    acc_bias = rng.normal(0.005, 0.001, 3)

    x = v = 0.0
    pitch_prev = 0.0
    n_delay = int(round(P.fb_delay / CTRL_DT))
    fb_buf = [0.0] * (n_delay + 1)
    u = [0.0] * 4
    log = {k: [] for k in ("t", "sp", "w", "u", "ff", "sin_true", "sin_est", "x", "integ")}
    steps_per_ctrl = int(round(CTRL_DT / DT))
    t = 0.0
    k = 0
    while t < dur:
        phi = slope(x)
        w = v / P.r
        # physics
        tau = sum(motor_torque(motor, ui, w) for ui in u)
        fric = 4 * (P.viscous * w + (math.copysign(P.coulomb, w) if abs(w) > 1e-3 else 0.0))
        rr = P.c_rr * P.mass * G * math.cos(phi) * (np.sign(v) if abs(v) > 1e-3 else 0.0)
        drive_f = (tau - fric) / P.r
        grav = P.mass * G * math.sin(phi)
        if abs(v) < 1e-3 and abs(drive_f - grav) <= 4 * P.coulomb / P.r + P.c_rr * P.mass * G:
            acc = 0.0
            v = 0.0
        else:
            acc = (drive_f - grav - rr) / m_eff
        v += acc * DT
        x += v * DT
        t += DT
        k += 1
        if k % steps_per_ctrl:
            continue
        # IMU (rover frame; ROS pitch = -slope: nose up on an uphill)
        pitch = -slope(x)
        q = (pitch - pitch_prev) / CTRL_DT
        pitch_prev = pitch
        g_b = (G * math.sin(pitch), 0.0, -G * math.cos(pitch))
        a_b = (acc, 0.0, -q * v)
        vib = P.vib if abs(v) > 0.05 else 0.0
        f = [a_b[i] - g_b[i] + acc_bias[i] + rng.normal(0, 0.017) + rng.normal(0, vib)
             for i in range(3)]
        gyro = (rng.normal(0, 2e-4), q + gyro_bias + rng.normal(0, 2e-4), rng.normal(0, 2e-4))
        # measured wheel speed (wheels spin during the slip window)
        w_meas_now = w
        slipping = scenario == "slip" and 9.0 <= t < 11.0
        if slipping:
            w_meas_now = 1.6 * w + 1.0
        fb_buf.append(w_meas_now)
        w_meas = fb_buf.pop(0)
        est.update(CTRL_DT, gyro, f, v_body=(w_meas * P.r, 0.0),
                   slipping=False)   # no slip detector yet: worst case (see --slipflag)
        if variant == "truth":
            g_use = g_b
        elif variant == "base":
            g_use = None
        else:
            g_use = est.g
        extra = ff.compute(g_use, {s.name: 0.0 for s in STATIONS}, CTRL_DT)
        sp_w = sp_fn(t) / P.r
        u = [pids[i].update(sp_w, w_meas, CTRL_DT, u_add=extra[STATIONS[i].name])
             for i in range(4)]
        log["t"].append(t); log["sp"].append(sp_w); log["w"].append(w)
        log["u"].append(u[0]); log["ff"].append(extra["fl"]); log["x"].append(x)
        log["sin_true"].append(math.sin(slope(x)))
        log["sin_est"].append(-est.g[0] / G if est.ready else 0.0)
        log["integ"].append(pids[0].integral)
    return {k: np.asarray(v_) for k, v_ in log.items()}


def score(lg):
    return trace_metrics(lg["t"], lg["sp"], lg["w"], lg["u"], integral=lg["integ"],
                         i_limit=Params.gains["i_limit"], scale=0.8 / Params.r)


def extra_stats(lg, scenario):
    s = {}
    err = lg["sp"] - lg["w"]
    # speed dip: worst |error| while the setpoint has been constant for 1 s (disturbance
    # effect only, not setpoint steps)
    t, sp = lg["t"], lg["sp"]
    steady = np.zeros(len(t), bool)
    last_change = 0.0
    for k in range(1, len(t)):
        if abs(sp[k] - sp[k - 1]) > 1e-9:
            last_change = t[k]
        steady[k] = t[k] - last_change > 1.0
    s["max_dip"] = float(np.max(np.abs(err[steady]))) * Params.r if steady.any() else math.nan
    flat = np.abs(lg["sin_true"]) < 1e-6
    s["fake_sin_flat"] = float(np.max(np.abs(lg["sin_est"][flat]))) if flat.any() else math.nan
    s["ff_flat_max"] = float(np.max(np.abs(lg["ff"][flat]))) if flat.any() else math.nan
    s["est_err_p95"] = float(np.percentile(np.abs(lg["sin_est"] - lg["sin_true"]), 95))
    if scenario == "hillstop":
        hold = (lg["t"] > 9.0) & (lg["t"] < 14.0)
        s["hold_drift_m"] = float(np.ptp(lg["x"][hold])) if hold.any() else math.nan
    return s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--deg", type=float, default=15.0)
    ap.add_argument("--kerr", type=float, default=1.0, help="k_slope error factor")
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--scenarios", default="hill,stopgo,hillstop,slip")
    ap.add_argument("--plot", default="")
    ap.add_argument("--acc", type=float, default=1.5, help="stopgo ramp, m/s^2")
    a = ap.parse_args()
    global STOPGO_ACC
    STOPGO_ACC = a.acc
    variants = ["base", "truth", "naive", "comp"]
    print(f"slope {a.deg} deg, k_slope x{a.kerr}, {a.seeds} seeds, "
          f"mass {Params.mass} kg, fb delay {Params.fb_delay * 1e3:.0f} ms")
    hdr = f"{'scenario':9} {'variant':6} {'J':>5} {'IAE':>5} {'lag':>5} {'chat':>5} " \
          f"{'dip m/s':>7} {'fakeSin':>7} {'ffFlat':>6} {'estErr':>6} {'hold m':>6} viol"
    print(hdr)
    traces = {}
    for sc in a.scenarios.split(","):
        for va in variants:
            Js, rows = [], []
            for seed in range(a.seeds):
                base = run(sc, "base", a.deg, a.kerr, seed)
                lg = base if va == "base" else run(sc, va, a.deg, a.kerr, seed)
                mb, mc = score(base), score(lg)
                c = compare(mb, mc)
                Js.append(c["J"])
                rows.append((c, extra_stats(lg, sc)))
                if seed == 0:
                    traces[(sc, va)] = lg
            c, ex = rows[0]
            r = c["ratios"]
            print(f"{sc:9} {va:6} {np.mean(Js):5.2f} {r.get('iae', 1):5.2f} "
                  f"{r.get('lag', float('nan')):5.2f} {r.get('chatter', 1):5.2f} "
                  f"{ex['max_dip']:7.3f} {ex['fake_sin_flat']:7.3f} {ex['ff_flat_max']:6.3f} "
                  f"{ex['est_err_p95']:6.3f} {ex.get('hold_drift_m', float('nan')):6.3f} "
                  f"{','.join(v[0] for v in c['violations']) or '-'}")
    if a.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        scs = a.scenarios.split(",")
        fig, ax = plt.subplots(3, len(scs), figsize=(5 * len(scs), 9), squeeze=False)
        for j, sc in enumerate(scs):
            for va in variants:
                lg = traces[(sc, va)]
                ax[0][j].plot(lg["t"], lg["w"] * Params.r, label=va)
                ax[1][j].plot(lg["t"], lg["sin_est"] if va in ("naive", "comp")
                              else lg["sin_true"], label=va)
                ax[2][j].plot(lg["t"], lg["ff"], label=va)
            ax[0][j].plot(lg["t"], lg["sp"] * Params.r, "k--", lw=0.8, label="sp")
            ax[0][j].set_title(f"{sc}: speed m/s")
            ax[1][j].set_title("sin(slope): truth / estimate")
            ax[2][j].set_title("slope duty (fl)")
            ax[0][j].legend(fontsize=7)
        fig.tight_layout()
        fig.savefig(a.plot, dpi=90)
        print("plot:", a.plot)


if __name__ == "__main__":
    main()
