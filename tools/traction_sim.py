#!/usr/bin/env python3
"""Offline harness for the CBF filter's TRACTION rule (mobility_core/dynamic/cbf.py,
docs/DYNAMIC_PID.md section 11). No ROS.

One drive wheel carrying a quarter of the rover, with a real tyre: the ground pushes back
with  F = N mu_peak f(slip)  where f rises to a peak at slip lambda* and falls past it
(Pacejka-like), so past the peak more torque gives LESS push. On sand the wheel also digs
in: sinkage grows while it spins, and sinkage adds rolling resistance (that is how a rover
gets bogged). The rover body is a separate mass, so wheel speed and ground speed differ.

The real WheelController + PID + CbfFilter run on it, with the traction rule ON or OFF.
The ground speed the rule needs comes from a stand-in for the slip detector's reference:
the true body speed + noise + a slowly drifting bias (the IMU integration).

  terrains: hard (mu 0.8, peak slip 0.10), gravel (0.6, 0.20), sand (0.5, 0.30, digs),
            slippery patch (0.15 on hard ground)
  slopes 0-20 deg; commands climb, stop-go (hill starts), hard (full-speed steps)

Per case, traction ON vs OFF: distance made good, time spent slipping past the peak,
final sinkage, roll-back, and (normal grip) how often the rule held the wheel back while
it was NOT slipping (false limiting) and how much later the rover arrived.

  python3 tools/traction_sim.py --n 300
"""
import argparse
import math
import os
import random
import sys
from multiprocessing import Pool

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..",
                                "mobility_core"))
from mobility_core import MotorParams, PIDGains  # noqa: E402
from mobility_core.controller import WheelController  # noqa: E402
from mobility_core.dynamic import CbfConfig, CbfFilter, MotorElec  # noqa: E402

DT = 0.005
M, R_W, G = 107.5, 0.15, 9.80665
M_Q = M / 4                                  # quarter rover
J_W = 0.3                                    # kg m^2, wheel + motor reflected
DRIVE = PIDGains(kp=0.3, ki=1.0, kv=0.0625, ks=0.03, i_limit=0.5, hold_i_limit=0.3)
RAMP = 5.5                                   # rad/s^2, swerve_kinematics' speed ramp
TERRAIN = {   # mu_peak, lambda_peak, digs, rolling resistance
    "hard": (0.8, 0.10, False, 0.02),
    "gravel": (0.6, 0.20, False, 0.04),
    "sand": (0.5, 0.30, True, 0.06),
    "patch": (0.15, 0.10, False, 0.02),
}


def tyre(slip, mu, lam):
    """Normalised push f(slip) in [-1, 1]: rises to 1 at lam, falls to ~0.6 at large slip."""
    x = slip / lam
    return math.copysign(min(1.0, abs(x)) if abs(x) <= 1.0 else
                         max(0.6, 1.0 - 0.4 * (abs(x) - 1.0) / 3.0), x)


def make_case(rng):
    c = dict(seed=rng.randrange(1 << 30))
    c["terrain"] = rng.choice(["hard", "hard", "gravel", "sand", "sand", "patch"])
    c["slope"] = rng.choice([0.0, 0.0, 5.0, 10.0, 15.0, 20.0])
    if c["terrain"] in ("sand", "patch"):
        c["slope"] = min(c["slope"], 15.0)
    c["kind"] = rng.choice(["climb", "stopgo", "hard"])
    c["v"] = rng.uniform(1.5, 4.0)           # rad/s (0.2-0.6 m/s)
    c["v_bus"] = rng.uniform(21.0, 26.0)
    c["r_scale"] = rng.uniform(0.8, 1.25)
    c["noise"] = rng.choice([0.0, 0.03, 0.08])
    c["ref_noise"] = rng.choice([0.02, 0.05])   # m/s, ground-speed reference noise
    c["ref_drift"] = rng.choice([0.0, 0.02, 0.05])  # m/s per s, reference bias drift
    return c


def profile(kind, rng, v):
    if kind == "climb":
        return [(1.0, 0.0), (12.0, v), (2.0, 0.0)]
    if kind == "stopgo":
        out = [(0.5, 0.0)]
        for _ in range(3):
            out += [(rng.uniform(2.5, 4.0), v), (rng.uniform(1.0, 2.0), 0.0)]
        return out
    return [(0.5, 0.0), (4.0, v), (0.5, 0.0), (4.0, v), (2.0, 0.0)]   # hard: unramped


def run_case(c, traction, cfg_over=None):
    rng = random.Random(c["seed"])
    mu, lam, digs, crr = TERRAIN[c["terrain"]]
    real = MotorParams(gear_ratio=50.0, v_bus=c["v_bus"], resistance=0.5 * c["r_scale"])
    nom = MotorParams(gear_ratio=50.0)
    j_eff = J_W + M_Q * R_W ** 2
    b0 = nom.kt * 50.0 * nom.v_bus / (nom.resistance * j_eff)
    a = (nom.kt * nom.ke * 50.0 ** 2 / nom.resistance + 0.5) / j_eff
    cfg = dict(b0=b0, a=a, traction=traction)
    cfg.update(cfg_over or {})
    guard = CbfFilter({"fl_drive": MotorElec(gear_ratio=50.0)}, CbfConfig(**cfg))
    ctl = WheelController(["fl"], PIDGains(kp=3), PIDGains(**vars(DRIVE)), stall_guard=guard)
    th = math.radians(c["slope"])
    N = M_Q * G * math.cos(th)
    prof = profile(c["kind"], rng, c["v"])
    ramped = c["kind"] != "hard"
    T = sum(d for d, _ in prof)
    ends, acc = [], 0.0
    for d, _ in prof:
        acc += d
        ends.append(acc)
    w = v = x = 0.0                          # wheel rad/s, body m/s, body position m
    sink = 0.0
    bias = 0.0
    sp, k = 0.0, 0
    res = dict(x=0.0, slip_t=0.0, sink=0.0, back=0.0, bind_grip=0, grip_steps=0, steps=0,
               slip_hold=False, t_reach=None)
    t = 0.0
    ctl_every = 2                            # controller at 100 Hz, physics at 200 Hz
    u = 0.0
    n = 0
    while t < T:
        while k < len(prof) - 1 and t >= ends[k]:
            k += 1
        target = prof[k][1]
        if n % ctl_every == 0:
            dtc = DT * ctl_every
            sp = (min(target, sp + RAMP * dtc) if target > sp else max(target, sp - RAMP * dtc)) \
                if ramped else target
            # the slip detector re-syncs its reference to the wheels while they grip
            # (ref_tau 0.3 s) and integrates the IMU (drifting) only while they slip
            vw_ = w * R_W
            if abs(vw_ - v) / max(abs(v), abs(vw_), 0.2) < lam:
                bias *= math.exp(-dtc / 0.3)
            else:
                bias += rng.gauss(0.0, c["ref_drift"] * math.sqrt(dtc))
            ground = (v + bias + rng.gauss(0.0, c["ref_noise"])) / R_W
            guard.set_ground({"fl_drive": ground})
            meas = w + rng.gauss(0.0, c["noise"])
            u = ctl.update({"fl_steer": 0.0, "fl_drive": sp}, {"fl_steer": 0.0},
                           {"fl_steer": 0.0, "fl_drive": meas}, dtc)["fl_drive"]
            g = guard.j["fl_drive"]
            res["steps"] += 1
            vw = w * R_W
            sl = (vw - v) / max(abs(v), abs(vw), 0.2)
            if abs(sl) < 0.5 * lam and abs(sp) > 0.2:
                res["grip_steps"] += 1
                if g.trac_bind:
                    res["bind_grip"] += 1
            res["slip_hold"] |= g.slip_hold
        # physics
        vw = w * R_W
        sl = (vw - v) / max(abs(v), abs(vw), 0.05)
        on_patch = c["terrain"] == "patch" and 1.0 <= x < 2.5
        mu_here, lam_here = (mu, lam) if (c["terrain"] != "patch" or on_patch) else (0.8, 0.10)
        F = N * mu_here * tyre(sl, mu_here, lam_here)
        tau_m = real.gear_ratio * real.kt * (max(-1, min(1, u)) * real.v_bus
                                             - real.ke * real.gear_ratio * w) / real.resistance
        tau_m -= 0.5 * w                     # viscous
        w += DT * (tau_m - F * R_W) / J_W
        res_force = (crr + 0.8 * sink) * N * (1 if v > 0 else -1 if v < 0 else 0)
        if abs(v) < 1e-3 and abs(F - M_Q * G * math.sin(th)) < (crr + 0.8 * sink) * N:
            res_force = F - M_Q * G * math.sin(th)        # static: rolling resistance holds
        v += DT * (F - M_Q * G * math.sin(th) - res_force) / M_Q
        x += v * DT
        if digs and abs(sl) > lam:
            sink = min(0.5, sink + DT * 0.04 * (abs(sl) - lam) * abs(w) * R_W / 0.1)
        if abs(vw - v) / max(abs(v), abs(vw), 0.2) > lam_here * 1.5 and abs(sp) > 0.2:
            res["slip_t"] += DT
        res["back"] = max(res["back"], -x)
        t += DT
        n += 1
    res.update(x=x, sink=sink)
    return res


def _job(args):
    c, cfg_over = args
    return c, run_case(c, False), run_case(c, True, cfg_over)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=300)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--cfg", default="", help="CbfConfig overrides k=v,k=v")
    ap.add_argument("--verbose", action="store_true")
    a = ap.parse_args()
    over = {}
    for kv in filter(None, a.cfg.split(",")):
        k, v = kv.split("=")
        over[k] = float(v)
    rng = random.Random(a.seed)
    cases = [make_case(rng) for _ in range(a.n)]
    with Pool() as p:
        out = p.map(_job, [(c, over) for c in cases])
    by = {}
    for c, off, on in out:
        by.setdefault(c["terrain"], []).append((c, off, on))
        if a.verbose:
            print(f"{c['terrain']:6s} {c['slope']:4.0f} {c['kind']:6s} v{c['v']:.1f} | off x "
                  f"{off['x']:5.2f} slip {off['slip_t']:4.1f}s sink {off['sink']:.2f} | on x "
                  f"{on['x']:5.2f} slip {on['slip_t']:4.1f}s sink {on['sink']:.2f} "
                  f"falselim {on['bind_grip']}/{on['grip_steps']}")
    print(f"{'terrain':8s} {'n':>4s} | {'distance OFF→ON (m, mean)':>26s} | "
          f"{'slipping past peak (s)':>22s} | {'sinkage (m)':>13s} | {'roll-back max (m)':>18s} | "
          f"{'false limiting':>14s}")
    for tname, rows in by.items():
        def m(key, side):
            return sum(r[side][key] for r in rows) / len(rows)
        fl = sum(r[2]["bind_grip"] for r in rows) / max(1, sum(r[2]["grip_steps"] for r in rows))
        bk_off = max(r[1]["back"] for r in rows)
        bk_on = max(r[2]["back"] for r in rows)
        print(f"{tname:8s} {len(rows):4d} | {m('x', 1):11.2f} → {m('x', 2):6.2f}"
              f"{'':7s} | {m('slip_t', 1):9.2f} → {m('slip_t', 2):5.2f}{'':5s} | "
              f"{m('sink', 1):5.3f} → {m('sink', 2):5.3f} | {bk_off:7.2f} → {bk_on:5.2f}{'':4s} | "
              f"{100 * fl:12.2f} %")
    worse = [(c, off, on) for c, off, on in out if on["x"] < off["x"] - 0.15]
    print(f"cases where traction ON made LESS progress (> 15 cm): {len(worse)} / {len(out)}")
    for c, off, on in worse[:8]:
        print(f"   {c['terrain']} {c['slope']:.0f} deg {c['kind']} v{c['v']:.1f}: "
              f"{off['x']:.2f} -> {on['x']:.2f} m")


if __name__ == "__main__":
    main()
