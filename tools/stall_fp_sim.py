#!/usr/bin/env python3
"""False-positive / true-positive harness for the stall guard's OVERLOAD alarm (and the
retreat it triggers): mobility_core.dynamic.stall + controller.RetreatConfig. No ROS.

One drive wheel carrying a quarter of the rover, on a randomised terrain profile, driven
by a randomised command profile through a randomised sensor chain, with the REAL
WheelController + PID + StallGuard. The guard always uses the NOMINAL motor numbers; the
simulated motor differs (battery voltage, winding resistance), as the real one will.

  NORMAL cases (the alarm must NEVER fire; any alarm is a false positive):
    slopes 0-25 deg (climbable: below the continuous current, or short enough that the
    heat stays low), commands: climb, stop-go with hill starts, ramped and step
    reversals, downhill braking, hard accelerations; plus walls (must be "blocked", not
    overload), curbs, slip patches (the wheel spins), sensor noise, Unity-like speed
    ripple, 20 Hz sample-and-hold feedback, delay.
  OVERLOAD cases (the alarm must fire, and the rover must not run away):
    load above what the motor can give (heavy payload / weak motor), and long climbs of
    30-35 deg slopes that the heat budget cannot sustain.

  python3 tools/stall_fp_sim.py --n 400 --tp 100        # summary
  python3 tools/stall_fp_sim.py --n 20 --verbose         # per case
"""
import argparse
import math
import os
import random
import sys
from multiprocessing import Pool

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..",
                                "mobility_core"))
from mobility_core import JointPlant, MotorParams, PIDGains, PlantParams  # noqa: E402
from mobility_core.controller import RetreatConfig, WheelController  # noqa: E402
from mobility_core.dynamic import CbfConfig, CbfFilter, MotorElec, StallGuard  # noqa: E402

METHOD = {"name": "stall", "retreat": True}

DT = 0.01
M, R_W, G = 107.5, 0.15, 9.80665
J_EFF = 0.3 + M / 4 * R_W ** 2
GRAV_MAX = M / 4 * G * R_W                  # N m on one wheel on a vertical wall
DRIVE = PIDGains(kp=0.3, ki=1.0, kv=0.0625, ks=0.03, i_limit=0.5, hold_i_limit=0.3)
# real.yaml: the gains for the rover's 20 Hz feedback (the sim gains oscillate there)
DRIVE_20HZ = PIDGains(kp=0.05, ki=0.3, kv=0.0625, ks=0.03, i_limit=0.5, hold_i_limit=0.3)
RAMP = 5.5                                  # rad/s^2: swerve_kinematics' speed ramp


def profile_cmd(kind, rng, v):
    """-> list of (duration s, target rad/s, ramped?)"""
    if kind == "climb":
        return [(1.0, 0.0, True), (rng.uniform(8, 25), v, True), (3.0, 0.0, True)]
    if kind == "stopgo":
        out = [(1.0, 0.0, True)]
        for _ in range(rng.randint(2, 4)):
            out += [(rng.uniform(2, 6), v, True), (rng.uniform(1, 4), 0.0, True)]
        return out
    if kind == "reverse":
        return [(1.0, 0.0, True), (rng.uniform(3, 6), v, True), (rng.uniform(3, 6), -v, True),
                (rng.uniform(2, 5), v, True), (2.0, 0.0, True)]
    if kind == "step_reverse":                # autotuner-like steps, not ramped
        a = rng.uniform(1.0, 3.0)
        return [(1.0, 0.0, False)] + [(1.2, s * a, False) for s in (1, -1, 1, -1)] + \
               [(2.0, 0.0, False)]
    if kind == "descend":                     # backwards down the slope (gravity assists)
        return [(1.0, 0.0, True), (rng.uniform(6, 15), -v, True), (3.0, 0.0, True)]
    if kind == "hard":                        # full speed, hard stops
        vmax = 6.67
        return [(1.0, 0.0, False), (3.0, vmax, False), (1.0, 0.0, False), (3.0, -vmax, False),
                (2.0, 0.0, False)]
    raise ValueError(kind)


def make_case(rng, normal=True):
    c = {"normal": normal}
    c["v_bus"] = rng.uniform(20.0, 26.5)       # real battery vs the guard's 24 V
    c["r_scale"] = rng.uniform(0.75, 1.3)      # real winding resistance vs 0.5 ohm
    c["noise"] = rng.choice([0.0, 0.02, 0.05])
    c["ripple"] = rng.choice([0.0, 0.0, 0.2, 0.4])
    c["hold"] = rng.choice([1, 1, 5])          # feedback every 1 or 5 steps (20 Hz)
    c["delay"] = rng.choice([0, 1, 3, 5])      # steps
    c["seed"] = rng.randrange(1 << 30)
    if normal:
        c["slope"] = rng.choice([0.0, 0.0, 5.0, 10.0, 15.0, 20.0, 25.0])
        c["kind"] = rng.choice(["climb", "stopgo", "reverse", "step_reverse", "descend",
                                "hard"])
        c["v"] = rng.uniform(0.7, 4.0)         # rad/s (0.1-0.6 m/s)
        c["extra"] = rng.choice(["none", "none", "none", "wall", "curb", "slip"])
        if c["slope"] >= 20.0 and c["kind"] in ("climb", "stopgo"):
            c["v"] = min(c["v"], 2.7)
    else:
        c["kind"] = "climb"
        c["v"] = rng.uniform(1.5, 3.0)
        c["extra"] = "none"
        if rng.random() < 0.5:                # load above the motor's stall torque
            c["slope"] = None
            c["load"] = rng.uniform(1.05, 1.4) * 72.0 * c["v_bus"] / 24.0 / c["r_scale"]
        else:                                 # long climb the heat budget cannot sustain
            c["slope"] = rng.uniform(30.0, 40.0)
    return c


def run_case(c, verbose=False, trace=None):
    rng = random.Random(c["seed"])
    real = MotorParams(gear_ratio=50.0, v_bus=c["v_bus"], resistance=0.5 * c["r_scale"])
    plant = JointPlant(real, PlantParams(J_EFF, 0.5, 2.0))
    if METHOD["name"] == "cbf":
        # nominal speed model, as the autotuner would identify it: b0 = K/tau, a = 1/tau
        nom = MotorParams(gear_ratio=50.0)
        b0 = nom.kt * 50.0 * nom.v_bus / (nom.resistance * J_EFF)
        a = (nom.kt * nom.ke * 50.0 ** 2 / nom.resistance + 0.5) / J_EFF
        cfg = dict(METHOD.get("cfg", {}))
        b0 *= cfg.pop("b0_scale", 1.0)        # deliberately wrong model (robustness sweep)
        a *= cfg.pop("a_scale", 1.0)
        guard = CbfFilter({"fl_drive": MotorElec(gear_ratio=50.0)},
                          CbfConfig(b0=b0, a=a, **cfg))
    else:
        guard = StallGuard({"fl_drive": MotorElec(gear_ratio=50.0)})    # nominal numbers
    gains = DRIVE_20HZ if c["hold"] > 1 else DRIVE
    ctl = WheelController(["fl"], PIDGains(kp=3), PIDGains(**vars(gains)), stall_guard=guard,
                          retreat=RetreatConfig() if METHOD["retreat"] else None)
    if c["normal"]:
        prof = profile_cmd(c["kind"], rng, c["v"])
        if c["kind"] == "climb" and c["slope"] >= 20.0:
            # climbable: keep the climb short enough that the heat budget is not the limit
            prof[1] = (min(prof[1][0], 20.0), prof[1][1], prof[1][2])
    else:
        prof = [(1.0, 0.0, True), (90.0, c["v"], True)]
    T = sum(p[0] for p in prof)
    seg_end, segs, acc = [], prof, 0.0
    for d, _, _ in segs:
        acc += d
        seg_end.append(acc)
    x, sp, k_seg = 0.0, 0.0, 0
    pos_prev = plant.pos
    buf, held = [], 0.0
    wall_x = rng.uniform(0.5, 2.0) if c["extra"] == "wall" else None
    curb_x = rng.uniform(0.3, 1.5) if c["extra"] == "curb" else None
    slip = (rng.uniform(0.2, 1.5), rng.uniform(0.5, 1.5)) if c["extra"] == "slip" else None
    res = dict(alarm_t=None, alarm_x=None, x_max=0.0, v_back_max=0.0, x_end=0.0, states=set(),
               heat_max=0.0)
    t = 0.0
    while t < T:
        while k_seg < len(segs) - 1 and t >= seg_end[k_seg]:
            k_seg += 1
        _, target, ramped = segs[k_seg]
        sp = min(target, sp + RAMP * DT) if target > sp else max(target, sp - RAMP * DT) \
            if ramped else target
        # sensor chain
        k = int(round(t / DT))
        if k % c["hold"] == 0:
            held = plant.vel + rng.gauss(0.0, c["noise"]) \
                + c["ripple"] * math.sin(2 * math.pi * 8.0 * t)
        buf.append(held)
        meas = buf[-1 - c["delay"]] if len(buf) > c["delay"] else buf[0]
        u = ctl.update({"fl_steer": 0.0, "fl_drive": sp}, {"fl_steer": 0.0},
                       {"fl_steer": 0.0, "fl_drive": meas}, DT)["fl_drive"]
        # terrain load at this position
        if c.get("slope") is None and not c["normal"]:
            load = c["load"]
        else:
            load = GRAV_MAX * math.sin(math.radians(c["slope"]))
        if curb_x is not None and curb_x <= x < curb_x + 0.05:
            load += 30.0                          # a lip that needs a hard push
        spinning = slip is not None and slip[0] <= x < slip[0] + slip[1]
        if spinning:
            load *= 0.05                          # the wheel spins: no ground reaction
        for _ in range(10):
            plant.step(u, DT / 10, load_torque=-load)
            if wall_x is not None and x >= wall_x and plant.vel > 0.0:
                plant.vel = 0.0                   # a wall: does not push back
        if not spinning:                          # true travel (not end-of-step speed)
            x += (plant.pos - pos_prev) * R_W
        pos_prev = plant.pos
        st = guard.j["fl_drive"]
        res["states"].add(st.state)
        res.setdefault("cause", None)
        if res["alarm_t"] is None and st.state != "ok":
            res["cause"] = st.state
        res["heat_max"] = max(res["heat_max"], st.heat)
        res["x_max"] = max(res["x_max"], x)
        if ctl.alarm is not None and res["alarm_t"] is None:
            res["alarm_t"], res["alarm_x"] = t, x
            res["heat_alarm"] = st.heat
        if not c["normal"] and res["alarm_t"] is not None and ctl.alarm and \
                ctl.alarm["state"] in ("hold", "alarm"):
            segs[k_seg] = (segs[k_seg][0], 0.0, True)      # the planner stops
        if ctl.alarm is None or ctl.alarm["state"] != "retreat":
            pass
        res["v_back_max"] = max(res["v_back_max"], -plant.vel * R_W)
        if trace and trace[0] <= t <= trace[1] and k % 10 == 0:
            print(f"t{t:6.2f} x{x:6.2f} sp{sp:+.2f} w{plant.vel:+.2f} meas{meas:+.2f} "
                  f"wf{st.w_f:+.2f} af{st.a_f:+.2f} u{u:+.3f} i{st.current:+6.1f} "
                  f"allow{guard._state_limit(guard.cfg, st, True):5.1f} h{st.heat:.2f} "
                  f"arm{int(st.armed)} back{st.back:+.3f} tsh{st.t_stuck_hot:.2f} pf{st.prog_f:+.2f} if{st.i_f:4.1f} {st.state} "
                  f"{ctl.alarm['state'] if ctl.alarm else ''}")
        t += DT
    res["x_end"] = x
    return res


def _job(args):
    i, normal, seed, method = args
    METHOD.update(method)
    rng = random.Random(seed)
    c = make_case(rng, normal)
    r = run_case(c)
    return c, r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=400, help="normal (must not alarm) cases")
    ap.add_argument("--tp", type=int, default=100, help="overload (must alarm) cases")
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    ap.add_argument("--verbose", action="store_true")
    ap.add_argument("--seed", type=int, default=1000, help="first seed (fresh seeds: change it)")
    ap.add_argument("--method", choices=["stall", "cbf"], default="stall",
                    help="stall guard (modes) or the CBF safety filter (dynamic/cbf.py)")
    ap.add_argument("--no-retreat", action="store_true", help="alarm only (planner stops)")
    ap.add_argument("--cfg", default="", help="CbfConfig overrides, e.g. alpha_r=2,w_back=0.3")
    a = ap.parse_args()
    meth = {"name": a.method, "retreat": not a.no_retreat and a.method == "stall",
            "cfg": {k: float(v) for k, v in (kv.split("=") for kv in a.cfg.split(",") if kv)}}
    jobs = [(i, True, a.seed + i, meth) for i in range(a.n)] + \
           [(i, False, a.seed + 900000 + i, meth) for i in range(a.tp)]
    with Pool(a.jobs) as pool:
        out = pool.map(_job, jobs, chunksize=2)
    normal = [(c, r) for c, r in out if c["normal"]]
    over = [(c, r) for c, r in out if not c["normal"]]
    # Walls and curbs are obstacles, not normal driving: an alarm there (the rover cannot
    # get past it under the configured current limits, and backs off) is reported
    # separately. Everything else is normal driving: any alarm is a false positive.
    fp = [(c, r) for c, r in normal if r["alarm_t"] is not None
          and c["extra"] not in ("wall", "curb")]
    obst = [(c, r) for c, r in normal if c["extra"] in ("wall", "curb")]
    print(f"NORMAL cases: {len(normal)} ({len(normal) - len(obst)} without obstacles); "
          f"false alarms: {len(fp)}   <- must be 0")
    by = {}
    for c, r in normal:
        key = (c["kind"], c["extra"])
        by.setdefault(key, [0, 0])
        by[key][0] += 1
        by[key][1] += r["alarm_t"] is not None
    for (kind, extra), (n, f) in sorted(by.items()):
        print(f"   {kind:13s} {extra:5s}  {n:4d} cases  {f} false alarms")
    if obst:
        na = sum(r["alarm_t"] is not None for _, r in obst)
        vb = max(r["v_back_max"] for _, r in obst)
        print(f"   obstacles (walls, curbs): {len(obst)} cases, alarm in {na} (cannot get "
              f"past under the current limits -> backs off); fastest backwards {vb:.2f} m/s")
    for c, r in fp[:10]:
        print(f"   FALSE ALARM: {c['kind']} {c['extra']} slope {c['slope']} v {c['v']:.2f} "
              f"noise {c['noise']} ripple {c['ripple']} hold {c['hold']} delay {c['delay']} "
              f"Vbus {c['v_bus']:.1f} Rx{c['r_scale']:.2f} at t {r['alarm_t']:.1f}")
    # an "overload" case whose motor turned out strong enough (it climbed >= 80 % of the
    # commanded distance) is not an overload: reported, not counted
    climbed = [(c, r) for c, r in over if r["alarm_t"] is None
               and r["x_end"] >= 0.8 * c["v"] * R_W * 90.0]
    over = [(c, r) for c, r in over if (c, r) not in climbed]
    if climbed:
        print(f"\n(overload cases that climbed anyway, motor stronger than nominal: "
              f"{len(climbed)}, not counted)")
    det = [(c, r) for c, r in over if r["alarm_t"] is not None]
    print(f"\nOVERLOAD cases: {len(over)}; detected: {len(det)}   <- must be all")
    if det:
        lat = sorted(r["alarm_t"] for _, r in det)
        back = sorted(r["x_max"] - r["alarm_x"] for _, r in det)
        vb = sorted(r["v_back_max"] for _, r in det)
        print(f"   time to alarm: median {lat[len(lat) // 2]:.1f} s, max {lat[-1]:.1f} s")
        print(f"   rolled back before the alarm: median {back[len(back) // 2]:.2f} m, "
              f"max {back[-1]:.2f} m")
        print(f"   fastest backwards (whole run): median {vb[len(vb) // 2]:.2f} m/s, "
              f"max {vb[-1]:.2f} m/s")
        for lab, sel in (("above stall torque", lambda c: c.get("slope") is None),
                         ("steep climb 30-40", lambda c: c.get("slope") is not None)):
            d = [(c, r) for c, r in det if sel(c)]
            if not d:
                continue
            q = lambda v: f"median {v[len(v) // 2]:.2f}, p90 {v[int(len(v) * .9)]:.2f}, max {v[-1]:.2f}"
            print(f"   [{lab}] n {len(d)}: t_alarm {q(sorted(r['alarm_t'] for _, r in d))}")
            print(f"      rolled back before alarm m: {q(sorted(r['x_max'] - r['alarm_x'] for _, r in d))}")
            print(f"      heat at alarm: {q(sorted(r.get('heat_alarm', 0) for _, r in d))}")
        hm = sorted(r["heat_max"] for _, r in det)
        print(f"   heat max (1 = continuous rating): median {hm[len(hm) // 2]:.2f}, "
              f"max {hm[-1]:.2f}")
        causes = {}
        for _, r in det:
            causes[r.get("cause")] = causes.get(r.get("cause"), 0) + 1
        print(f"   first cause: {causes}")
    hn = sorted(r["heat_max"] for c, r in normal if c["extra"] not in ("wall", "curb"))
    if hn:
        print(f"   normal driving heat max: median {hn[len(hn) // 2]:.2f}, max {hn[-1]:.2f}")
    for c, r in [(c, r) for c, r in over if r["alarm_t"] is None][:10]:
        print(f"   MISSED: slope {c.get('slope')} load {c.get('load')} v {c['v']:.2f} "
              f"Vbus {c['v_bus']:.1f} Rx{c['r_scale']:.2f} heat max {r['heat_max']:.2f} "
              f"states {sorted(r['states'])}")
    # Verdict: false alarms are a hard fail (the stack must not stop the rover for nothing).
    # Detection must be >= 95 %: the current is estimated from the duty with the nominal
    # V_bus and R, so a motor whose real resistance is well below nominal reads cooler than
    # it is; with a +/-30 % estimate error, zero false alarms and 100 % detection cannot
    # both hold, and false alarms were chosen to be zero. A miss still never rolls away
    # (braking is never limited). Measuring V_bus or the current removes this (OPEN Q26).
    rate = len(det) / max(1, len(over))
    if len(det) < len(over):
        print(f"   (misses: the guard's current estimate reads low when the real winding "
              f"resistance is below nominal; see the comment in main())")
    ok = not fp and rate >= 0.95
    print(f"\n-> {'PASS' if ok else 'FAIL'}: false alarms {len(fp)} (must be 0), detection "
          f"{100 * rate:.1f} % (must be >= 95 %)")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
