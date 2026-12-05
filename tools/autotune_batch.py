#!/usr/bin/env python3
"""Offline Monte-Carlo check of the autotuner (validation levels L1 and L2). No ROS.

For N randomised plants per scenario it runs exactly what the rover would run:

    closed-loop excitation with the current gains -> mobility_core.tuning.tune_loop
    (fit -> SIMC -> gate)

and then judges the accepted gains against the TRUE plant, which only a simulation can:

  * identification error   K, tau (vs. the motor/plant parameters), delay (ideal chain)
  * true robustness        the loop is still stable with the feedback gains doubled
                           (true gain margin >= 2), and, for the ideal chain, the
                           linearised true Ms
  * true performance       overshoot / settling / IAE of the verification move on the
                           true plant, compared with the default gains

Measurement chains (how u reaches the motor and y comes back):
  ideal   pure delay of 0..120 ms on u, measurement noise
  bench   the real-rover software path: 20 Hz encoder data, steer angle through
          SteerEstimator (the elec EKF, mag 256 cpr + quad + imu), drive speed from a
          1024-tick counter through TickVelocity (0.1 s window), +1 sample CAN delay,
          7-bit PWM (pwm_max 127). can_adapter's deadband compensation is NOT modelled
          (deadband 0); with the placeholder 0.05 it exceeds the bench motor's friction.
  frames  Unity effort mode: u and y only exchanged once per rendered frame (fps)

  python3 tools/autotune_batch.py --n 200                    # all scenarios
  python3 tools/autotune_batch.py --scenario bench --n 50 --csv out.csv
  python3 tools/autotune_batch.py --hindcasts                # L2 only
  python3 tools/autotune_batch.py --faults                   # fault cases only
  AUTOTUNE_CONFIG=my.yaml python3 tools/autotune_batch.py    # test another settings file
"""
import argparse
import csv
import dataclasses
import math
import os
import random
import sys
import zlib
from multiprocessing import Pool

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..",
                                "mobility_core"))
from mobility_core import PID, JointPlant, MotorParams, PIDGains, PlantParams  # noqa: E402
from mobility_core.dynamic import DisturbanceObserver  # noqa: E402
from mobility_core.estimators import SteerEstimator, TickVelocity  # noqa: E402
from mobility_core.tuning import TuneConfig, program, tune_loop  # noqa: E402
from mobility_core.tuning import pipeline, validate  # noqa: E402
from mobility_core.tuning.sysid import Model  # noqa: E402
from mobility_core.tuning.validate import move_metrics, out_move_window  # noqa: E402

TS = 0.01
SUB = 10

# Defaults as in config/common.yaml (mock/gazebo/real-bench share the motor model).
DRIVE_DEFAULT = PIDGains(kp=0.3, ki=1.0, kv=0.0625, ks=0.03, i_limit=0.5, hold_i_limit=0.3)
STEER_DEFAULT = PIDGains(kp=3.0, ki=1.0, kd=0.1, kr=0.125, i_limit=0.3, d_filter_tau=0.01,
                         deadzone=0.002)
# real.yaml: drive retuned by hand for the 20 Hz chain.
DRIVE_REAL = dataclasses.replace(DRIVE_DEFAULT, kp=0.05, ki=0.3)

# Excitation, verification and gate thresholds: read from config/autotune.yaml through
# the same function autotune_node uses, so this harness validates the shipped settings.
CONFIG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "mobility_bringup",
                      "config", "autotune.yaml")


def _settings():
    import yaml
    with open(os.environ.get("AUTOTUNE_CONFIG", CONFIG)) as f:
        params = yaml.safe_load(f)["autotune"]["ros__parameters"]
    out = {}
    for loop, kind in pipeline.KINDS.items():
        cfg, exc = pipeline.loop_settings(params, loop)
        cfg.Ts = TS
        out[kind] = (cfg, exc, loop)
    return out


SETTINGS = _settings()


# -- true plant + measurement chain -------------------------------------------------
class Case:
    def __init__(self, kind, chain, motor, plant, delay_steps=0, noise=0.0, backlash=0.0,
                 fps=0.0, sign=1.0, dead_sensor=False, seed=0):
        self.kind, self.chain = kind, chain           # kind: fopdt (drive) | integrating
        self.motor, self.plant = motor, plant
        self.delay_steps, self.noise, self.backlash = delay_steps, noise, backlash
        self.fps, self.sign, self.dead_sensor, self.seed = fps, sign, dead_sensor, seed

    def truth(self):
        m, p = self.motor, self.plant
        drive = m.gear_ratio * m.kt * m.v_bus * m.efficiency / m.resistance   # N*m per duty
        B = m.gear_ratio ** 2 * m.kt * m.ke * m.efficiency / m.resistance + p.viscous
        return dict(K=drive / B, tau=p.inertia / B, friction=p.coulomb / drive,
                    theta=self.delay_steps * TS)

    def describe(self):
        return dict(kind=self.kind, chain=self.chain, J=self.plant.inertia,
                    b=self.plant.viscous, coulomb=self.plant.coulomb, v_bus=self.motor.v_bus,
                    delay_ms=self.delay_steps * TS * 1e3, noise=self.noise,
                    backlash_deg=math.degrees(self.backlash), fps=self.fps)


class Loop:
    """One joint: PID at 100 Hz -> chain -> JointPlant (SUB substeps) -> chain -> PID."""

    def __init__(self, case: Case, gains: PIDGains, i0=0.0, obs=None, load=None):
        self.c = case
        # ESO add-on beside the PID, as WheelController runs it (obs: ESOAddConfig)
        self.obs = DisturbanceObserver(obs) if obs is not None else None
        self.u_last = 0.0
        self.load = load or (lambda t: 0.0)     # external torque on the joint, N m
        self.pid = PID(dataclasses.replace(gains, angular=(case.kind == "integrating")))
        self.pid.integral = i0
        self.p = JointPlant(case.motor, case.plant)
        self.rng = random.Random(case.seed)
        self.ubuf = [0.0] * case.delay_steps
        self.k = 0
        self.meas = (0.0, 0.0)          # (y, rate) seen by the controller
        self.play = 0.0                 # backlash: position seen through the play
        self.u_held, self.y_held = 0.0, (0.0, 0.0)
        if case.chain == "bench":
            self.ekf = SteerEstimator()
            self.tick = TickVelocity(16, 0.1, 0.5)
            self.last_pub = -1

    # sensor side ---------------------------------------------------------------
    def _raw(self):
        c, p = self.c, self.p
        if c.kind == "integrating":
            x = p.pos
            if c.backlash > 0.0:                      # play operator on the measured angle
                h = c.backlash / 2
                self.play = min(max(self.play, x - h), x + h)
                x = self.play
            return x, p.vel
        return p.vel, 0.0

    def _measure(self, t):
        c = self.c
        if c.dead_sensor:
            return 0.0, 0.0
        y, rate = self._raw()
        if c.chain == "ideal":
            n = self.rng.gauss(0.0, c.noise) if c.noise else 0.0
            nr = self.rng.gauss(0.0, 30.0 * c.noise) if c.noise and c.kind == "integrating" \
                else 0.0                                  # rate sensor noise (rad/s)
            return y + n, rate + nr
        if c.chain == "frames":
            period = max(1, int(round(1.0 / (c.fps * TS))))
            if self.k % period == 0:
                n = self.rng.gauss(0.0, c.noise) if c.noise else 0.0
                self.y_held = (y + n, rate)
            return self.y_held
        # bench: 20 Hz encoder messages, EKF / tick counter at 100 Hz like can_adapter
        pub = self.k % 5 == 0
        if c.kind == "integrating":
            self.ekf.predict(TS)
            if pub:
                mag = round(y * 256 / (2 * math.pi)) * 2 * math.pi / 256
                quad = round(y * 256 / (2 * math.pi)) * 2 * math.pi / 256
                imu = round(rate / 0.0245437) * 0.0245437
                self.ekf.update((mag, quad, imu))
            return (self.ekf.theta, self.ekf.theta_dot) if self.ekf.initialised else (0.0, 0.0)
        if pub:
            self.tick.add(t, math.floor(self.p.pos * 1024 / (2 * math.pi)))
        r = self.tick.rate(t)
        return ((r or 0.0) * 2 * math.pi / 1024, 0.0)

    # one controller tick -----------------------------------------------------------
    def step(self, sp, sp_rate, gain_scale=1.0):
        t = self.k * TS
        y, rate = self._measure(t)
        ua = 0.0
        if self.obs is not None:
            ua = self.obs.update(y, self.u_last, TS,
                                 freeze=self.obs.in_hold(sp - y, sp_rate))
        u = self.pid.update(sp, y, TS, measured_rate=rate if self.c.kind == "integrating"
                            else None, setpoint_rate=sp_rate, u_add=ua)
        self.u_last = u
        u_cmd = u
        if self.c.chain == "frames":
            period = max(1, int(round(1.0 / (self.c.fps * TS))))
            if self.k % period == 0:
                self.u_held = u
            u_cmd = self.u_held
        if self.c.chain == "bench":
            u_cmd = round(u_cmd * 127) / 127          # 7-bit PWM (pwm_max 127), as the MCU
        self.ubuf.append(u_cmd)
        u_act = self.ubuf.pop(0) * self.c.sign
        ld = self.load(t)
        for _ in range(SUB):
            self.p.step(u_act, TS / SUB, load_torque=ld)
        self.k += 1
        return u, y, rate

    def run(self, sp, rt):
        us, ys, rs = np.empty(len(sp)), np.empty(len(sp)), np.empty(len(sp))
        truth = np.empty(len(sp))
        for k in range(len(sp)):
            truth[k] = self.p.pos if self.c.kind == "integrating" else self.p.vel
            us[k], ys[k], rs[k] = self.step(sp[k], rt[k])
        return us, ys, rs, truth


def scale_feedback(g: PIDGains, s):
    return dataclasses.replace(g, kp=g.kp * s, ki=g.ki * s, kd=g.kd * s)


def true_response(case, gains, cfg: TuneConfig, obs=None):
    """Verification move on the true plant, without measurement noise (we are judging
    the loop's dynamics; noise would make the oscillation count meaningless).
    -> metrics of the out move."""
    quiet = Case(**{**vars(case), "noise": 0.0})
    sp, rt = pipeline.verify_program(cfg, TS)
    i0, i1 = out_move_window(sp, cfg.verify_amp)
    # Like a parked rover: the integrator may hold up to the true friction without the
    # joint moving. Judge the worst of no residual, +friction and -friction.
    f = min(case.truth()["friction"], gains.hold_i_limit if gains.hold_i_limit is not None
            else gains.i_limit)
    worst = None
    for start in (0.0, f, -f):
        u, y, _, truth = Loop(quiet, gains, i0=start, obs=obs).run(sp, rt)
        m = move_metrics(sp, truth, u, TS, cfg.verify_amp, i0, i1,
                         band_abs=cfg.verify_band_abs)
        if worst is None:
            worst = m
        else:
            for k in ("overshoot", "settle", "ss_err", "iae", "flips", "sat_frac"):
                worst[k] = max(worst[k], m[k])
            worst["settled"] = worst["settled"] and m["settled"]
    return worst


def stable_at(case, gains, cfg, scale, obs=None):
    """No sustained oscillation with the feedback gains scaled. Slow creep onto the
    target (friction, backlash) is not instability either."""
    m = true_response(case, scale_feedback(gains, scale), cfg, obs)
    band = max(cfg.verify_band_abs, 0.05 * abs(cfg.verify_amp))
    # Sustained oscillation = the error keeps changing sign AND is still beyond the band
    # at the end of the hold. Flicker at the sensor's quantisation level (sign changes,
    # tiny error) and creep against friction (large error, no sign changes) are neither.
    oscillating = m["flips"] > 4 and m["ss_err"] >= band
    return m["sat_frac"] < 0.2 and not oscillating


def true_hold_jitter(case, gains, cfg, hold=6.0, obs=None):
    """Park at verify_amp on the true plant (noise-free) -> back-and-forth (rad)."""
    quiet = Case(**{**vars(case), "noise": 0.0})
    sp, rt = program([(0.0, 0.5), (cfg.verify_amp, hold, cfg.verify_rate)], TS)
    _, _, _, truth = Loop(quiet, gains, obs=obs).run(sp, rt)
    i = int(np.argmax(np.isclose(sp, cfg.verify_amp)))
    return validate.hold_jitter(truth[i:], TS)


def response_ok(m, cfg, slack=1.5):
    """True-plant response within the gate's own limits (with some slack)."""
    if cfg.overshoot_abs_max > 0.0:
        over = m["overshoot"] * abs(cfg.verify_amp) <= slack * cfg.overshoot_abs_max
    else:
        over = m["overshoot"] <= slack * cfg.overshoot_max
    return over and m["ss_err"] <= max(cfg.verify_band_abs, 0.05 * abs(cfg.verify_amp))


# -- randomisation --------------------------------------------------------------------
def random_case(kind, chain, rng: random.Random, seed):
    lu = lambda lo, hi: math.exp(rng.uniform(math.log(lo), math.log(hi)))  # noqa: E731
    v = rng.uniform(20.0, 26.0)
    if kind == "fopdt":
        motor = MotorParams(gear_ratio=50.0, v_bus=v)
        plant = PlantParams(0.3 * lu(0.5, 3.0), 0.5 * lu(0.3, 3.0), 2.0 * lu(0.3, 3.0))
        noise = rng.uniform(0.0, 0.2)
        backlash = 0.0
    else:
        motor = MotorParams(gear_ratio=100.0, v_bus=v)
        plant = PlantParams(0.05 * lu(0.5, 3.0), 2.0 * lu(0.3, 3.0), 3.0 * lu(0.3, 3.0),
                            -1.67, 1.67)
        noise = rng.uniform(0.0, 0.003)
        backlash = math.radians(rng.uniform(0.0, 2.0))
    delay = rng.randint(0, 12) if chain == "ideal" else (1 if chain == "bench" else 0)
    fps = rng.choice([10.0, 20.0, 30.0, 60.0]) if chain == "frames" else 0.0
    return Case(kind, chain, motor, plant, delay, noise, backlash, fps, seed=seed)


def defaults_for(case):
    if case.kind == "fopdt":
        base = DRIVE_REAL if case.chain in ("bench", "frames") or case.delay_steps > 3 \
            else DRIVE_DEFAULT
    else:
        base = STEER_DEFAULT if case.delay_steps <= 3 and case.chain != "frames" \
            else dataclasses.replace(STEER_DEFAULT, kp=1.0, ki=0.3, kd=0.03)
        if case.chain == "frames":
            base = dataclasses.replace(STEER_DEFAULT, kp=1.8, ki=0.8, kd=0.08) \
                if case.fps >= 30 else dataclasses.replace(STEER_DEFAULT, kp=0.5, ki=0.2, kd=0.0)
        if case.chain == "bench":
            base = dataclasses.replace(base, deadzone=0.007)    # real.yaml (OPEN Q23)
    return base


def config_for(kind) -> TuneConfig:
    return dataclasses.replace(SETTINGS[kind][0])


def excitation(kind):
    cfg, exc, loop = SETTINGS[kind]
    return pipeline.excitation_program(loop, exc, TS)


def noise_at_rest(case, base):
    """Pre-check: std of the measurement with the joint held at 0 for 1 s."""
    sp = np.zeros(int(1.0 / TS))
    _, y, _, _ = Loop(case, base).run(sp, sp)
    return float(np.std(y))


# -- one trial --------------------------------------------------------------------------
def trial(case: Case, base=None):
    base = base or defaults_for(case)
    cfg = config_for(case.kind)
    row = case.describe()
    sigma = noise_at_rest(case, base)
    sp, rt = excitation(case.kind)
    u, y, rate, _ = Loop(case, base).run(sp, rt)
    res = tune_loop("j", case.kind, u, y, base, cfg, noise_sigma=sigma,
                    rate=rate if case.kind == "integrating" else None)
    T = case.truth()
    row.update(accepted=res.accepted, reasons=" | ".join(res.reasons), tc_ratio=res.tc_ratio,
               ti_rule=res.metrics.get("ti_rule", ""), K_true=T["K"], tau_true=T["tau"],
               theta_true=T["theta"], fric_true=T["friction"], sigma=sigma)
    if res.model is not None:
        md = res.model
        row.update(K=md.K, tau=md.tau, theta=md.theta, fric=md.friction, r2=md.r2,
                   K_err=md.K / T["K"] - 1.0, tau_err=md.tau / T["tau"] - 1.0,
                   theta_err=md.theta - T["theta"])
    if res.gains is not None:
        g = res.gains
        row.update(kp=g.kp, ki=g.ki, kd=g.kd, kv=g.kv, ks=g.ks, kr=g.kr,
                   ms=res.metrics.get("ms"), ms_pert=res.metrics.get("ms_perturbed"),
                   pred_os=res.metrics.get("pred_overshoot"))
    # defaults on the true plant
    dm = true_response(case, base, cfg)
    row.update(def_jitter=true_hold_jitter(case, base, cfg) if case.kind == "integrating"
               else 0.0)
    row.update(def_ok=response_ok(dm, cfg))
    row.update(def_os=dm["overshoot"], def_iae=dm["iae"], def_settled=dm["settled"],
               def_stable2x=stable_at(case, base, cfg, 2.0))
    if res.accepted:
        tm = true_response(case, res.gains, cfg)
        row.update(true_os=tm["overshoot"], true_iae=tm["iae"], true_settled=tm["settled"],
                   true_ok=response_ok(tm, cfg),
                   true_jitter=true_hold_jitter(case, res.gains, cfg)
                   if case.kind == "integrating" else 0.0,
                   true_flips=tm["flips"], stable2x=stable_at(case, res.gains, cfg, 2.0))
        if case.chain == "ideal":
            tmod = Model(case.kind, T["K"], T["tau"], T["theta"], T["friction"], TS)
            row["true_ms"] = validate.peak_sensitivity(tmod, res.gains)[0]
    return row


def _trial_args(args):
    kind, chain, seed = args
    rng = random.Random(seed)
    return trial(random_case(kind, chain, rng, seed))


# -- reports --------------------------------------------------------------------------
def summarise(rows, title):
    """-> (safety_ok, coverage_ok). Safety: no accepted gains that are unsafe or worse
    than the defaults at hunting. Coverage: >= 95 % accepted, >= 90 % good true response."""
    acc = [r for r in rows if r["accepted"]]
    n = len(rows)
    print(f"\n== {title}: {n} plants ==")
    if not n:
        return True, True
    print(f"  accepted                   {len(acc)}/{n} ({100 * len(acc) / n:.0f} %)")
    ok = True
    cover = len(acc) >= 0.95 * n
    if acc:
        unsafe = [r for r in acc if not r.get("stable2x", False)]
        print(f"  accepted but true GM < 2   {len(unsafe)}   <- must be 0")
        ok &= not unsafe
        ms_bad = [r for r in acc if r.get("true_ms", 0.0) > 2.0]
        if any("true_ms" in r for r in acc):
            print(f"  accepted, true Ms > 2      {len(ms_bad)}   <- must be 0 (ideal chain)")
            ok &= not ms_bad
        kerr = np.array([abs(r["K_err"]) for r in acc])
        terr = np.array([abs(r["tau_err"]) for r in acc])
        print(f"  |K err| <= 20 %            {np.mean(kerr <= 0.2) * 100:.0f} %"
              f"   (median {np.median(kerr) * 100:.1f} %)")
        print(f"  |tau err| <= 20 %          {np.mean(terr <= 0.2) * 100:.0f} %"
              f"   (median {np.median(terr) * 100:.1f} %)   [effective lag; see notes]")
        if acc[0]["chain"] == "ideal":
            th = np.array([abs(r["theta_err"]) for r in acc])
            print(f"  |delay err| <= 20 ms       {np.mean(th <= 0.0201) * 100:.0f} %")
        if acc[0]["kind"] == "integrating":
            lim = SETTINGS["integrating"][0].hold_jitter_max
            hunt = [r for r in acc if r["true_jitter"] > lim]
            dhunt = [r for r in rows if r["def_jitter"] > lim]
            print(f"  accepted, hunts when parked (> {math.degrees(lim):.1f} deg)  "
                  f"{len(hunt)}   (defaults: {len(dhunt)}/{n})")
            # Hunting at the sensor's resolution (8-bit steering encoder in the bench chain)
            # is not something gains can remove; require no more of it than the defaults.
            ok &= len(hunt) <= max(0.05 * len(acc), len(dhunt))
        good = [r for r in acc if r["true_ok"]]
        dgood = [r for r in rows if r["def_ok"]]
        print(f"  true response within 1.5x gate limits  {100 * len(good) / len(acc):.0f} %"
              f"   (defaults: {100 * len(dgood) / n:.0f} % of all plants)")
        cover &= len(good) >= 0.9 * len(acc)
        better = [r for r in acc if r["true_iae"] <= r["def_iae"] * 1.05 or
                  not r["def_settled"] or not r["def_stable2x"]]
        print(f"  IAE no worse than defaults (or defaults unsafe)  "
              f"{100 * len(better) / len(acc):.0f} %")
        def_bad = [r for r in rows if not r["def_stable2x"]]
        print(f"  defaults had true GM < 2   {len(def_bad)}/{n}")
    rej = [r for r in rows if not r["accepted"]]
    if rej:
        print("  rejected, first reasons:")
        for r in rej[:5]:
            print(f"    {r['reasons'][:150]}")
    print(f"  -> safety {'PASS' if ok else 'FAIL'}, coverage "
          f"{'PASS' if cover else 'below target (refused plants keep their gains)'}")
    return ok, cover


def run_batch(n, scenarios, jobs, csv_path=None):
    tasks = [(kind, chain, 1000 * i + zlib.crc32(f"{kind}/{chain}".encode()) % 997)
             for kind, chain in scenarios for i in range(n)]
    with Pool(jobs) as pool:
        rows = pool.map(_trial_args, tasks, chunksize=2)
    if csv_path:
        keys = sorted({k for r in rows for k in r})
        with open(csv_path, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=keys)
            w.writeheader()
            w.writerows(rows)
        print(f"wrote {csv_path}")
    ok, cover = True, True
    for kind, chain in scenarios:
        o, c = summarise([r for r in rows if r["kind"] == kind and r["chain"] == chain],
                         f"{'drive' if kind == 'fopdt' else 'steer'} / {chain}")
        ok &= o
        cover &= c
    return ok, cover


def faults():
    """Every one of these must be rejected."""
    rng = random.Random(7)
    out = []
    for kind in ("fopdt", "integrating"):
        c = random_case(kind, "ideal", rng, 1)
        stuck = random_case(kind, "ideal", rng, 2)
        stuck.plant = dataclasses.replace(stuck.plant, coulomb=1e4)
        flip = random_case(kind, "ideal", rng, 3)
        flip.sign = -1.0
        dead = random_case(kind, "ideal", rng, 4)
        dead.dead_sensor = True
        for name, case in (("stuck wheel", stuck), ("sign flip", flip),
                           ("dead encoder", dead)):
            r = trial(case)
            out.append((kind, name, r["accepted"], r["reasons"]))
        del c
    print("\n== fault cases (all must be rejected) ==")
    ok = True
    for kind, name, acc, why in out:
        print(f"  {'drive' if kind == 'fopdt' else 'steer':5s} {name:13s} "
              f"{'ACCEPTED  <- FAIL' if acc else 'rejected'}  {why[:110]}")
        ok &= not acc
    print(f"  -> {'PASS' if ok else 'FAIL'}")
    return ok


def hindcasts():
    """L2: the tuner must rediscover what we learned by hand (and never accept the gains
    that were found to oscillate)."""
    print("\n== hindcasts ==")
    ok = True
    # 1. bench chain, nominal mock motor: drive kp should come out small (hand: 0.05/0.3),
    #    and the sim gains 0.3/1.0 must fail the gate on the identified model.
    case = Case("fopdt", "bench", MotorParams(gear_ratio=50.0), PlantParams(0.3, 0.5, 2.0),
                delay_steps=1, seed=11)
    cfg = config_for("fopdt")
    sp, rt = excitation("fopdt")
    u, y, _, _ = Loop(case, DRIVE_REAL).run(sp, rt)
    res = tune_loop("fl_drive", "fopdt", u, y, DRIVE_REAL, cfg,
                    noise_at_rest(case, DRIVE_REAL))
    from mobility_core.tuning.pipeline import evaluate
    sim_reasons, sim_m = evaluate(res.model, DRIVE_DEFAULT, cfg)
    hand_reasons, hand_m = evaluate(res.model, DRIVE_REAL, cfg)
    h1 = res.accepted and res.gains.kp <= 0.1 and bool(sim_reasons)
    print(f"  1 bench drive: model K={res.model.K:.2f} tau={res.model.tau * 1e3:.0f} ms "
          f"delay={res.model.theta * 1e3:.0f} ms -> kp={res.gains.kp:.3f} ki={res.gains.ki:.3f}"
          f" ({'accepted' if res.accepted else 'rejected'})")
    print(f"      sim gains 0.3/1.0: Ms={sim_m['ms']:.2f}, gate "
          f"{'REJECTS' if sim_reasons else 'accepts'};  hand gains 0.05/0.3: "
          f"Ms={hand_m['ms']:.2f}, Ms(pert)={hand_m['ms_perturbed']:.2f}  -> "
          f"{'PASS' if h1 else 'FAIL'}")
    ok &= h1
    # 2./3. frames chain (Unity effort mode). Our steer plant, not Unity's, so this checks
    #    the mechanism: the kp ceiling falls with fps, and 5.5 is rejected at 30 fps.
    # Identification gains: the interim Unity effort-mode gains at 30 fps (kp 1.8, which
    # jittered), and a gentle set at 10 fps where 1.8 is beyond the limit.
    for fps, kp_hand, base in (
            (30.0, 5.5, dataclasses.replace(STEER_DEFAULT, kp=1.8, ki=0.8, kd=0.08)),
            (10.0, 1.8, dataclasses.replace(STEER_DEFAULT, kp=0.5, ki=0.2, kd=0.0))):
        case = Case("integrating", "frames", MotorParams(gear_ratio=100.0),
                    PlantParams(0.05, 2.0, 3.0, -1.67, 1.67), fps=fps, seed=12)
        scfg = config_for("integrating")
        sp, rt = excitation("integrating")
        u, y, rate, _ = Loop(case, base).run(sp, rt)
        res = tune_loop("fl_steer", "integrating", u, y, base, scfg,
                        noise_at_rest(case, base), rate=rate)
        hand = dataclasses.replace(STEER_DEFAULT, kp=kp_hand)
        hr, hm = evaluate(res.model, hand, scfg)
        kp = res.gains.kp if res.gains else float("nan")
        # The hand gain must be rejected; the tuner must find safe gains below it OR refuse.
        # (At 10 fps no PID is both robust and stiff enough against steer friction, which
        # is why Unity's default moved to setpoint mode: refusing is the right answer.)
        h = bool(hr) and (not res.accepted or kp < kp_hand)
        print(f"  {2 if fps == 30 else 3} frames {fps:.0f} fps steer: delay="
              f"{res.model.theta * 1e3:.0f} ms lag={res.model.tau * 1e3:.0f} ms -> kp={kp:.2f} "
              f"({'accepted' if res.accepted else 'rejected: ' + '; '.join(res.reasons)}); "
              f"kp {kp_hand}: Ms={hm['ms']:.2f}, gate {'REJECTS' if hr else 'accepts'}"
              f"  -> {'PASS' if h else 'FAIL'}")
        ok &= h
    return ok


# -- ESO add-on (steer): gate on the model, then judge on the true plant ---------------
HOLD_BAND_X = float(os.environ.get("ESO_HOLD_BAND_X", "1.0"))  # x PID deadzone
HOLD_CAP_FRAC = float(os.environ.get("ESO_HOLD_CAP_FRAC", "0.5"))
LOAD_DUTY = 0.15     # load step while parked, as duty (x stall torque): scrub / side slope


def load_test(case, gains, cfg, obs=None):
    """Park at verify_amp, then a load torque step (LOAD_DUTY x stall) for 3 s and its
    release. -> (peak |error| rad, IAE rad s) from the step on, true plant, noise-free."""
    quiet = Case(**{**vars(case), "noise": 0.0})
    sp, rt = program([(0.0, 0.5), (cfg.verify_amp, 6.0, cfg.verify_rate)], TS)
    t_on = int(np.argmax(np.isclose(sp, cfg.verify_amp))) * TS + 1.5
    tq = LOAD_DUTY * case.motor.stall_torque
    load = lambda t: tq if t_on <= t < t_on + 3.0 else 0.0  # noqa: E731
    _, _, _, truth = Loop(quiet, gains, obs=obs, load=load).run(sp, rt)
    i = int(t_on / TS)
    e = np.abs(sp[i:] - truth[i:])
    return float(e.max()), float(e.sum() * TS)


def trial_eso(args):
    kind, chain, seed = args
    rng = random.Random(seed)
    case = random_case(kind, chain, rng, seed)
    base = defaults_for(case)
    cfg = config_for(case.kind)
    row = case.describe()
    sigma = noise_at_rest(case, base)
    sp, rt = excitation(case.kind)
    u, y, rate, _ = Loop(case, base).run(sp, rt)
    res = tune_loop("j", case.kind, u, y, base, cfg, noise_sigma=sigma, rate=rate)
    T = case.truth()
    row.update(pid_accepted=res.accepted, b0_true=T["K"] / T["tau"], tau_true=T["tau"])
    if not res.accepted:
        row.update(eso_accepted=False, eso_reasons="PID not accepted")
        return row
    g = res.gains
    gcfg = pipeline.ESOGateConfig(hold_cap_frac=HOLD_CAP_FRAC, hold_band_x=HOLD_BAND_X)
    gate = pipeline.eso_gate(res.model, g, cfg, gcfg)
    row.update(eso_accepted=gate["accepted"], eso_reasons=" | ".join(gate["reasons"]),
               wo=gate["wo"], b0=gate["b0"], tau=gate["tau"], K=res.model.K,
               K_true=T["K"], pred_iae=gate["metrics"].get("pred_iae"),
               pred_pid_iae=gate["metrics"].get("pid_iae"))
    # PID alone on the true plant
    pm = true_response(case, g, cfg)
    row.update(pid_iae=pm["iae"], pid_ok=response_ok(pm, cfg),
               pid_jitter=true_hold_jitter(case, g, cfg),
               pid_stable2x=stable_at(case, g, cfg, 2.0))
    row["pid_load_peak"], row["pid_load_iae"] = load_test(case, g, cfg)
    # Judge the ESO on the true plant whether or not the gate accepted it, so the gate's
    # misses (accepted but bad) and its caution (refused but fine) are both visible.
    obs = pipeline.eso_from_model(res.model, gate["wo"], gcfg,
                                  hold_band=g.deadzone * HOLD_BAND_X)
    ge = dataclasses.replace(g, ki=g.ki * gate["ki_scale"])
    em = true_response(case, ge, cfg, obs)
    row.update(eso_iae=em["iae"], eso_ok=response_ok(em, cfg), eso_flips=em["flips"],
               eso_jitter=true_hold_jitter(case, ge, cfg, obs=obs),
               eso_stable2x=stable_at(case, ge, cfg, 2.0, obs),
               # observer twice as aggressive (b0 underestimated by 2)
               eso_stable_b0half=stable_at(case, ge, cfg, 1.0, dataclasses.replace(
                   obs, b0=obs.b0 * 0.5)))
    row["eso_load_peak"], row["eso_load_iae"] = load_test(case, ge, cfg, obs)
    return row


def summarise_eso(rows, title):
    n = len(rows)
    print(f"\n== ESO add-on, {title}: {n} plants ==")
    tuned = [r for r in rows if r["pid_accepted"]]
    acc = [r for r in tuned if r["eso_accepted"]]
    print(f"  PID accepted {len(tuned)}/{n}; ESO gate accepted {len(acc)}/{len(tuned)}")
    if not tuned:
        return True
    lim = SETTINGS["integrating"][0].hold_jitter_max
    unsafe = [r for r in acc if not (r["eso_stable2x"] and r["eso_stable_b0half"])]
    bad = [r for r in acc if not r["eso_ok"]]
    hunt = [r for r in acc if r["eso_jitter"] > max(lim, r["pid_jitter"])]
    print(f"  accepted but unstable (PID x2 or b0 x0.5)    {len(unsafe)}   <- must be 0")
    print(f"  accepted, true response outside 1.5x limits  {len(bad)}   <- must be 0")
    print(f"  accepted, hunts more than PID and > {math.degrees(lim):.1f} deg  {len(hunt)}"
          "   <- must be 0")
    refused_fine = [r for r in tuned if not r["eso_accepted"] and r["eso_ok"]
                    and r["eso_stable2x"] and r["eso_stable_b0half"]]
    print(f"  refused but fine on the true plant           {len(refused_fine)}")
    if acc:
        f = lambda k: np.array([r[k] for r in acc], float)  # noqa: E731
        b0e = f("b0") / f("b0_true")
        print(f"  b0 from the fit / true b0: median {np.median(b0e):.2f}, "
              f"range {b0e.min():.2f}-{b0e.max():.2f}   (wo chosen: "
              f"{dict(zip(*np.unique(f('wo'), return_counts=True)))})")
        ri = f("eso_iae") / f("pid_iae")
        rp = f("eso_load_peak") / f("pid_load_peak")
        rl = f("eso_load_iae") / f("pid_load_iae")
        print(f"  move IAE  ESO/PID: median {np.median(ri):.2f} (p10 {np.percentile(ri, 10):.2f},"
              f" p90 {np.percentile(ri, 90):.2f})")
        print(f"  load step peak error ESO/PID: median {np.median(rp):.2f}  "
              f"(PID median {np.degrees(np.median(f('pid_load_peak'))):.2f} deg -> ESO "
              f"{np.degrees(np.median(f('eso_load_peak'))):.2f} deg)")
        print(f"  load step IAE ESO/PID: median {np.median(rl):.2f}")
        print(f"  parked jitter: PID median {np.degrees(np.median(f('pid_jitter'))):.2f} deg,"
              f" ESO {np.degrees(np.median(f('eso_jitter'))):.2f} deg")
    rej = [r for r in tuned if not r["eso_accepted"]]
    for r in rej[:4]:
        print(f"    refused: {r['eso_reasons'][:140]}")
    ok = not unsafe and not bad and not hunt
    print(f"  -> ESO safety {'PASS' if ok else 'FAIL'}")
    return ok


def run_eso(n, chains, jobs, csv_path=None):
    tasks = [("integrating", c, 1000 * i + zlib.crc32(f"integrating/{c}".encode()) % 997)
             for c in chains for i in range(n)]
    with Pool(jobs) as pool:
        rows = pool.map(trial_eso, tasks, chunksize=2)
    if csv_path:
        keys = sorted({k for r in rows for k in r})
        with open(csv_path, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=keys)
            w.writeheader()
            w.writerows(rows)
    ok = True
    for c in chains:
        ok &= summarise_eso([r for r in rows if r["chain"] == c], f"steer / {c}")
    return ok


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--n", type=int, default=100, help="plants per scenario")
    ap.add_argument("--scenario", choices=["ideal", "bench", "frames", "all"], default="all")
    ap.add_argument("--kind", choices=["drive", "steer", "all"], default="all")
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    ap.add_argument("--csv")
    ap.add_argument("--hindcasts", action="store_true", help="only the L2 hindcasts")
    ap.add_argument("--faults", action="store_true", help="only the fault cases")
    ap.add_argument("--eso", action="store_true",
                    help="steer ESO add-on: gate on the model, judged on the true plant")
    a = ap.parse_args()
    if a.eso:
        chains = ["ideal", "bench"] if a.scenario == "all" else [a.scenario]
        sys.exit(0 if run_eso(a.n, chains, a.jobs, a.csv) else 1)
    if a.hindcasts or a.faults:
        ok1 = hindcasts() if a.hindcasts else True
        ok2 = faults() if a.faults else True
        ok = ok1 and ok2
        sys.exit(0 if ok else 1)
    chains = ["ideal", "bench", "frames"] if a.scenario == "all" else [a.scenario]
    kinds = {"drive": ["fopdt"], "steer": ["integrating"],
             "all": ["fopdt", "integrating"]}[a.kind]
    ok, cover = run_batch(a.n, [(k, c) for k in kinds for c in chains], a.jobs, a.csv)
    ok &= faults()
    ok &= hindcasts()
    print(f"\nSAFETY {'PASS' if ok else 'FAIL'} (no unsafe acceptances, faults rejected, "
          f"hindcasts)   COVERAGE {'PASS' if cover else 'below target'}")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
