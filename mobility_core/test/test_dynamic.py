import math

import numpy as np

from mobility_core import PID, PIDGains
from mobility_core.dynamic import (G, SlopeEstimator, SlopeFeedforward, SlopeFFConfig,
                                   check_limits, compare, stuck_events, trace_metrics)
from mobility_core.geometry import WheelStation

ST = [WheelStation("fl", 0.5, 0.4), WheelStation("fr", 0.5, -0.4),
      WheelStation("bl", -0.5, 0.4), WheelStation("br", -0.5, -0.4)]


# -- PID hook ----------------------------------------------------------------
def test_u_add_zero_is_bit_identical():
    g = dict(kp=0.3, ki=0.8, kd=0.01, kv=0.06, ks=0.02, i_limit=0.4, hold_i_limit=0.2)
    a, b = PID(PIDGains(**g)), PID(PIDGains(**g))
    rng = np.random.default_rng(0)
    for k in range(500):
        sp, y = math.sin(k * 0.03) * 5, rng.normal(0, 3)
        assert a.update(sp, y, 0.01) == b.update(sp, y, 0.01, u_add=0.0)
        assert a.integral == b.integral


def test_u_add_counts_for_saturation():
    p = PID(PIDGains(kp=0.0, ki=10.0, out_limit=1.0, i_limit=5.0))
    for _ in range(100):
        u = p.update(10.0, 0.0, 0.01, u_add=0.95)
    assert 0.95 <= u <= 1.0
    assert p.integral < 0.06    # anti-windup saw the added duty (0.95 + I > 1)


# -- slope estimator ---------------------------------------------------------
def _imu(pitch, a_fwd=0.0):
    g_b = (G * math.sin(pitch), 0.0, -G * math.cos(pitch))
    return (0.0, 0.0, 0.0), (a_fwd - g_b[0], -g_b[1], -g_b[2])


def test_estimator_converges_to_static_slope():
    est = SlopeEstimator()
    pitch = -math.radians(15)                   # nose up
    for _ in range(1000):
        gyro, f = _imu(pitch)
        est.update(0.01, gyro, f, v_body=(0.0, 0.0))
    assert abs(est.pitch_roll()[0] - pitch) < 1e-3


def _accelerate_on_flat(compensate):
    from mobility_core.dynamic import SlopeEstimatorConfig
    est = SlopeEstimator(SlopeEstimatorConfig(compensate_accel=compensate))
    v = 0.0
    worst = 0.0
    for _ in range(50):                         # parked first (the estimator starts at rest)
        est.update(0.01, *_imu(0.0), v_body=(0.0, 0.0))
    for k in range(300):                        # 3 s of +1.5 m/s^2, as when starting hard
        a = 1.5
        v += a * 0.01
        gyro, f = _imu(0.0, a)
        est.update(0.01, gyro, f, v_body=(v, 0.0))
        worst = max(worst, abs(est.g[0]) / G)
    return worst


def test_braking_or_accelerating_is_not_a_slope():
    assert _accelerate_on_flat(False) > 0.1     # naive tilt is fooled (sin ~ 0.15)
    assert _accelerate_on_flat(True) < 0.02     # own acceleration removed


def test_slip_freezes_the_correction():
    est = SlopeEstimator()
    for _ in range(100):
        est.update(0.01, *_imu(0.0), v_body=(0.0, 0.0))
    for _ in range(200):                        # bogus accel while flagged slipping
        est.update(0.01, (0, 0, 0), (3.0, 0, G), v_body=(0.0, 0.0), slipping=True)
    # frozen, apart from the first samples of the change (the still-rover re-levelling,
    # SlopeEstimatorConfig.still_*, needs |f| steady near G: a slide breaks that at once)
    assert est.trust == 0.0 and abs(est.g[0]) < 0.05


# -- slope feedforward ------------------------------------------------------
def test_ff_sign_and_wheel_direction():
    ff = SlopeFeedforward(ST, SlopeFFConfig(k_slope=0.3, rate_limit=0.0, deadband=0.0))
    g_up = (G * math.sin(-0.2), 0.0, -G * math.cos(0.2))      # nose up
    u = ff.compute(g_up, {s.name: 0.0 for s in ST}, 0.01)
    assert all(abs(x - 0.3 * math.sin(0.2)) < 1e-9 for x in u.values())
    u = ff.compute(g_up, {s.name: math.pi / 2 for s in ST}, 0.01)  # crab sideways
    assert all(abs(x) < 1e-9 for x in u.values())
    u = ff.compute(g_up, {s.name: math.pi for s in ST}, 0.01)      # wheels folded backwards
    assert all(x < 0 for x in u.values())


def test_ff_off_clamp_rate_and_shares():
    st = {s.name: 0.0 for s in ST}
    g_up = (G * math.sin(-0.5), 0.0, -G * math.cos(0.5))
    assert all(v == 0.0 for v in SlopeFeedforward(ST).compute(g_up, st, 0.01).values())
    ff = SlopeFeedforward(ST, SlopeFFConfig(k_slope=2.0, max_duty=0.3, rate_limit=1.0))
    assert max(ff.compute(g_up, st, 0.01).values()) <= 0.01 + 1e-12
    for _ in range(100):
        u = ff.compute(g_up, st, 0.01)
    assert max(u.values()) == 0.3
    sh = SlopeFeedforward(ST, SlopeFFConfig(k_slope=0.3, cg_height=0.5)).shares(g_up)
    assert sh["bl"] > 1.0 > sh["fl"] and abs(sum(sh.values()) - 4.0) < 1e-9


# -- scorecard ---------------------------------------------------------------
def test_scorecard_flags_oscillation_and_compare():
    t = np.arange(0, 10, 0.01)
    sp = np.ones_like(t)
    good = 1 - np.exp(-t / 0.2)
    bad = 1 + 0.3 * np.sin(2 * np.pi * 3 * t)
    mg = trace_metrics(t, sp, good, 0.5 + 0 * t)
    mb = trace_metrics(t, sp, bad, 0.5 + 0.2 * np.sin(2 * np.pi * 3 * t))
    assert mg["osc_flips_per_s"] == 0.0
    assert mb["osc_flips_per_s"] > 4.0
    assert check_limits(mb) and not check_limits(mg)
    c = compare(mb, mg)
    assert c["accept"] and c["J"] < 0.9
    assert not compare(mg, mb)["accept"]


def test_lag_and_stuck():
    t = np.arange(0, 20, 0.01)
    sp = np.sin(t)
    m = trace_metrics(t, sp, np.sin(t - 0.3), sp)
    assert abs(m["lag"] - 0.3) < 0.02
    vb = np.where((t > 5) & (t < 8), 0.0, 0.5)
    ev = stuck_events(t, 0.5 + 0 * t, vb)
    assert len(ev) == 1 and abs(ev[0][0] - 5) < 0.02


# -- k_slope from the autotuner fit, and the parked calibration --------------------------
def test_k_slope_from_fit_matches_motor_model():
    from mobility_core import MotorParams
    from mobility_core.dynamic import k_slope_from_fit, k_slope_from_motor
    m, r, mass = MotorParams(), 0.14985, 107.5
    torque_per_duty = m.gear_ratio * m.kt * m.v_bus / m.resistance
    j_eff = mass * r * r / 4                     # rover mass reflected to one wheel
    b = torque_per_duty / j_eff                  # initial acceleration per duty
    damping = m.gear_ratio ** 2 * m.kt * m.ke / m.resistance
    tau = j_eff / damping
    K = b * tau
    k, why = k_slope_from_fit(K, tau, r, Ts=0.001)
    assert abs(k - k_slope_from_motor(mass, r, m)) < 1e-9
    assert k_slope_from_fit(K, 0.005, r, Ts=0.01)[0] is None     # tau under 2 samples


def test_calibrator_recovers_k_and_cg_height():
    from mobility_core.dynamic import SlopeCalibrator
    st = [WheelStation("fl", 0.372, 0.218), WheelStation("fr", 0.372, -0.218),
          WheelStation("bl", -0.372, 0.218), WheelStation("br", -0.372, -0.218)]
    k_true, h_true = 0.55, 0.25
    ff = SlopeFeedforward(st, SlopeFFConfig(k_slope=k_true, cg_height=h_true,
                                            deadband=0.0, rate_limit=0.0, max_duty=1.0))
    from mobility_core.dynamic import SlopeCalibConfig
    c = SlopeCalibrator(st, k0=0.3, cfg=SlopeCalibConfig(learn_cg=True))
    steer = {s.name: 0.0 for s in ST}
    for deg in (12.0, 20.0, 25.0, 15.0):
        p = -math.radians(deg)
        g = (G * math.sin(p), 0.0, -G * math.cos(p))
        duty = ff.compute(g, steer, 0.01)                 # what the PIDs settle to
        for _ in range(400):
            c.update(0.01, True, 0.0, g, steer, duty)
    assert abs(c.k - k_true) / k_true < 0.05
    assert abs(c.h - h_true) < 0.02


def test_calibrator_gates():
    from mobility_core.dynamic import SlopeCalibrator
    c = SlopeCalibrator(ST, k0=0.3)
    steer = {s.name: 0.0 for s in ST}
    duty = {s.name: 0.2 for s in ST}
    g5 = (G * math.sin(-0.08), 0.0, -G * math.cos(0.08))      # ~4.6 deg: too shallow
    g20 = (G * math.sin(-0.35), 0.0, -G * math.cos(0.35))
    for args in ((True, 0.0, g5, steer), (False, 0.0, g20, steer), (True, 0.05, g20, steer),
                 (True, 0.0, g20, {s.name: 0.6 for s in ST})):
        for _ in range(500):
            assert not c.update(0.01, *args, duty)
    for _ in range(500):
        assert not c.update(0.01, True, 0.0, g20, steer, duty, slipping=True)
    assert c.k == 0.3 and c.n_updates == 0


# -- slip detector -----------------------------------------------------------
def _slip_run(profile, seconds=4.0, dt=0.01):
    """profile(t) -> (true body speed, wheel speed multiplier per wheel dict, body accel)."""
    from mobility_core.dynamic import SlipDetector
    det = SlipDetector(ST, 0.15)
    g = (0.0, 0.0, -G)
    hist = []
    for k in range(int(seconds / dt)):
        t = k * dt
        v, mult, acc = profile(t)
        ws = {s.name: v / 0.15 * mult.get(s.name, 1.0) for s in ST}
        out = det.update(dt, ws, {s.name: 0.0 for s in ST}, gyro=(0, 0, 0),
                         accel=(acc - g[0], 0.0, -g[2]), g=g)
        hist.append((t, out["any"], out["vehicle"], dict(out["wheel"]), out["stuck"]))
    return hist


def test_slip_none_when_gripping_even_braking_hard():
    def prof(t):
        a = 2.0 if t < 1.0 else (-2.0 if t < 2.0 else 0.0)
        v = 2.0 * min(t, 1.0) - 2.0 * max(0.0, min(t, 2.0) - 1.0)
        return v, {}, a
    assert not any(h[1] for h in _slip_run(prof))


def test_slip_one_wheel_spinning():
    def prof(t):
        return 0.5, ({"fl": 2.0} if 1.0 <= t < 2.0 else {}), 0.0
    h = _slip_run(prof)
    assert any(x[3]["fl"] for x in h if 1.2 < x[0] < 2.0)
    assert not any(x[3]["br"] for x in h)
    assert not any(x[1] for x in h if x[0] > 2.6)


def test_slip_all_wheels_spinning_and_stuck():
    # the rover stops dead at t = 1 s (the IMU feels the jolt) but the wheels keep turning
    from mobility_core.dynamic import SlipDetector
    det = SlipDetector(ST, 0.15)
    g = (0.0, 0.0, -G)
    flagged = stuck = False
    for k in range(250):
        t = k * 0.01
        if t < 1.0:
            ws, a = {s.name: 0.5 / 0.15 for s in ST}, 0.0
        else:
            ws, a = {s.name: 0.5 / 0.15 for s in ST}, (-10.0 if t < 1.05 else 0.0)
        out = det.update(0.01, ws, {s.name: 0.0 for s in ST}, gyro=(0, 0, 0),
                         accel=(a, 0.0, G), g=g, v_cmd=0.5)
        if t > 1.3:
            flagged |= out["vehicle"]
            stuck |= out["stuck"]
    assert flagged and stuck


# -- ESO add-on --------------------------------------------------------------
def test_eso_addon_takes_the_load_and_does_not_double_kv():
    from mobility_core.dynamic import DisturbanceObserver, ESOAddConfig
    tau, K = 0.11, 12.0
    b = K / tau
    pid = PID(PIDGains(kp=0.1, ki=0.15, kv=1 / K, i_limit=0.4))
    eso = DisturbanceObserver(ESOAddConfig(b0=b, tau=tau, wo=20))
    w = u = 0.0
    for k in range(600):
        d = 30.0 if k >= 300 else 0.0
        ua = eso.update(w, u, 0.01)
        u = pid.update(3.0, w, 0.01, u_add=ua)
        w += 0.01 * (-w / tau + b * u - d)
        if k == 299:
            assert abs(ua) < 0.01            # no load: the ESO adds nothing (kv not doubled)
    assert abs(ua - d / b) < 0.01           # with the load: the ESO carries it ...
    assert abs(pid.integral) < 0.03         # ... not the integrator
    assert abs(w - 3.0) < 0.05


def test_controller_common_mode_observer():
    from mobility_core.controller import WheelController
    from mobility_core.dynamic import DisturbanceObserver, ESOAddConfig
    obs = DisturbanceObserver(ESOAddConfig(b0=100, tau=0.1, wo=20))
    ctl = WheelController(["fl", "fr"], PIDGains(kp=1), PIDGains(kp=0.1, kv=0.1),
                          drive_observer_common=obs)
    sp = {"fl_steer": 0.0, "fr_steer": 0.0, "fl_drive": 2.0, "fr_drive": 2.0}
    pos = {"fl_steer": 0.0, "fr_steer": 0.0}
    for _ in range(50):
        ctl.update(sp, pos, {"fl_drive": 1.0, "fr_drive": 1.0}, 0.01)
    assert ctl.eso_out["fl_drive"] == ctl.eso_out["fr_drive"]


def test_eso_with_slope_term_does_not_cancel_twice_and_freezes_parked():
    from mobility_core.controller import WheelController
    from mobility_core.dynamic import DisturbanceObserver, ESOAddConfig
    tau, K = 0.11, 12.0
    b = K / tau
    obs = DisturbanceObserver(ESOAddConfig(b0=b, tau=tau, wo=10))
    ctl = WheelController(["fl"], PIDGains(kp=1), PIDGains(kp=0.1, ki=0.15, kv=1 / K, i_limit=0.4),
                          drive_observer_common=obs)
    w, d = 0.0, 30.0
    for k in range(800):
        sp = 3.0 if k < 600 else 0.0
        u = ctl.update({"fl_steer": 0.0, "fl_drive": sp}, {"fl_steer": 0.0}, {"fl_drive": w},
                       0.01, extra={"fl_drive": d / b})          # perfect slope term
        w += 0.01 * (-w / tau + b * u["fl_drive"] - d)
        if k == 590:
            assert abs(ctl.eso_out["fl_drive"]) < 0.02             # nothing left to cancel
            assert abs(w - 3.0) < 0.05
        if k == 650:
            held = ctl.eso_out["fl_drive"]
    assert ctl.eso_out["fl_drive"] == held                         # frozen while parked


def test_observer_float_step_matches_the_matrices():
    from mobility_core.dynamic import DisturbanceObserver, ESOAddConfig
    from mobility_core.dynamic.eso import _observer_matrices
    cfg = ESOAddConfig(order=2, b0=450.0, tau=0.016, wo=20.0)
    obs = DisturbanceObserver(cfg)
    A, B, L = _observer_matrices(2, 450.0, 20.0, 0.01, 0.016)
    z = np.array([0.1, 0.0, 0.0])
    obs.update(0.1, 0.0, 0.01)                       # initialise at the measurement
    z = A @ z + B * 0.0 + L * 0.0
    rng = np.random.default_rng(1)
    for _ in range(50):
        y, u = float(rng.normal(0.1, 0.05)), float(rng.uniform(-0.3, 0.3))
        obs.update(y, u, 0.01)
        z = A @ z + B * u + L * (y - z[0])
        z[-1] = max(-cfg.out_limit * cfg.b0, min(cfg.out_limit * cfg.b0, z[-1]))
    assert np.allclose(obs.z, z, rtol=1e-12, atol=1e-12)


def test_observer_hold_eases_the_push_below_friction():
    from mobility_core.dynamic import DisturbanceObserver, ESOAddConfig
    obs = DisturbanceObserver(ESOAddConfig(order=2, b0=450.0, tau=0.016, wo=20.0,
                                           angular=True, hold_band=0.007, hold_cap=0.02))
    assert not obs.in_hold(0.01, 0.0) and not obs.in_hold(0.001, 0.5)
    assert obs.in_hold(0.005, 0.0) and obs.in_hold(2 * math.pi + 0.005, 0.0)   # wrapped
    obs.update(0.0, 0.0, 0.01)
    obs.u_add = 0.06                                  # learnt while moving (friction)
    obs.z[-1] = -0.06 * 450.0
    outs = [obs.update(0.3, 0.0, 0.01, freeze=True) for _ in range(10)]
    assert outs[0] == 0.06 - 2.0 * 0.01              # eased at rate_limit, not a jump
    assert all(a >= b for a, b in zip(outs, outs[1:]))
    assert outs[-1] == 0.02                           # ends at the cap (below friction)
    assert abs(obs.f_hat + 0.02 * 450.0) < 1e-9       # state consistent: bumpless restart
    assert obs.z[0] == 0.3 and obs.z[1] == 0.0


def test_controller_holds_steer_observer_parked_on_target():
    from mobility_core.controller import WheelController
    from mobility_core.dynamic import DisturbanceObserver, ESOAddConfig
    obs = DisturbanceObserver(ESOAddConfig(order=2, b0=450.0, tau=0.016, wo=20.0,
                                           angular=True, hold_band=0.007, hold_cap=0.0))
    ctl = WheelController(["fl"], PIDGains(kp=3, deadzone=0.007), PIDGains(kp=0.1),
                          observers={"fl_steer": obs})
    vel = {"fl_drive": 0.0, "fl_steer": 0.0}
    for _ in range(20):                               # off target: observer runs
        ctl.update({"fl_steer": 0.3, "fl_drive": 0.0}, {"fl_steer": 0.2}, vel, 0.01)
    assert ctl.eso_out["fl_steer"] != 0.0
    for _ in range(100):                              # on target, steady: eased to 0
        ctl.update({"fl_steer": 0.3, "fl_drive": 0.0}, {"fl_steer": 0.297}, vel, 0.01)
    assert ctl.eso_out["fl_steer"] == 0.0


def test_eso_gate_on_a_model():
    from mobility_core.tuning import pipeline
    from mobility_core.tuning.sysid import Model
    cfg, _ = pipeline.loop_settings({}, "steer")
    m = Model("integrating", K=6.0, tau=0.03, theta=0.02, friction=0.05, Ts=0.01, hold=5)
    g = PIDGains(kp=2.0, ki=1.0, kd=0.08, kr=1 / 6.0, i_limit=0.3, deadzone=0.007)
    r = pipeline.eso_gate(m, g, cfg)
    assert r["b0"] == 6.0 / 0.03 and r["tau"] == 0.03 and r["wo"] in (20.0, 15.0, 10.0)
    assert r["hold_band"] == 0.007 and abs(r["hold_cap"] - 0.5 * 0.05) < 1e-12
    assert "pred_load_iae" in r["metrics"]
    bad = pipeline.eso_gate(Model("integrating", K=0.0, tau=0.03, theta=0.0, friction=0.0,
                                  Ts=0.01), g, cfg)
    assert not bad["accepted"] and bad["reasons"] == ["no usable model"]


def test_model_simulation_unchanged_without_observer():
    from mobility_core.tuning import validate
    from mobility_core.tuning.sysid import Model
    m = Model("integrating", K=6.0, tau=0.03, theta=0.02, friction=0.05, Ts=0.01)
    g = PIDGains(kp=2.0, ki=1.0, kd=0.08, i_limit=0.3)
    sp = np.r_[np.zeros(50), np.full(300, 0.3)]
    y0, u0 = validate.simulate_closed_loop(m, g, sp)
    y1, u1 = validate.simulate_closed_loop(m, g, sp, observer=None, load=np.zeros(len(sp)))
    assert np.array_equal(y0, y1) and np.array_equal(u0, u1)


# -- stall guard ---------------------------------------------------------------
def test_pid_duty_window_is_identical_when_unused_and_does_not_wind_up():
    g = PIDGains(kp=0.3, ki=1.0, kv=0.0625, i_limit=0.5, out_limit=1.0)
    a, b = PID(g), PID(PIDGains(**vars(g)))
    for k in range(300):
        y = 0.01 * k
        ua = a.update(2.0, y, 0.01)
        ub = b.update(2.0, y, 0.01, u_lim=(-1.0, 1.0))
        assert ua == ub and a.integral == b.integral and a.saturated == b.saturated
    c = PID(PIDGains(**vars(g)))
    for _ in range(500):                        # blocked: error stays large
        u = c.update(2.0, 0.0, 0.01, u_lim=(-0.1, 0.1))
    assert u == 0.1 and c.saturated
    assert c.integral < 0.1                     # conditional integration: no wind-up


def test_motor_current_and_duty_window():
    from mobility_core.dynamic import MotorElec
    m = MotorElec(v_bus=24.0, resistance=0.5, ke=0.03, gear_ratio=50.0)
    assert m.current(1.0, 0.0) == 48.0          # stall: all of the voltage across R
    w = 24.0 / (0.03 * 50.0)                    # no-load speed: back-EMF = V
    assert abs(m.current(1.0, w)) < 1e-9
    lo, hi = m.duty_window(10.0, 0.0)
    assert abs(hi - 10.0 * 0.5 / 24.0) < 1e-12 and abs(lo + hi) < 1e-12
    lo, hi = m.duty_window(10.0, w)             # at speed the window moves with back-EMF
    assert abs(m.current(hi, w) - 10.0) < 1e-9 and lo <= 0.0 <= hi


def _guard_run(blocked_from, blocked_to, free_under=None, steps=1500, cfg=None,
               free_after=1.2):
    """One drive wheel on the motor model; blocked in [from, to) s. free_under: a duty
    that frees it after free_after s of push at or above it (a curb that a sustained push
    can climb; longer than the stall detection, so the probe is what frees it)."""
    from mobility_core import JointPlant, MotorParams, PlantParams
    from mobility_core.controller import WheelController
    from mobility_core.dynamic import MotorElec, StallGuard
    m = MotorParams(gear_ratio=50.0)
    plant = JointPlant(m, PlantParams(0.3, 0.5, 2.0))
    g = StallGuard({"fl_drive": MotorElec.from_motor_params(m)}, cfg)
    ctl = WheelController(["fl"], PIDGains(kp=3),
                          PIDGains(kp=0.3, ki=1.0, kv=0.0625, i_limit=0.5, hold_i_limit=0.3),
                          stall_guard=g)
    imax, freed, pushed = 0.0, False, 0.0
    for k in range(steps):
        t = k * 0.01
        u = ctl.update({"fl_steer": 0.0, "fl_drive": 2.0}, {"fl_steer": 0.0},
                       {"fl_steer": 0.0, "fl_drive": plant.vel}, 0.01)["fl_drive"]
        stuck = blocked_from <= t < blocked_to and not freed
        if stuck and free_under is not None:
            pushed = pushed + 0.01 if u >= free_under else 0.0
            if pushed >= free_after:
                freed, stuck = True, False
        if stuck:
            plant.vel = 0.0
        else:
            for _ in range(10):
                plant.step(u, 0.001)
        imax = max(imax, abs(g.j["fl_drive"].current))
    return g, imax, freed


def test_guard_blocks_a_wheel_that_more_push_cannot_free():
    g, imax, _ = _guard_run(2.0, 100.0)
    ev = [e[3] for e in g.pop_events() if e[0] >= 2.0]   # a start from rest may flag
    assert ev[:3] == ["stall?", "probe", "blocked"]      # stall? for a moment: harmless
    assert g.j["fl_drive"].state == "blocked" and g.blocked() == ["fl_drive"]
    assert imax <= 30.0 + 1e-6                  # never above i_peak
    assert abs(g.j["fl_drive"].current) <= 5.0 + 1e-6   # gentle push while blocked
    assert g.j["fl_drive"].retries == 3         # retried, then gave up


def test_guard_probe_frees_a_wheel_when_more_push_helps():
    g, _, freed = _guard_run(2.0, 100.0, free_under=0.5)
    ev = [(e[2], e[3]) for e in g.pop_events() if e[0] >= 2.0]
    assert freed and ("probe", "ok") in ev and g.j["fl_drive"].state == "ok"


def test_guard_heat_limit_falls_to_the_continuous_rating():
    from mobility_core.dynamic import StallConfig
    g, _, _ = _guard_run(1.0, 100.0, steps=6000,
                         cfg=StallConfig(t_cool=0.5, max_retries=1000, heat_retry=10.0,
                                         i_blocked=30.0, tau_th=5.0))
    st = g.j["fl_drive"]
    assert st.heat < 1.05 and abs(st.current) <= 10.0 + 0.5   # settles at i_cont


def test_guard_parked_hold_is_flagged_not_released_by_default():
    from mobility_core.dynamic import MotorElec, StallGuard
    g = StallGuard({"fl_drive": MotorElec()})
    for _ in range(100):
        lims = g.update(0.01, {"fl_drive": 0.45}, {"fl_drive": 0.0}, {"fl_drive": False})
    assert g.j["fl_drive"].state == "hold_hot"
    assert lims["fl_drive"][1] >= 0.45          # the hold is not cut (hold_policy warn)


def test_guard_ignores_speed_ripple_around_zero():
    """A blocked wheel whose encoder ripples +/-0.4 rad/s (Unity's faceted wheels) must
    still read as stalled and must not count the ripple as progress."""
    from mobility_core.dynamic import MotorElec, StallGuard
    g = StallGuard({"fl_drive": MotorElec()})
    for k in range(400):
        w = 0.4 * math.sin(2 * math.pi * 8 * k * 0.01)
        g.update(0.01, {"fl_drive": 0.6}, {"fl_drive": w}, {"fl_drive": True})
    assert g.j["fl_drive"].state == "blocked"


# -- stall guard on slopes: overload alarm, retreat, no false alarms --------------------
def _slope_run(load, sp_fn, T, retreat=True, wall_at=None):
    """One drive wheel carrying a quarter of a 107.5 kg rover; load = gravity torque."""
    from mobility_core import JointPlant, MotorParams, PlantParams
    from mobility_core.controller import RetreatConfig, WheelController
    from mobility_core.dynamic import MotorElec, StallGuard
    m = MotorParams(gear_ratio=50.0)
    p = JointPlant(m, PlantParams(0.3 + 107.5 / 4 * 0.15 ** 2, 0.5, 2.0))
    g = StallGuard({"fl_drive": MotorElec.from_motor_params(m)})
    ctl = WheelController(["fl"], PIDGains(kp=3),
                          PIDGains(kp=0.3, ki=1.0, kv=0.0625, ks=0.03, i_limit=0.5,
                                   hold_i_limit=0.3), stall_guard=g,
                          retreat=RetreatConfig() if retreat else None)
    x, vback, alarm_t, states = 0.0, 0.0, None, set()
    for k in range(int(T / 0.01)):
        t = k * 0.01
        sp = sp_fn(t, ctl)
        u = ctl.update({"fl_steer": 0.0, "fl_drive": sp}, {"fl_steer": 0.0},
                       {"fl_steer": 0.0, "fl_drive": p.vel}, 0.01)["fl_drive"]
        x0 = p.pos
        for _ in range(10):
            p.step(u, 0.001, load_torque=-load)
            if wall_at is not None and p.pos * 0.15 >= wall_at and p.vel > 0:
                p.vel = 0.0
        x += (p.pos - x0) * 0.15
        vback = max(vback, -p.vel * 0.15)
        states.add(g.j["fl_drive"].state)
        if ctl.alarm is not None and alarm_t is None:
            alarm_t = t
    return dict(x=x, vback=vback, alarm_t=alarm_t, states=states, ctl=ctl, guard=g)


GRAV = 107.5 / 4 * 9.80665 * 0.15          # N m per wheel on a vertical wall


def _up(v):
    def f(t, ctl):
        if ctl.alarm is not None and ctl.alarm["state"] == "hold":
            return 0.0                       # the planner reacts to the alarm
        return min(v, 5.5 * t)
    return f


def test_overload_motor_too_weak_raises_alarm_and_does_not_run_away():
    r = _slope_run(75.0, _up(2.67), 15.0)    # more than the 72 N m stall torque
    assert r["alarm_t"] is not None and r["alarm_t"] < 3.0
    # without the braking rule it ran away at 2.2 m/s; now it backs down under control
    # (as fast as a motor that cannot even hold this load allows)
    assert r["vback"] < 0.6


def test_overload_heat_limited_slope_backs_down_then_holds():
    r = _slope_run(GRAV * math.sin(math.radians(30)), _up(2.67), 80.0)
    assert r["alarm_t"] is not None
    assert r["vback"] < 0.3                  # never rolls away
    assert r["x"] > 8.0                      # it climbed, then backed off only ~2 m


def test_retreat_never_backs_past_the_ground_just_driven():
    # The retreat cannot see behind the rover: it may only back over ground it has just
    # crossed under the current command (RetreatConfig.cap_to_driven).
    seen = []
    def up(t, ctl):
        a = ctl.alarm
        if a is not None and a["state"] == "retreat":
            seen.append((a["travel"], a["limit"]))
        if a is not None and a["state"] == "hold":
            return 0.0
        return min(2.67, 5.5 * t)
    # heat-limited 30 deg climb: drove far, so the 2 m max_travel is the binding limit
    r = _slope_run(GRAV * math.sin(math.radians(30)), up, 80.0)
    assert r["alarm_t"] is not None and seen
    assert all(tr <= lim + 0.05 for tr, lim in seen)
    assert seen[-1][1] == r["ctl"].retreat.max_travel
    # load above the stall torque: overload right after the start, nothing driven, so
    # the cap is 0 and it holds at once (any rollback is the motor being too weak)
    seen.clear()
    r2 = _slope_run(75.0, up, 3.0)
    assert r2["alarm_t"] is not None
    assert all(lim < 0.5 for _, lim in seen)
    assert any("at most 0.00 rad" in m for k, m in r2["ctl"].alarm_events if k == "overload")


def test_retreat_cap_uses_net_driven_distance():
    from mobility_core.controller import RetreatConfig, WheelController
    from mobility_core.dynamic import MotorElec, StallGuard
    ctl = WheelController(["fl"], PIDGains(kp=3), PIDGains(kp=0.3),
                          stall_guard=StallGuard({"fl_drive": MotorElec()}),
                          retreat=RetreatConfig())
    drives = ["fl_drive"]
    for _ in range(100):                      # 1 s forward at 2 rad/s under +command
        ctl._track_driven({"fl_drive": 2.0}, {"fl_drive": 2.0}, drives, 0.01)
    assert abs(ctl.driven - 2.0) < 1e-6
    for _ in range(50):                       # rolled back 0.5 s at 1 rad/s, same command
        ctl._track_driven({"fl_drive": 2.0}, {"fl_drive": -1.0}, drives, 0.01)
    assert abs(ctl.driven - 1.5) < 1e-6
    ctl._track_driven({"fl_drive": 0.0}, {"fl_drive": 0.0}, drives, 0.01)
    assert ctl.driven == 0.0                  # command stopped: new motion, new ground


def test_no_overload_on_climbable_slope_with_hill_starts_and_reversal():
    def prof(t, ctl):
        if t < 1: return 0.0
        if t < 8: return min(2.67, 5.5 * (t - 1))
        if t < 11: return max(0.0, 2.67 - 5.5 * (t - 8))     # stop on the slope
        if t < 18: return min(2.67, 5.5 * (t - 11))           # hill start
        if t < 25: return max(-2.0, 2.67 - 5.5 * (t - 18))    # reverse: back down
        return 0.0
    r = _slope_run(GRAV * math.sin(math.radians(20)), prof, 28.0)
    assert r["alarm_t"] is None and "overload" not in r["states"]


def test_no_overload_on_step_reversals_on_flat():
    def prof(t, ctl):
        return [0.0, 3.0, -3.0, 3.0, -3.0, 0.0][min(5, int(t / 1.2))]
    r = _slope_run(0.0, prof, 7.5)
    assert r["alarm_t"] is None


def test_no_overload_against_a_wall_on_flat_ground():
    r = _slope_run(0.0, _up(2.67), 20.0, wall_at=0.5)
    assert r["alarm_t"] is None and "blocked" in r["states"]


def test_braking_side_never_limited():
    from mobility_core.dynamic import MotorElec, StallGuard
    g = StallGuard({"fl_drive": MotorElec()})
    for _ in range(100):                      # rolling backwards fast, asked forward
        lims = g.update(0.01, {"fl_drive": 0.5}, {"fl_drive": -3.0}, {"fl_drive": True},
                        direction={"fl_drive": 1})
    assert lims["fl_drive"][1] == 1.0         # the forward (braking) side is open


# -- CBF safety filter (prototype, dynamic/cbf.py) ----------------------------------------
def test_cbf_heat_limit_is_peak_cold_and_continuous_at_budget():
    from mobility_core.dynamic import CbfConfig, CbfFilter
    c = CbfConfig()
    assert abs(CbfFilter.heat_limit(c, 0.0) - c.i_peak) < 1e-9
    assert abs(CbfFilter.heat_limit(c, 1.0) - c.i_cont) < 1e-9
    assert CbfFilter.heat_limit(c, 1.05) < c.i_cont          # over budget: cools down
    lims = [CbfFilter.heat_limit(c, h / 10) for h in range(11)]
    assert all(a > b for a, b in zip(lims, lims[1:]))        # smooth, falling


def test_cbf_window_contains_zero_and_parked_is_free():
    from mobility_core.dynamic import CbfFilter, MotorElec
    f = CbfFilter({"fl_drive": MotorElec()})
    w = f.update(0.01, {"fl_drive": 0.0}, {"fl_drive": 0.0}, {"fl_drive": False})
    assert w["fl_drive"] == (-1.0, 1.0)
    for _ in range(50):
        w = f.update(0.01, {"fl_drive": 0.5}, {"fl_drive": 3.0}, {"fl_drive": True},
                     direction={"fl_drive": 1}, targets={"fl_drive": 3.0})
    lo, hi = w["fl_drive"]
    assert lo <= 0.0 <= hi < 1.0


def test_cbf_rollaway_lifts_the_push_beyond_the_heat_window_and_reports():
    from mobility_core.dynamic import CbfFilter, MotorElec
    f = CbfFilter({"fl_drive": MotorElec()})
    f.j["fl_drive"].heat = 1.1                # hot motor: the heat window is narrow
    u = 0.3
    for _ in range(60):                       # asked forward, rolling back at 2 rad/s
        f.update(0.01, {"fl_drive": u}, {"fl_drive": -2.0}, {"fl_drive": True},
                 direction={"fl_drive": 1}, targets={"fl_drive": 2.0})
        g = f.j["fl_drive"]
        u = f.post("fl_drive", min(0.3, g.hi))
    assert u > g.hi                           # the hard rule beat the soft one
    assert f.overloaded() == ["fl_drive"] and g.state == "overload"
    f.update(0.01, {"fl_drive": u}, {"fl_drive": 0.0}, {"fl_drive": False})
    assert f.overloaded() == []               # the command stopped: report cleared


def test_cbf_end_to_end_overload_and_no_alarm_on_climbable_slope():
    import random
    import sys, os
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "tools"))
    import stall_fp_sim as S
    S.METHOD.update({"name": "cbf", "retreat": False, "cfg": {}})
    base = dict(v_bus=24.0, r_scale=1.0, noise=0.0, ripple=0.0, hold=1, delay=0, seed=3,
                extra="none")
    r = S.run_case(dict(base, normal=False, kind="climb", v=2.0, slope=None, load=80.0))
    assert r["alarm_t"] is not None and r["alarm_t"] < 2.0
    r = S.run_case(dict(base, normal=False, kind="climb", v=2.0, slope=35.0))
    assert r["alarm_t"] is not None and r["heat_alarm"] < 1.0
    r = S.run_case(dict(base, normal=True, kind="stopgo", v=2.5, slope=20.0))
    assert r["alarm_t"] is None
    S.METHOD.update({"name": "stall", "retreat": True, "cfg": {}})


# -- parked supervisor: a hold that overheats on a slope -------------------------------
def _park_run(method, up=True, T=120.0, retrace=True):
    """Flat for x < 0.5 m, 30 deg beyond. Drive 2.5 m (up, or down from x 4 m), park."""
    from mobility_core import JointPlant, MotorParams, PlantParams
    from mobility_core.controller import RetreatConfig, WheelController
    from mobility_core.dynamic import CbfConfig, CbfFilter, MotorElec, StallGuard
    m = MotorParams(gear_ratio=50.0)
    J = 0.3 + 107.5 / 4 * 0.15 ** 2
    p = JointPlant(m, PlantParams(J, 0.5, 2.0))
    me = MotorElec.from_motor_params(m)
    if method == "cbf":
        b0 = m.kt * 50 * m.v_bus / (m.resistance * J)
        a = (m.kt * m.ke * 2500 / m.resistance + 0.5) / J
        g = CbfFilter({"fl_drive": me}, CbfConfig(b0=b0, a=a))
    else:
        g = StallGuard({"fl_drive": me})
    ctl = WheelController(["fl"], PIDGains(kp=3),
                          PIDGains(kp=0.3, ki=1.0, kv=0.0625, ks=0.03, i_limit=0.5,
                                   hold_i_limit=0.3), stall_guard=g,
                          park_retrace=RetreatConfig() if retrace else None)
    x = 0.0 if up else 4.0
    v = 2.0 if up else -2.0
    t_drive = 2.5 / 0.3
    out = dict(x_min=x, x_max=x, events=[], states=set(), heat_max=0.0)
    for k in range(int(T / 0.01)):
        t = k * 0.01
        sp = v if t < t_drive else 0.0
        u = ctl.update({"fl_steer": 0.0, "fl_drive": sp}, {"fl_steer": 0.0},
                       {"fl_steer": 0.0, "fl_drive": p.vel}, 0.01)["fl_drive"]
        load = 0.0 if x < 0.5 else 107.5 / 4 * 9.80665 * 0.15 * 0.5
        x0 = p.pos
        for _ in range(10):
            p.step(u, 0.001, load_torque=-load)
        x += (p.pos - x0) * 0.15
        out["x_min"], out["x_max"] = min(out["x_min"], x), max(out["x_max"], x)
        out["events"] += ctl.alarm_events
        ctl.alarm_events = []
        out["heat_max"] = max(out["heat_max"], g.j["fl_drive"].heat)
        if ctl.alarm is not None:
            out["states"].add(ctl.alarm["state"])
    out["x_end"], out["alarm"] = x, ctl.alarm
    return out


def test_parked_hot_hold_alarms_and_retraces_down_to_flat_ground():
    for method in ("cbf", "guard"):
        r = _park_run(method)
        kinds = [k for k, _ in r["events"]]
        assert "parked_hot" in kinds, method
        assert "retreat" in r["states"], method
        assert 0.0 <= r["x_end"] < 0.7, (method, r["x_end"])       # back on the flat
        assert r["alarm"] is not None and r["alarm"]["state"] == "hold"   # operator acks


def test_parked_hot_hold_after_driving_down_alarms_but_does_not_climb():
    r = _park_run("cbf", up=False)
    kinds = [k for k, _ in r["events"]]
    assert "parked_hot" in kinds
    assert "retreat" not in r["states"]
    assert r["x_max"] <= 4.0 + 1e-6                 # never drove back up
    assert any("uphill" in m for k, m in r["events"] if k == "parked_hot")


def test_parked_hot_hold_alarm_only_when_retrace_off():
    r = _park_run("cbf", retrace=False)
    assert any(k == "parked_hot" for k, _ in r["events"])
    assert "retreat" not in r["states"] and r["x_end"] > 2.0


# -- CBF filter: measured current and traction (DYNAMIC_PID.md section 11) ------------------
def _cbf_drive(**kw):
    from mobility_core.dynamic import CbfConfig, CbfFilter, MotorElec
    return CbfFilter({"fl_drive": MotorElec()}, CbfConfig(**kw))


def _step(f, u=0.3, w=5.0, move=True, s=1, tgt=5.0, n=1, dt=0.01, meas=None, ground=None):
    out = None
    for _ in range(n):
        if meas is not None:
            f.set_measured({"fl_drive": meas})
        if ground is not None:
            f.set_ground({"fl_drive": ground})
        out = f.update(dt, {"fl_drive": u}, {"fl_drive": w}, {"fl_drive": move},
                       direction={"fl_drive": s}, targets={"fl_drive": tgt})
        u = f.post("fl_drive", u) if move else u
    return out


def test_cbf_heat_follows_the_sensor_not_the_model_and_falls_back_when_stale():
    f = _cbf_drive()
    # The model thinks ~0 A (duty matches back-EMF), the sensor reads 20 A: heat follows 20 A.
    u0 = 0.03 * 50 * 5.0 / 24.0
    _step(f, u=u0, w=5.0, n=1000, meas=20.0)
    g = f.j["fl_drive"]
    assert g.src == "sensor" and abs(g.i_meas_f - 20.0) < 0.5
    assert g.heat > 0.5                      # (20/10)^2 = 4 is the steady state
    h = g.heat
    _step(f, u=u0, w=5.0, n=1000)            # no new readings: stale -> the model (~0 A)
    assert g.src == "model" and g.heat < h


def test_cbf_sensor_noise_is_filtered_before_heating():
    import random
    rng = random.Random(1)
    f = _cbf_drive()
    for _ in range(3000):                    # true 0 A, 1 A noise, 30 s
        _step(f, u=0.0, w=0.0, move=False, meas=rng.gauss(0.0, 1.0))
    # unfiltered, (1 A)^2 noise would read as heat 0.01 / 10 A^2 ... and much more on the
    # steering's 2.5 A rating; filtered it stays far below
    assert f.j["fl_drive"].heat < 0.003


def test_cbf_reports_sensor_model_mismatch_and_learns_the_ratio():
    f = _cbf_drive()
    u = 0.5
    w = 5.0
    est = (u * 24.0 - 0.03 * 50 * w) / 0.5        # 21 A
    _step(f, u=u, w=w, n=800, meas=2.0 * est)
    g = f.j["fl_drive"]
    assert g.mismatch and any("sensor" in e[4] for e in g.events)
    assert 1.5 < g.k <= 2.0
    # with k ~2 the duty window is narrower than the model alone would allow
    lo, hi = g.lo, g.hi
    f2 = _cbf_drive(use_measured=False)
    f2.j["fl_drive"].heat = g.heat
    lo2, hi2 = _step(f2, u=u, w=w)["fl_drive"]
    assert hi < hi2


def test_cbf_traction_cap_is_inactive_while_gripping_and_cuts_a_spinning_wheel():
    f = _cbf_drive()
    _step(f, u=0.3, w=5.0, n=200, ground=5.0)      # gripping: wheel = ground
    g = f.j["fl_drive"]
    steady = (5.0 * 5.0 - g.d_hat) / 80.0          # the push that holds this speed
    assert g.u_t is not None and g.u_t > steady + 0.2 and not g.trac_bind
    f = _cbf_drive()
    _step(f, u=0.3, w=5.0, n=50, ground=5.0)
    out = _step(f, u=0.9, w=15.0, n=100, ground=5.0)   # spinning 3x the ground speed
    g = f.j["fl_drive"]
    assert g.u_t == 0.0 and out["fl_drive"][1] == 0.0   # push cut to zero, never reversed
    assert g.trac_bind


def test_cbf_reports_slipping_cannot_hold_when_the_rover_slides_back():
    f = _cbf_drive()
    g = f.j["fl_drive"]
    # rover sliding back (ground -1 rad/s) while asked forward, the wheel spinning forward
    for _ in range(300):
        f.set_ground({"fl_drive": -1.0})
        f.update(0.01, {"fl_drive": 0.4}, {"fl_drive": 2.0}, {"fl_drive": True},
                 direction={"fl_drive": 1}, targets={"fl_drive": 3.0})
        u = f.post("fl_drive", min(0.4, g.hi))    # the PID is clamped to the window
    assert g.trac_bind and u < 0.4             # the spin is cut
    assert g.slip_hold and any("slipping, cannot hold" in e[4] for e in g.events)


def test_slip_detector_reports_ground_speed_per_wheel():
    from mobility_core.dynamic import SlipConfig, SlipDetector
    st = [WheelStation("fl", 0.37, 0.22), WheelStation("fr", 0.37, -0.22),
          WheelStation("bl", -0.37, 0.22), WheelStation("br", -0.37, -0.22)]
    d = SlipDetector(st, 0.1, SlipConfig())
    ws = {s.name: 5.0 for s in st}
    o = d.update(0.01, ws, {s.name: 0.0 for s in st})
    assert all(abs(o["ground"][s.name] - 0.5) < 1e-6 for s in st)


def test_slope_estimate_recovers_from_bad_start_while_slip_flagged():
    """A knock at the first sample tilts the gravity estimate; the slip detector (which
    trusts that estimate) then flags slip. Standing still, the estimate must recover."""
    import math
    from mobility_core.dynamic.slope import SlopeEstimator, G
    est = SlopeEstimator()
    est.update(0.01, (0.0, 0.0, 0.0), (2.0, 0.0, 9.6), v_body=(0.0, 0.0))   # knocked start
    assert abs(math.degrees(est.pitch_roll()[0])) > 8.0
    import random
    rnd = random.Random(3)
    for _ in range(1500):                     # 15 s parked, level, Unity-like 1 m/s^2 jitter
        f = tuple(x + rnd.gauss(0.0, 1.0) for x in (0.0, 0.0, G))
        est.update(0.01, (0.0, 0.0, 0.0), f, v_body=(0.0, 0.0), slipping=True)
    assert abs(math.degrees(est.pitch_roll()[0])) < 1.5
    # moving and slipping: no correction (wheel speed says nothing about the body)
    est2 = SlopeEstimator()
    est2.update(0.01, (0.0, 0.0, 0.0), (2.0, 0.0, 9.6), v_body=(0.0, 0.0))
    p0 = est2.pitch_roll()[0]
    for _ in range(200):
        est2.update(0.01, (0.0, 0.0, 0.0), (0.0, 0.0, G), v_body=(0.5, 0.0), slipping=True)
    assert est2.pitch_roll()[0] == p0
