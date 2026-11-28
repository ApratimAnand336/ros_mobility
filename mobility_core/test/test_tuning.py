"""L0 tests of the autotuner maths (mobility_core.tuning) and bumpless gain changes."""
import dataclasses
import math

import numpy as np
import pytest

from mobility_core import PID, JointPlant, MotorParams, PIDGains, PlantParams
from mobility_core.controller import WheelController
from mobility_core.tuning import (TuneConfig, drive_legs, program, simc, steer_legs,
                                  tune_loop)
from mobility_core.tuning import sysid, validate
from mobility_core.tuning.pipeline import TuneResult, check_bounds, consistency
from mobility_core.tuning.sysid import Model

TS = 0.01
DRIVE = PIDGains(kp=0.3, ki=1.0, kv=0.0625, ks=0.03, i_limit=0.5, hold_i_limit=0.3)
STEER = PIDGains(kp=3.0, ki=1.0, kd=0.1, kr=0.125, i_limit=0.3, d_filter_tau=0.01,
                 deadzone=0.002)


def truth(m: MotorParams, p: PlantParams):
    drive = m.gear_ratio * m.kt * m.v_bus * m.efficiency / m.resistance
    B = m.gear_ratio ** 2 * m.kt * m.ke * m.efficiency / m.resistance + p.viscous
    return drive / B, p.inertia / B, p.coulomb / drive


def closed_loop_log(kind, plant, gains, sp, rt, delay=0, noise=0.0, seed=0):
    """Excite a JointPlant through a PID (as the autotuner does) -> (u, y, rate)."""
    rng = np.random.default_rng(seed)
    pid = PID(dataclasses.replace(gains))
    buf = [0.0] * delay
    us, ys, rs = [], [], []
    for k in range(len(sp)):
        y = plant.pos if kind == "integrating" else plant.vel
        y = y + (rng.normal(0.0, noise) if noise else 0.0)
        rate = plant.vel if kind == "integrating" else None
        u = pid.update(sp[k], y, TS, measured_rate=rate, setpoint_rate=rt[k])
        us.append(u)
        ys.append(y)
        rs.append(plant.vel)
        buf.append(u)
        ua = buf.pop(0)
        for _ in range(10):
            plant.step(ua, TS / 10)
    return np.array(us), np.array(ys), np.array(rs)


def drive_case(delay=0, noise=0.0, coulomb=2.0):
    m, p = MotorParams(gear_ratio=50.0), PlantParams(0.3, 0.5, coulomb)
    sp, rt = program(drive_legs([1.0, 2.0, 3.0], 1.2, 4.0), TS)
    u, y, _ = closed_loop_log("fopdt", JointPlant(m, p), DRIVE, sp, rt, delay, noise)
    return m, p, u, y


def steer_case(delay=0, noise=0.0):
    m, p = MotorParams(gear_ratio=100.0), PlantParams(0.05, 2.0, 3.0, -1.67, 1.67)
    sp, rt = program(steer_legs([0.2, 0.35], 1.0, 0.5, [0.5, 1.5]), TS)
    gains = STEER if delay <= 3 else dataclasses.replace(STEER, kp=1.0, ki=0.3, kd=0.03)
    u, y, r = closed_loop_log("integrating", JointPlant(m, p), gains, sp, rt, delay, noise)
    return m, p, u, y, r, gains


# -- identification ------------------------------------------------------------------
def test_fit_recovers_synthetic_fopdt_exactly():
    true = Model("fopdt", K=12.0, tau=0.08, theta=0.05, friction=0.03, Ts=TS)
    rng = np.random.default_rng(1)
    u = np.repeat(rng.uniform(-0.4, 0.4, 40), 50)
    y = sysid.simulate_open_loop(true, u)
    m = sysid.fit("fopdt", u, y, TS)
    assert m.K == pytest.approx(12.0, rel=0.02)
    assert m.tau == pytest.approx(0.08, rel=0.05)
    assert m.delay_steps == 5
    assert m.friction == pytest.approx(0.03, abs=0.005)
    assert m.r2 > 0.99


@pytest.mark.parametrize("delay", [0, 5, 10])
def test_fit_drive_from_closed_loop_plant(delay):
    mp, pp, u, y = drive_case(delay)
    K, tau, fric = truth(mp, pp)
    m = sysid.fit("fopdt", u, y, TS)
    assert m.K == pytest.approx(K, rel=0.05)
    assert m.tau == pytest.approx(tau, rel=0.05)
    assert abs(m.delay_steps - delay) <= 1
    assert m.friction == pytest.approx(fric, abs=0.01)


def test_fit_drive_with_noise():
    mp, pp, u, y = drive_case(5, noise=0.1)
    K, tau, _ = truth(mp, pp)
    m = sysid.fit("fopdt", u, y, TS)
    assert m.K == pytest.approx(K, rel=0.15)
    assert m.tau == pytest.approx(tau, rel=0.15)
    assert abs(m.delay_steps - 5) <= 1


@pytest.mark.parametrize("delay", [0, 5, 10])
def test_fit_steer_gain_and_delay(delay):
    mp, pp, u, y, r, _ = steer_case(delay)
    K, tau, _ = truth(mp, pp)
    m = sysid.fit("integrating", u, y, TS, rate=r)
    assert m.K == pytest.approx(K, rel=0.10)
    # tau (2.5 ms) is below the 10 ms sample time; only delay + lag is identifiable.
    assert abs(m.theta + m.tau - (delay * TS + tau)) <= 0.02


def test_hold_length_detects_sample_and_hold():
    x = np.repeat(np.arange(20.0), 5)
    assert sysid.hold_length(x) == 5
    assert sysid.hold_length(np.arange(100.0)) == 1


# -- tuning rules -----------------------------------------------------------------------
def test_simc_fopdt_textbook():
    # Skogestad 2003: K=1, tau=1, theta=0.1 (here theta includes the Ts/2 the rule adds)
    m = Model("fopdt", K=1.0, tau=1.0, theta=0.1 - 0.005, friction=0.0, Ts=0.01)
    g = simc(m, DRIVE, tc_ratio=1.0)
    tau_e = 1.0 + 0.1 / 3                                           # improved SIMC
    assert g.kp == pytest.approx(tau_e / (1.0 * 0.2), rel=1e-6)     # tau' / (K (tc + theta))
    assert g.ki == pytest.approx(g.kp / 0.8, rel=1e-6)              # Ti = min(tau', 4*0.2)
    assert g.kv == pytest.approx(1.0)


def test_simc_integrating_textbook():
    m = Model("integrating", K=2.0, tau=0.001, theta=0.05 - 0.005, friction=0.0, Ts=0.01)
    g = simc(m, STEER, tc_ratio=1.0, use_derivative=False)
    th = 0.05 + 0.001                                              # lag folded into delay
    assert g.kp == pytest.approx(1.0 / (2.0 * 2 * th), rel=1e-6)
    assert g.ki == pytest.approx(g.kp / (4 * 2 * th), rel=1e-6)
    assert g.kd == 0.0
    assert g.kr == pytest.approx(0.5)


def test_simc_keeps_limits_from_base():
    m = Model("fopdt", K=14.0, tau=0.06, theta=0.05, friction=0.02, Ts=TS)
    g = simc(m, DRIVE)
    assert (g.i_limit, g.hold_i_limit, g.out_limit) == (0.5, 0.3, 1.0)


# -- validation -------------------------------------------------------------------------
def test_proportional_integrator_matches_closed_form():
    # Discrete integrator y[k+1] = y[k] + Ts*K*u[k] with P control: pole 1 - kp*K*Ts.
    m = Model("integrating", K=10.0, tau=1e-9, theta=0.0, friction=0.0, Ts=TS)
    g = PIDGains(kp=50.0, d_filter_tau=0.0)
    # tau ~ 0 => a ~ 0, so the lag is just one extra sample: poles of z^2 - z + kp*K*Ts
    poles = validate.closed_loop_poles(m, g)
    expect = np.roots([1.0, -1.0, 50.0 * 10.0 * TS])
    assert sorted(np.abs(poles))[-2:] == pytest.approx(sorted(np.abs(expect)), rel=1e-6)


def test_peak_sensitivity_inf_when_unstable():
    m = Model("fopdt", K=14.0, tau=0.06, theta=0.1, friction=0.0, Ts=TS)
    ms, _ = validate.peak_sensitivity(m, DRIVE)               # sim gains, 100 ms delay
    assert ms == math.inf


def test_simulated_step_tracks_on_model():
    m = Model("fopdt", K=14.0, tau=0.06, theta=0.05, friction=0.02, Ts=TS)
    g = simc(m, DRIVE, tc_ratio=1.0, two_dof=True)
    v = validate.verify_on_model(m, g, 1.5, 2.0, rate=5.0)      # incl. residual integral
    assert v["settled"] and v["overshoot"] < 0.15


def test_bounds_reject_wild_gains():
    g = dataclasses.replace(DRIVE, kp=DRIVE.kp * 10)
    assert check_bounds(g, DRIVE, TuneConfig())


# -- the whole pipeline -----------------------------------------------------------------
def test_tune_drive_accepts_and_is_robust_on_true_plant():
    mp, pp, u, y = drive_case(8)
    cfg = TuneConfig(verify_amp=1.5, verify_rate=5.0, verify_band_abs=0.1)
    res = tune_loop("fl_drive", "fopdt", u, y, DRIVE, cfg)
    assert res.accepted, res.reasons
    K, tau, fric = truth(mp, pp)
    true_m = Model("fopdt", K, tau, 8 * TS, fric, TS)
    assert validate.peak_sensitivity(true_m, res.gains)[0] < 1.8
    # and the defaults were unstable there
    assert validate.peak_sensitivity(true_m, DRIVE)[0] == math.inf


def test_tune_steer_accepts():
    _, _, u, y, r, gains = steer_case(5)
    cfg = TuneConfig(verify_amp=0.3, verify_rate=1.0, verify_band_abs=0.05,
                     overshoot_abs_max=0.06)
    res = tune_loop("fl_steer", "integrating", u, y, gains, cfg, rate=r)
    assert res.accepted, res.reasons
    assert res.gains.kr == pytest.approx(1.0 / res.model.K)


@pytest.mark.parametrize("fault", ["stuck", "flip", "dead"])
def test_faults_rejected(fault):
    m, p = MotorParams(gear_ratio=50.0), PlantParams(0.3, 0.5, 2.0)
    if fault == "stuck":
        p = PlantParams(0.3, 0.5, 1e4)
    sp, rt = program(drive_legs([1.0, 2.0, 3.0], 1.2, 4.0), TS)
    plant = JointPlant(m, p)
    if fault == "flip":
        orig = plant.step
        plant.step = lambda u, dt, load_torque=0.0: orig(-u, dt, load_torque)
    u, y, _ = closed_loop_log("fopdt", plant, DRIVE, sp, rt)
    if fault == "dead":
        y = np.zeros_like(y)
    res = tune_loop("fl_drive", "fopdt", u, y, DRIVE, TuneConfig())
    assert not res.accepted


def test_consistency_flags_outlier_wheel():
    rs = []
    for j, K in (("fl", 14.0), ("fr", 14.3), ("bl", 13.8), ("br", 7.0)):
        r = TuneResult(joint=f"{j}_drive", kind="fopdt", accepted=True)
        r.model = Model("fopdt", K, 0.06, 0.05, 0.02, TS)
        rs.append(r)
    flags = consistency(rs)
    assert list(flags) == ["br_drive"]


# -- bumpless gain change -----------------------------------------------------------------
@pytest.mark.parametrize("changes", [dict(kp=0.9), dict(kv=0.08), dict(ks=0.06),
                                     dict(kp=0.05, kv=0.07, ks=0.0)])
def test_set_gains_exact_jump_absorbed(changes):
    g = PIDGains(kp=0.3, ki=0.0, kd=0.0, kv=0.05, ks=0.03, i_limit=1.0)
    pid = PID(g)
    u1 = pid.update(2.0, 1.0, TS)
    pid.set_gains(dataclasses.replace(g, **changes))
    u2 = pid.update(2.0, 1.0, TS)              # same inputs -> same output
    assert u2 == pytest.approx(u1, abs=1e-12)


def test_set_gains_ki_keeps_integral():
    g = PIDGains(kp=0.3, ki=1.0, i_limit=1.0)
    pid = PID(g)
    for _ in range(30):
        pid.update(1.0, 0.0, TS)
    before = pid.integral
    pid.set_gains(dataclasses.replace(g, ki=3.0))
    assert pid.integral == pytest.approx(before)      # I is stored already * ki


def test_set_gains_kd_moves_d_into_integral():
    g = PIDGains(kp=0.3, ki=1.0, kd=0.2, d_filter_tau=0.02, i_limit=1.0)
    pid = PID(g)
    for k in range(30):
        pid.update(1.0, 0.01 * k, TS)
    total = pid.integral + pid.d_state
    pid.set_gains(dataclasses.replace(g, kd=0.05))
    assert pid.integral + pid.d_state == pytest.approx(total)


def test_wheel_controller_set_gains_keeps_angular():
    from mobility_core import DEFAULT_GEOMETRY
    steer = dataclasses.replace(STEER)
    ctl = WheelController(DEFAULT_GEOMETRY.names, steer, dataclasses.replace(DRIVE))
    ctl.set_gains("fl_steer", dataclasses.replace(STEER, kp=1.0))
    assert ctl.gains("fl_steer").angular is True
    assert ctl.gains("fl_steer").kp == 1.0
    assert ctl.gains("fr_steer").kp == STEER.kp


# -- 2-DOF reference ------------------------------------------------------------------------
def _ramp_run(g, i0=0.0):
    m = Model("fopdt", K=14.2, tau=0.081, theta=0.07, friction=0.028, Ts=TS)
    sp, rt = program([(0.0, 0.5), (1.5, 2.0, 5.0), (0.0, 1.0, 5.0)], TS)
    y, u = validate.simulate_closed_loop(m, g, sp, rt, i0=i0)
    return m, sp, y


def test_two_dof_off_is_classic_pid():
    g = PIDGains(kp=0.4, ki=2.0, kd=0.05, kv=0.06, ks=0.02, i_limit=0.5)
    a, b = PID(g), PID(dataclasses.replace(g, ref_delay=0.0, ref_tau=0.0))
    rng = np.random.default_rng(3)
    for k in range(300):
        sp, y = math.sin(0.05 * k), rng.normal(0.0, 0.2)
        assert a.update(sp, y, TS) == b.update(sp, y, TS)


def test_two_dof_reference_is_delayed_lagged_setpoint():
    pid = PID(PIDGains(kp=1.0, ref_delay=0.05, ref_tau=0.0))
    for _ in range(3):
        pid.update(0.0, 0.0, TS)
    errs = [(pid.update(1.0, 0.0, TS), pid.error)[1] for _ in range(8)]
    assert errs[:5] == [0.0] * 5 and errs[5] == pytest.approx(1.0)   # 5 samples late


def test_two_dof_removes_ramp_windup_on_bench_model():
    m = Model("fopdt", K=14.2, tau=0.081, theta=0.07, friction=0.028, Ts=TS)
    classic = simc(m, DRIVE, tc_ratio=1.0)
    two = dataclasses.replace(classic, ref_delay=m.theta + TS, ref_tau=m.tau)
    for i0 in (0.0, 0.028, -0.028):
        _, _, y_c = _ramp_run(classic, i0)
        _, _, y_2 = _ramp_run(two, i0)
        assert np.max(y_c) > 1.5 * 1.25                 # classic: > 25 % overshoot
        assert np.max(y_2) < 1.5 * 1.05                 # 2-DOF: < 5 %


@pytest.mark.parametrize("change", [dict(ref_delay=0.05, ref_tau=0.04),
                                    dict(ref_delay=0.0, ref_tau=0.0),
                                    dict(ref_delay=0.08)])
def test_two_dof_set_gains_bumpless(change):
    g = PIDGains(kp=0.5, ki=0.0, kv=0.05, ref_delay=0.03, ref_tau=0.02, i_limit=1.0)
    pid = PID(g)
    for k in range(40):                                  # ramping setpoint: r lags sp
        pid.update(0.02 * k, 0.01 * k, TS)
    u1 = pid.update(0.8, 0.4, TS)
    pid.set_gains(dataclasses.replace(g, **change))
    u2 = pid.update(0.8, 0.4, TS)
    # Only the reference's own motion within one step remains.
    assert abs(u2 - u1) < 0.5 * 0.05


# -- relaxed bound for consistent wheels ------------------------------------------------
def test_only_upper_bound_failed():
    from mobility_core.tuning import pipeline
    up = TuneResult("j", "integrating", False,
                    reasons=["ki=2.032 outside [0.02, 4.0] x default 0.5"])
    assert pipeline.only_upper_bound_failed(up)
    up.reasons.append("Ms=1.62 > 1.5")
    assert not pipeline.only_upper_bound_failed(up)            # another check failed too
    low = TuneResult("j", "fopdt", False,
                     reasons=["kp=0.001 outside [0.02, 4.0] x default 0.3"])
    assert not pipeline.only_upper_bound_failed(low)           # below the bound: no


def test_relaxed_bound_only_raises_the_upper_limit():
    from mobility_core.tuning import pipeline
    cfg = TuneConfig()
    r = pipeline.relaxed(cfg)
    assert r.bounds["ki"] == (cfg.bounds["ki"][0], cfg.bound_hi_consistent)
    assert r.bounds["kv"] == cfg.bounds["kv"]                  # feedforward unchanged
    assert cfg.bounds["ki"][1] == 4.0                          # original untouched


# -- friction feedforward ---------------------------------------------------------------
def test_kf_off_is_classic_pid():
    g = PIDGains(kp=1.2, ki=0.5, kr=0.1, deadzone=0.002)
    a, b = PID(g), PID(dataclasses.replace(g, kf=0.0, kf_band=0.01))
    for k in range(200):
        sp, y = 0.3 * math.sin(0.03 * k), 0.29 * math.sin(0.03 * k - 0.1)
        assert a.update(sp, y, TS) == b.update(sp, y, TS)


def test_kf_pushes_outside_band_only():
    pid = PID(PIDGains(kp=0.0, kf=0.1, kf_band=0.01))
    assert pid.update(0.05, 0.0, TS) == pytest.approx(0.1)      # error +0.05 -> +kf
    assert pid.update(-0.05, 0.0, TS) == pytest.approx(-0.1)
    assert pid.update(0.005, 0.0, TS) == pytest.approx(0.0)     # inside the band


def test_kf_below_friction_cannot_move_a_parked_joint():
    # P = 0, I = 0: only the friction push acts, and it is smaller than the friction.
    m = Model("integrating", K=6.0, tau=0.01, theta=0.0, friction=0.15, Ts=TS)
    g = PIDGains(kp=0.0, kf=0.7 * 0.15, kf_band=0.005)
    sp = np.full(300, 0.2)
    y, u = validate.simulate_closed_loop(m, g, sp)
    assert np.max(np.abs(y)) == 0.0


def test_kf_reduces_stall_error_on_friction_plant():
    m = Model("integrating", K=6.0, tau=0.01, theta=0.0, friction=0.15, Ts=TS)
    soft = PIDGains(kp=1.5, kr=1 / 6.0, deadzone=0.002)
    sp, rt = program([(0.0, 0.2), (0.5, 2.0, 1.0)], TS)
    y0, _ = validate.simulate_closed_loop(m, soft, sp, rt)
    y1, _ = validate.simulate_closed_loop(m, dataclasses.replace(soft, kf=0.105, kf_band=0.005),
                                          sp, rt)
    assert abs(y1[-1] - 0.5) < 0.5 * abs(y0[-1] - 0.5)          # at least halves the stall


def test_tuner_sets_kf_for_frictional_steer_only():
    m = Model("integrating", K=6.0, tau=0.01, theta=0.0, friction=0.15, Ts=TS)
    g = simc(m, STEER, friction_ff=True)
    assert g.kf == pytest.approx(0.7 * 0.15)
    smooth = Model("integrating", K=6.0, tau=0.01, theta=0.0, friction=0.005, Ts=TS)
    assert simc(smooth, STEER, friction_ff=True).kf == 0.0


def test_set_gains_bumpless_with_kf():
    g = PIDGains(kp=0.5, ki=0.0, kv=0.0, i_limit=1.0, kf=0.0, kf_band=0.005)
    pid = PID(g)
    u1 = pid.update(0.2, 0.1, TS)
    pid.set_gains(dataclasses.replace(g, kf=0.08))
    assert pid.update(0.2, 0.1, TS) == pytest.approx(u1, abs=1e-12)


# -- jitter-aware gate ----------------------------------------------------------------------
def test_jitter_increases_perturbed_delay_and_can_refuse():
    from mobility_core.tuning.pipeline import evaluate
    m = Model("fopdt", K=13.0, tau=0.13, theta=0.05, friction=0.02, Ts=TS)
    g = simc(m, DRIVE, tc_ratio=1.0, two_dof=True)
    cfg = TuneConfig(verify_amp=1.5, verify_rate=5.0, verify_band_abs=0.1)
    r0, m0 = evaluate(m, g, cfg)
    r1, m1 = evaluate(m, g, dataclasses.replace(cfg, jitter=0.085))
    assert m1["perturbed_extra_delay_s"] == pytest.approx(m0["perturbed_extra_delay_s"] + 0.09)
    assert m1["ms_perturbed"] > m0["ms_perturbed"]
    assert any("perturbed" in x for x in r1)                   # 85 ms of jitter: refused


def test_zero_jitter_is_unchanged():
    from mobility_core.tuning.pipeline import evaluate
    m = Model("fopdt", K=13.0, tau=0.13, theta=0.05, friction=0.02, Ts=TS)
    g = simc(m, DRIVE, tc_ratio=2.0, two_dof=True)
    cfg = TuneConfig(verify_amp=1.5, verify_rate=5.0, verify_band_abs=0.1)
    assert evaluate(m, g, cfg)[1]["ms_perturbed"] == \
        evaluate(m, g, dataclasses.replace(cfg, jitter=0.0))[1]["ms_perturbed"]


# -- Smith predictor ------------------------------------------------------------------------
def _delayed_drive():
    return Model("fopdt", K=13.0, tau=0.12, theta=0.10, friction=0.02, Ts=TS)


def test_predictor_off_is_classic_pid():
    g = PIDGains(kp=0.3, ki=1.0, kv=0.0625, ks=0.03)
    a, b = PID(g), PID(dataclasses.replace(g, sp_K=0.0, sp_tau=0.1, sp_delay=0.1))
    for k in range(200):
        sp, y = 2.0 * math.sin(0.02 * k), 1.9 * math.sin(0.02 * k - 0.2)
        assert a.update(sp, y, TS) == b.update(sp, y, TS)


def test_predictor_stabilises_no_delay_gains_on_delayed_plant():
    plant = _delayed_drive()
    # tc_min 0.03 as the tuner uses: without a floor, gains for "no delay" are so aggressive
    # that a mismatched predictor delay destabilises them (the gate's job to refuse).
    g = simc(dataclasses.replace(plant, theta=0.0), DRIVE, tc_ratio=1.0, two_dof=True,
             tc_min=0.03)
    sp, rt = program([(0.0, 0.5), (1.5, 2.0, 5.0)], TS)
    y0, _ = validate.simulate_closed_loop(plant, g, sp, rt)
    assert np.max(np.abs(y0)) > 3.0                            # unstable without it
    gp = dataclasses.replace(g, sp_K=13.0, sp_tau=0.12, sp_delay=0.10)
    for gg in (gp, dataclasses.replace(gp, sp_delay=0.07), dataclasses.replace(gp, sp_delay=0.13)):
        y, _ = validate.simulate_closed_loop(plant, gg, sp, rt)
        assert np.max(y) < 1.5 * 1.1 and abs(y[-1] - 1.5) < 0.05


def test_predictor_starts_without_a_jump():
    g = PIDGains(kp=0.5, ki=0.0, kv=0.0, sp_K=10.0, sp_tau=0.1, sp_delay=0.05)
    pid = PID(g)
    u = pid.update(1.0, 0.4, TS)
    assert u == pytest.approx(0.5 * (1.0 - 0.4))                # first step: y_fb = measurement


def test_predictor_set_gains_bumpless():
    g = PIDGains(kp=0.5, ki=0.0, i_limit=2.0, sp_K=10.0, sp_tau=0.1, sp_delay=0.05)
    pid = PID(g)
    for k in range(30):
        pid.update(1.0, 0.01 * k, TS)
    u1 = pid.update(1.0, 0.3, TS)
    pid.set_gains(dataclasses.replace(g, sp_K=0.0))            # predictor off
    u2 = pid.update(1.0, 0.3, TS)
    # the model's own one-step motion is the only difference left
    assert abs(u2 - u1) < 0.5 * abs(pid.g.kp) * 0.2 + 1e-9


def test_tuner_with_predictor_on_delayed_drive():
    mp, pp, u, y = drive_case(10)                              # 100 ms delay
    cfg = TuneConfig(verify_amp=1.5, verify_rate=5.0, verify_band_abs=0.1, predictor=True)
    res = tune_loop("fl_drive", "fopdt", u, y, DRIVE, cfg)
    assert res.accepted, res.reasons
    g = res.gains
    assert g.sp_K == pytest.approx(res.model.K) and g.sp_delay == pytest.approx(res.model.theta)
    K, tau, fric = truth(mp, pp)
    true_m = Model("fopdt", K, tau, 10 * TS, fric, TS)
    assert validate.peak_sensitivity(true_m, g)[0] < 2.0        # robust on the true plant
    plain = tune_loop("fl_drive", "fopdt", u, y, DRIVE,
                      dataclasses.replace(cfg, predictor=False)).gains
    assert g.kp > plain.kp                                     # stiffer feedback is allowed
