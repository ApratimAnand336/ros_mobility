"""fit -> SIMC -> gate, for one joint. Shared by autotune_node (ROS) and the offline
harness (tools/autotune_batch.py), so both run exactly the same decisions.

tune_loop() tries tc_ratio = 1 .. 12 (gentler each time), first with the SIMC integral
and then with a slower one, and returns the first candidate that passes every check,
or why the closest one failed.
"""
import dataclasses
import math
from dataclasses import dataclass, field

import numpy as np

from ..pid import PIDGains
from . import rules, sysid, validate

# Gains a candidate may change, and its allowed range as a multiple of the default.
# The lower bound is loose on purpose: a lower gain is the safe direction, and a long
# loop delay (Unity at 10 fps) legitimately needs gains far below the defaults.
DEFAULT_BOUNDS = {"kp": (0.02, 4.0), "ki": (0.02, 4.0), "kd": (0.0, 4.0),
                  "kv": (0.25, 4.0), "kr": (0.25, 4.0), "ks": (0.0, 4.0)}
# ref_delay / ref_tau are not bounded against the defaults (those are normally 0); they
# come straight from the identified delay and lag, which the model checks already vet.


@dataclass
class TuneConfig:
    Ts: float = 0.01
    max_delay: float = 0.25          # s, delay grid upper bound
    tc_ratios: tuple = (1.0, 1.25, 1.5, 1.75, 2.0, 2.25, 2.5, 3.0, 3.5, 4.0, 5.0, 6.0, 8.0, 12.0)
    ti_rules: tuple = ("simc", "slow", "slower")   # integral strength, strongest first
    # Order of the candidate search. "ti_first": every tc ratio with the strongest integral,
    # then the next integral (best disturbance rejection; drive). "tc_first": at each
    # stiffness try every integral before softening (stiff P + weak I; friction-dominated
    # steer, as Unity's hand gains kp 5.5 / ki 1.0).
    ladder: str = "ti_first"
    tc_min: float = 0.03             # s, floor on the closed-loop time constant
    r2_min: float = 0.8              # held-out fit quality
    # Second chance for a joint refused ONLY by the upper gain bound (relative to the
    # current gains, which may themselves be poor): if its model agrees with the other
    # wheels' (consistency check) and fits very well, allow up to bound_hi_consistent x.
    bound_hi_consistent: float = 10.0
    r2_consistent: float = 0.95
    cond_max: float = 1e3
    # std(y) of the record / noise sigma at rest (the fit averages thousands of samples)
    snr_min: float = 4.0
    ms_max: float = 1.5              # nominal model
    ms_max_perturbed: float = 2.0    # K * k_perturb and delay * theta_perturb
    k_perturb: float = 1.3
    # Measured feedback jitter (s): how much later than the fastest sample a sample can
    # arrive (p95). Added to the perturbed model's delay, on top of the model-uncertainty
    # margin. 0 = not measured (no stamped feedback): unchanged behaviour.
    jitter: float = 0.0
    # Experimental, off (0): simulate the move with the gains x this on the model and reject
    # a sustained oscillation. It did not catch the EKF-path limit cycle (the model hides the
    # EKF lag) and cost drive coverage, so it is not used by default.
    nonlinear_gain_margin: float = 0.0
    theta_perturb: float = 1.5
    overshoot_max: float = 0.10       # fraction of the move
    overshoot_abs_max: float = 0.0    # if > 0: judge overshoot in units instead (steer, rad)
    bounds: dict = field(default_factory=lambda: dict(DEFAULT_BOUNDS))
    ks_abs_max: float = 0.3          # duty
    friction_eps: float = 0.05       # rad/s
    verify_amp: float = 1.0          # rad/s (drive) / rad (steer) for the model check
    verify_hold: float = 2.0
    # setpoint ramp rate (rad/s^2 drive, rad/s steer), as swerve_kinematics slews it
    verify_rate: float = math.inf
    verify_band_abs: float = 0.0
    hold_jitter_max: float = 0.0     # > 0: parked back-and-forth limit (steer, rad)
    hold_check_time: float = 5.0     # s parked in that check
    use_derivative: bool = True
    two_dof: bool = True             # set the PID's 2-DOF reference (pid.py ref_delay/ref_tau)
    # steer: kf = kf_frac x identified friction (pid.py). Off by default: on the rover's
    # 20 Hz / EKF path a high-friction steer joint with kf showed a relay + delay limit cycle
    # at 2x gain that the identified model cannot reproduce (harness, 3 of 200 plants).
    # Enabled per domain where the loop delay is ~0 (unity.yaml: setpoint mode).
    friction_ff: bool = False
    # drive: Smith predictor on the identified delay (pid.py sp_*). Off by default; for
    # loops behind a slow, measured link (Unity effort mode; the rover's 20 Hz relay).
    predictor: bool = False
    kf_frac: float = 0.7
    kf_band: float = 0.005           # rad, no friction push inside this error

    @classmethod
    def from_dict(cls, d):
        names = {f.name for f in dataclasses.fields(cls)}
        kw = {k: v for k, v in d.items() if k in names}
        if "tc_ratios" in kw:
            kw["tc_ratios"] = tuple(kw["tc_ratios"])
        if "bounds" in kw:
            b = dict(DEFAULT_BOUNDS)
            b.update({k: tuple(v) for k, v in kw["bounds"].items()})
            kw["bounds"] = b
        return cls(**kw)


@dataclass
class TuneResult:
    joint: str
    kind: str
    accepted: bool
    model: sysid.Model = None
    gains: PIDGains = None
    tc_ratio: float = float("nan")
    reasons: list = field(default_factory=list)
    metrics: dict = field(default_factory=dict)

    def to_dict(self):
        g = None if self.gains is None else {k: float(v) for k, v in vars(self.gains).items()
                                             if k != "angular" and v is not None}
        return dict(joint=self.joint, kind=self.kind, accepted=self.accepted,
                    tc_ratio=self.tc_ratio, reasons=list(self.reasons),
                    model=None if self.model is None else self.model.to_dict(),
                    gains=g, metrics={k: v for k, v in self.metrics.items()
                                      if isinstance(v, (int, float, bool, str))})


def check_model(model: sysid.Model, y, noise_sigma, cfg: TuneConfig):
    reasons = []
    if not math.isfinite(model.K) or model.K <= 0.0:
        reasons.append(f"plant gain K={model.K:.3g} is not positive (sign flip or no response)")
    if not (model.r2 >= cfg.r2_min):
        reasons.append(f"held-out fit R2={model.r2:.3f} < {cfg.r2_min}")
    if not (model.cond <= cfg.cond_max):
        reasons.append(f"regressors ill-conditioned (cond={model.cond:.3g})")
    spread = float(np.std(y if model.kind == "fopdt" else np.unwrap(y)))
    # (spread is of the logged signal, noise_sigma of the same signal at rest)
    if noise_sigma > 0.0 and spread < cfg.snr_min * noise_sigma:
        reasons.append(f"excitation too small: std(y)={spread:.3g} < {cfg.snr_min} x "
                       f"noise {noise_sigma:.3g}")
    if spread < 1e-6:
        reasons.append("the joint did not move")
    if model.theta >= cfg.max_delay - 0.5 * cfg.Ts:
        reasons.append(f"delay at the search limit ({model.theta:.3f} s): unreliable")
    return reasons


def only_upper_bound_failed(res: "TuneResult"):
    """True if the closest candidate failed only because a gain exceeded the upper bound."""
    return bool(res.reasons) and all("outside [" in r and "x default" in r and
                                     _above_bound(r) for r in res.reasons)


def _above_bound(reason):
    # "ki=2.032 outside [0.02, 4.0] x default 0.5" -> value above lo
    try:
        val = float(reason.split("=")[1].split()[0])
        lo, hi = (float(x) for x in reason.split("[")[1].split("]")[0].split(","))
        ref = float(reason.rsplit(" ", 1)[1])
        return val > hi * ref
    except (IndexError, ValueError):
        return False


def relaxed(cfg: TuneConfig):
    """Copy of cfg with the kp/ki/kd upper bound raised to bound_hi_consistent."""
    b = dict(cfg.bounds)
    for k in ("kp", "ki", "kd"):
        b[k] = (b[k][0], max(b[k][1], cfg.bound_hi_consistent))
    return dataclasses.replace(cfg, bounds=b)


def check_bounds(g: PIDGains, base: PIDGains, cfg: TuneConfig):
    reasons = []
    for k, (lo, hi) in cfg.bounds.items():
        v, ref = getattr(g, k), getattr(base, k)
        if not math.isfinite(v) or v < 0.0:
            reasons.append(f"{k}={v:.3g} not finite/positive")
        elif ref > 0.0 and not (lo * ref <= v <= hi * ref):
            reasons.append(f"{k}={v:.4g} outside [{lo}, {hi}] x default {ref:.4g}")
        elif ref == 0.0 and k == "ks" and v > cfg.ks_abs_max:
            reasons.append(f"ks={v:.3g} > {cfg.ks_abs_max}")
    if g.ks > cfg.ks_abs_max:
        reasons.append(f"ks={g.ks:.3g} > {cfg.ks_abs_max}")
    if g.kf > cfg.ks_abs_max:
        reasons.append(f"kf={g.kf:.3g} > {cfg.ks_abs_max}")
    return reasons


def evaluate(model: sysid.Model, g: PIDGains, cfg: TuneConfig):
    """Robustness and response checks of gains g on model. -> (reasons, metrics)."""
    reasons, m = [], {}
    ms, w_pk = validate.peak_sensitivity(model, g)
    # Perturbed model: more gain and more delay. With sample-and-hold feedback (20 Hz
    # encoder data, Unity frames) a pure delay underestimates the phase lag near the hold
    # rate, so the extra delay is at least one hold period.
    extra = max(1, math.ceil((cfg.theta_perturb - 1.0) * model.delay_steps),
                model.hold if model.hold > 1 else 0)
    if cfg.jitter > 0.0:
        # Variable link delay (Unity frames, rover CAN relay): the loop can see a delay up to
        # nominal + jitter. A fixed-delay model passed gains that then oscillated (§10.9).
        extra += math.ceil(cfg.jitter / cfg.Ts - 1e-9)
    m["perturbed_extra_delay_s"] = extra * cfg.Ts
    pert = model.scaled(K_scale=cfg.k_perturb, extra_delay_steps=extra)
    ms_p, _ = validate.peak_sensitivity(pert, g)
    m.update(ms=ms, ms_w=w_pk, ms_perturbed=ms_p)
    if not ms <= cfg.ms_max:
        reasons.append(f"Ms={ms:.2f} > {cfg.ms_max}")
    if not ms_p <= cfg.ms_max_perturbed:
        reasons.append(f"Ms(perturbed)={ms_p:.2f} > {cfg.ms_max_perturbed}")
    v = validate.verify_on_model(model, g, cfg.verify_amp, cfg.verify_hold, cfg.verify_rate,
                                 band_abs=cfg.verify_band_abs)
    m.update({f"pred_{k}": v[k] for k in ("overshoot", "settle", "ss_err", "iae", "flips",
                                          "sat_frac", "settled")})
    m["pred_overshoot_abs"] = v["overshoot"] * abs(cfg.verify_amp)
    if cfg.overshoot_abs_max > 0.0:
        if m["pred_overshoot_abs"] > cfg.overshoot_abs_max:
            reasons.append(f"predicted overshoot {m['pred_overshoot_abs']:.3f} > "
                           f"{cfg.overshoot_abs_max}")
    elif v["overshoot"] > cfg.overshoot_max:
        reasons.append(f"predicted overshoot {100 * v['overshoot']:.1f} % > "
                       f"{100 * cfg.overshoot_max:.0f} %")
    if not v["settled"]:
        reasons.append("predicted response does not settle")
    # Nonlinear margin: the linear Ms checks cannot see a relay-plus-delay limit cycle (the
    # friction push flips with the error sign, late by the delay). Simulate the move on the
    # model (stiction, delay and kf included) with the feedback gains scaled up, and on the
    # perturbed model, and reject a sustained oscillation.
    if cfg.nonlinear_gain_margin > 1.0:
        band = max(cfg.verify_band_abs, 0.05 * abs(cfg.verify_amp))
        s = cfg.nonlinear_gain_margin
        hot = dataclasses.replace(g, kp=g.kp * s, ki=g.ki * s, kd=g.kd * s)
        for mdl, name in ((model, "nominal"), (pert, "perturbed")):
            vh = validate.verify_on_model(mdl, hot, cfg.verify_amp, cfg.verify_hold,
                                          cfg.verify_rate, band_abs=cfg.verify_band_abs)
            if (vh["flips"] > 4 and vh["ss_err"] >= band) or vh["sat_frac"] >= 0.2:
                reasons.append(f"oscillates on the {name} model with the gains x{s:g} "
                               f"({vh['flips']} sign changes)")
                break
    if cfg.hold_jitter_max > 0.0:
        jit = validate.hold_on_model(model, g, cfg.verify_amp, cfg.verify_rate,
                                     cfg.hold_check_time)
        m["pred_hold_jitter"] = jit
        if jit > cfg.hold_jitter_max:
            reasons.append(f"predicted hunting when parked: back-and-forth {jit:.4f} > "
                           f"{cfg.hold_jitter_max}")
    return reasons, m


def tune_loop(joint, kind, u, y, base: PIDGains, cfg: TuneConfig, noise_sigma=0.0,
              rate=None) -> TuneResult:
    """u, y: equally sampled at cfg.Ts. kind: 'fopdt' (drive) | 'integrating' (steer)."""
    res = TuneResult(joint=joint, kind=kind, accepted=False)
    try:
        model = sysid.fit(kind, u, y, cfg.Ts, cfg.max_delay, friction_eps=cfg.friction_eps,
                          rate=rate)
    except (ValueError, np.linalg.LinAlgError) as e:
        res.reasons = [f"fit failed: {e}"]
        return res
    res.model = model
    res.reasons = check_model(model, y, noise_sigma, cfg)
    if res.reasons:
        return res
    closest = None
    if cfg.ladder == "tc_first":
        order = [(t, r) for r in cfg.tc_ratios for t in cfg.ti_rules]
    else:
        order = [(t, r) for t in cfg.ti_rules for r in cfg.tc_ratios]
    for ti_rule, ratio in order:
        g = rules.simc(model, base, ratio, cfg.use_derivative, cfg.tc_min, ti_rule,
                       cfg.two_dof, cfg.friction_ff, cfg.kf_frac, cfg.kf_band,
                       predictor=cfg.predictor)
        reasons = check_bounds(g, base, cfg)
        more, metrics = evaluate(model, g, cfg)
        reasons += more
        metrics["ti_rule"] = ti_rule
        if closest is None or len(reasons) <= len(closest[2]):
            closest = (g, ratio, reasons, metrics)
        if not reasons:
            res.gains, res.tc_ratio, res.reasons, res.metrics = g, ratio, [], metrics
            res.accepted = True
            return res
    # Report the candidate that came closest (fewest failed checks, gentlest on a tie).
    res.gains, res.tc_ratio, res.reasons, res.metrics = closest
    return res


def consistency(results, tol=0.3):
    """Flag wheels whose identified K or tau or delay differs from the median of their
    kind by more than tol. -> {joint: reason}. Usually a hardware problem."""
    flags = {}
    for kind in ("fopdt", "integrating"):
        rs = [r for r in results if r.kind == kind and r.model is not None
              and r.model.K > 0.0]
        if len(rs) < 3:
            continue
        for attr in ("K", "tau"):
            vals = np.array([getattr(r.model, attr) for r in rs])
            med = float(np.median(vals))
            for r, v in zip(rs, vals):
                if med > 0 and abs(v / med - 1.0) > tol:
                    flags.setdefault(r.joint, []).append(
                        f"{attr}={v:.3g} vs median {med:.3g} of the other wheels")
        th = np.array([r.model.theta for r in rs])
        med = float(np.median(th))
        for r, v in zip(rs, th):
            if abs(v - med) > max(tol * med, 2 * r.model.Ts + 1e-9):
                flags.setdefault(r.joint, []).append(
                    f"delay={v:.3f} s vs median {med:.3f} s")
    return {j: "; ".join(v) for j, v in flags.items()}


# -- settings shared by autotune_node and tools/autotune_batch.py ---------------------
KINDS = {"drive": "fopdt", "steer": "integrating"}

EXCITATION_DEFAULTS = {
    "drive": dict(amps=[1.0, 2.0, 3.0], hold=1.2, max_amp=4.0, rate=0.0,
                  max_track_error=3.0),
    "steer": dict(amps=[0.3, 0.5], rates=[0.5, 1.5], hold=1.5, max_amp=0.6,
                  max_track_error=0.4),
}
VERIFY_DEFAULTS = {
    "drive": dict(verify_amp=1.5, verify_hold=2.0, verify_rate=5.0, verify_band_abs=0.1,
                  overshoot_max=0.10, overshoot_abs_max=0.0),
    "steer": dict(verify_amp=0.3, verify_hold=3.0, verify_rate=1.0, verify_band_abs=0.05,
                  overshoot_max=0.15, overshoot_abs_max=0.06, hold_jitter_max=0.0087,
                  ladder="tc_first"),
}


def loop_settings(params, loop):
    """params: nested dict as in config/autotune.yaml (keys gate, drive, steer).
    loop: 'drive' | 'steer'. -> (TuneConfig, excitation dict)."""
    if loop not in KINDS:
        raise ValueError(loop)
    gate = dict(params.get("gate", {}))
    own = dict(params.get(loop, {}))
    cfg = dict(VERIFY_DEFAULTS[loop])
    cfg.update({k: v for k, v in gate.items() if k not in ("bound_lo", "bound_hi")})
    if "bound_lo" in gate or "bound_hi" in gate:
        lo, hi = float(gate.get("bound_lo", 0.02)), float(gate.get("bound_hi", 4.0))
        cfg["bounds"] = {"kp": (lo, hi), "ki": (lo, hi), "kd": (0.0, hi),
                         "kv": (0.25, hi), "kr": (0.25, hi), "ks": (0.0, hi)}
    exc = dict(EXCITATION_DEFAULTS[loop])
    for k, v in own.items():
        if k in exc:
            exc[k] = v
        else:
            cfg[k] = v
    if "band" in cfg:
        cfg["verify_band_abs"] = cfg.pop("band")
    for k in ("verify_rate",):
        if k in cfg and (cfg[k] is None or float(cfg[k]) <= 0.0):
            cfg[k] = math.inf
    return TuneConfig.from_dict(cfg), exc


def excitation_program(loop, exc, Ts):
    """-> (sp, sp_rate) arrays for the identification run of one loop kind."""
    from .excitation import drive_legs, program, steer_legs
    if loop == "drive":
        rate = float(exc.get("rate", 0.0)) or math.inf
        return program(drive_legs(exc["amps"], exc["hold"], exc["max_amp"]), Ts, rate)
    return program(steer_legs(exc["amps"], exc["hold"], exc["max_amp"], exc["rates"]), Ts)


def verify_program(cfg: TuneConfig, Ts):
    from .excitation import program, verify_legs
    return program(verify_legs(cfg.verify_amp, cfg.verify_hold), Ts, cfg.verify_rate)


# -- ESO add-on gate (steer; docs/DYNAMIC_PID.md section 7d) --------------------------
@dataclass
class ESOGateConfig:
    """Settings for checking the ESO add-on on the identified model before it is offered.
    Opt-in: nothing here changes the PID gate or the gains it accepts."""
    wo_ladder: tuple = (20.0, 15.0, 10.0)   # rad/s, fastest observer first
    ki_scale: float = 0.25                   # PID ki x this while the ESO runs
    out_limit: float = 0.5                   # duty
    rate_limit: float = 2.0                  # duty/s
    b0_errs: tuple = (0.5, 2.0)              # observer b0 wrong by these factors (robustness)
    tau_min: float = 1e-3                    # s, floor on the model lag used for b0 = K/tau
    iae_slack: float = 1.3                   # move IAE with the ESO <= PID's x this
    load: float = 0.15                       # duty, load step while parked (scrub, slope)
    load_gain: float = 0.8                   # ESO's predicted load IAE <= PID's x this
    hold_band_x: float = 1.0                 # observer hold band = PID deadzone x this
    hold_cap_frac: float = 0.5               # held push <= this x identified friction
                                             # (0.7 left 2/100 bench plants hunting)


def eso_from_model(model: sysid.Model, wo, gcfg: ESOGateConfig, b0_scale=1.0,
                   hold_band=0.0):
    """-> ESOAddConfig from the autotuner's fit: b0 = K / tau, tau = the fitted lag.
    hold_band: normally the PID's deadzone; hold_cap then = hold_cap_frac x the identified
    friction (see ESOAddConfig)."""
    hold_cap = gcfg.hold_cap_frac * max(model.friction, 0.0) if hold_band > 0.0 \
        else math.inf
    from ..dynamic.eso import ESOAddConfig
    tau = max(model.tau, gcfg.tau_min)
    return ESOAddConfig(order=2 if model.kind == "integrating" else 1,
                        b0=b0_scale * model.K / tau, tau=tau, wo=float(wo),
                        out_limit=gcfg.out_limit, rate_limit=gcfg.rate_limit,
                        angular=model.kind == "integrating", hold_band=hold_band,
                        hold_cap=hold_cap)


def _eso_checks(model, g, obs, cfg: TuneConfig, label):
    """Same limits the PID gate uses, with the ESO running. -> (reasons, verify metrics)."""
    reasons = []
    v = validate.verify_on_model(model, g, cfg.verify_amp, cfg.verify_hold, cfg.verify_rate,
                                 band_abs=cfg.verify_band_abs, observer=obs)
    band = max(cfg.verify_band_abs, 0.05 * abs(cfg.verify_amp))
    over = v["overshoot"] * abs(cfg.verify_amp) if cfg.overshoot_abs_max > 0.0 \
        else v["overshoot"]
    lim = cfg.overshoot_abs_max if cfg.overshoot_abs_max > 0.0 else cfg.overshoot_max
    if over > lim:
        reasons.append(f"{label}: overshoot {over:.3f} > {lim}")
    if not v["settled"]:
        reasons.append(f"{label}: does not settle")
    if v["flips"] > 4 and v["ss_err"] >= band:
        reasons.append(f"{label}: oscillates ({v['flips']} sign changes)")
    if v["sat_frac"] >= 0.2:
        reasons.append(f"{label}: saturated {100 * v['sat_frac']:.0f} %")
    return reasons, v


def eso_gate(model: sysid.Model, g: PIDGains, cfg: TuneConfig,
             gcfg: ESOGateConfig = None):
    """Offer the ESO add-on for one loop only if, on the identified model, PID (ki scaled)
    + ESO passes the PID gate's own response limits on: the nominal model, the perturbed
    model (K x k_perturb, extra delay as in evaluate()), and the nominal model with the
    observer's b0 wrong by each factor in b0_errs; it must not hunt more when parked than
    the limit, its move IAE must not exceed the PID-alone IAE x iae_slack, and it must
    actually help: the IAE after a load step while parked (what the ESO is for: scrub,
    side slope, terrain) must be at most load_gain x the PID's.
    Fastest observer first. -> dict(accepted, wo, b0, tau, ki_scale, reasons, metrics).

    Caveat (docs/DYNAMIC_PID.md section 7d): the model hides some of the real chain (EKF
    lag, encoder quantisation), so a pass here is necessary, not sufficient; the bench and
    true-plant harness (tools/autotune_batch.py --eso) are the next checks."""
    gcfg = gcfg or ESOGateConfig()
    out = dict(accepted=False, wo=None, b0=None, tau=None, ki_scale=gcfg.ki_scale,
               reasons=[], metrics={})
    if model is None or not (model.K > 0.0) or not math.isfinite(model.tau):
        out["reasons"] = ["no usable model"]
        return out
    ge = dataclasses.replace(g, ki=g.ki * gcfg.ki_scale)
    hb = g.deadzone * gcfg.hold_band_x
    base = validate.verify_on_model(model, g, cfg.verify_amp, cfg.verify_hold,
                                    cfg.verify_rate, band_abs=cfg.verify_band_abs)
    extra = max(1, math.ceil((cfg.theta_perturb - 1.0) * model.delay_steps),
                model.hold if model.hold > 1 else 0)
    if cfg.jitter > 0.0:
        extra += math.ceil(cfg.jitter / cfg.Ts - 1e-9)
    pert = model.scaled(K_scale=cfg.k_perturb, extra_delay_steps=extra)
    base_jit = validate.hold_on_model(model, g, cfg.verify_amp, cfg.verify_rate,
                                      cfg.hold_check_time) if cfg.hold_jitter_max > 0 else 0.0
    base_load = validate.load_on_model(model, g, cfg.verify_amp, cfg.verify_rate, gcfg.load)
    last = None
    for wo in gcfg.wo_ladder:
        obs = eso_from_model(model, wo, gcfg, hold_band=hb)
        reasons, v = _eso_checks(model, ge, obs, cfg, "nominal")
        r2, _ = _eso_checks(pert, ge, obs, cfg, "perturbed model")
        reasons += r2
        for e in gcfg.b0_errs:
            r3, _ = _eso_checks(model, ge, eso_from_model(model, wo, gcfg, e, hb), cfg,
                                f"b0 x{e:g}")
            reasons += r3
        jit = 0.0
        if cfg.hold_jitter_max > 0.0:
            jit = validate.hold_on_model(model, ge, cfg.verify_amp, cfg.verify_rate,
                                         cfg.hold_check_time, observer=obs)
            if jit > max(cfg.hold_jitter_max, base_jit):
                reasons.append(f"hunts when parked: {jit:.4f} > {cfg.hold_jitter_max}")
        if v["iae"] > gcfg.iae_slack * base["iae"]:
            reasons.append(f"slower moves than the PID: IAE {v['iae']:.4f} vs "
                           f"{base['iae']:.4f}")
        ld = validate.load_on_model(model, ge, cfg.verify_amp, cfg.verify_rate, gcfg.load,
                                    observer=obs)
        if ld[1] > gcfg.load_gain * base_load[1]:
            reasons.append(f"no help against a load: IAE {ld[1]:.4f} vs {base_load[1]:.4f}")
        m = dict(pred_iae=v["iae"], pid_iae=base["iae"], pred_overshoot=v["overshoot"],
                 pred_hold_jitter=jit, pid_hold_jitter=base_jit, pred_load_peak=ld[0],
                 pid_load_peak=base_load[0], pred_load_iae=ld[1], pid_load_iae=base_load[1])
        last = (wo, obs, reasons, m)
        if not reasons:
            break
    wo, obs, reasons, m = last
    out.update(accepted=not reasons, wo=wo, b0=obs.b0, tau=obs.tau, reasons=reasons,
               metrics=m, hold_band=obs.hold_band, hold_cap=obs.hold_cap)
    return out
