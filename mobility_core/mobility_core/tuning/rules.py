"""Model -> PIDGains with SIMC (Skogestad 2003), plus the feedforward the model implies.

One knob: tc, the desired closed-loop time constant, given as tc_ratio * effective delay
(with a floor tc_min).
tc_ratio = 1 is SIMC's "tight but robust" choice; larger is gentler.

The effective delay adds Ts/2 for the controller's own sample-and-hold.

  fopdt (drive):       kp = tau' / (K (tc + th))    Ti = min(tau', 4 (tc + th)),
                       tau' = tau + th/3 (improved SIMC, Grimholt & Skogestad 2012)
  integrating (steer): kp = 1 / (K (tc + th))       Ti = 4 (tc + th)
     with lag tau2 > th: series PID with Td = tau2, converted to our parallel form
     otherwise the lag is folded into the delay (th += tau2) and it stays PI.

Feedforward (this is most of the control effort on this rover):
  drive kv = 1/K (duty per rad/s), ks = identified friction (duty)
  steer kr = 1/K (duty per rad/s of setpoint rate)

Every field not listed (limits, filters, deadzone, slew) is copied from `base`.
"""
import dataclasses

from ..pid import PIDGains
from .sysid import Model


def effective_delay(model: Model):
    return model.theta + 0.5 * model.Ts


def simc(model: Model, base: PIDGains, tc_ratio=1.0, use_derivative=True,
         tc_min=0.0, ti_rule="simc", two_dof=False, friction_ff=False, kf_frac=0.7,
         kf_band=0.005, kf_min_friction=0.01, predictor=False) -> PIDGains:
    """tc = max(tc_ratio * effective delay, tc_min). tc_min stops a loop with almost no
    measured delay from getting gains that only work at exactly that delay.

    ti_rule: "simc" = the rules above (best load-disturbance rejection);
             "slow" = Ti = 4 (tc + th) for fopdt, 8 (tc + th) for integrating.
    With exact feedforward the SIMC integral winds up on the tracking lag during setpoint
    ramps and overshoots; "slow" trades some disturbance rejection for less overshoot.

    two_dof: set the PID's 2-DOF reference to what the feedforward is expected to achieve
    (pid.py): ref_delay = identified delay + one sample (u computed at k first shows in
    y at k + d + 1), ref_tau = identified lag. Then the SIMC integral no longer winds up on
    ramps. False = the reference is left as in `base` (normally off).

    ti_rule "slower": 2x "slow" (fopdt 8 (tc + th), integrating 16 (tc + th)). A stiff P with
    a weak I suits friction-dominated steer joints (Unity's hand gains: kp 5.5, ki 1.0).

    friction_ff (steer only): kf = kf_frac x identified friction (kept below the friction,
    see pid.py), when the friction is above kf_min_friction. kf_band = max(kf_band, deadzone).

    predictor (drive / fopdt only, delay >= 1 sample): a Smith predictor with the identified
    K, tau and delay compensates the loop delay, so the PI is designed for the delay-free
    plant (only the controller's own half sample remains) and the 2-DOF reference loses its
    delay too (the PID sees the predicted, undelayed output). The gate then checks that
    design against the plant WITH its delay, plus perturbation and jitter.
    """
    if ti_rule not in ("simc", "slow", "slower"):
        raise ValueError(ti_rule)
    if model.K <= 0.0:
        raise ValueError("SIMC needs a positive plant gain")
    use_sp = predictor and model.kind == "fopdt" and model.delay_steps >= 1
    full = model
    if use_sp:
        model = dataclasses.replace(model, theta=0.0)        # design for the delay-free plant
    th = effective_delay(model)
    g = dataclasses.replace(base)
    if use_sp:
        g.sp_K, g.sp_tau, g.sp_delay = full.K, full.tau, full.theta
    else:
        g.sp_K = g.sp_tau = g.sp_delay = 0.0
    if two_dof:
        g.ref_delay = model.theta + model.Ts
        g.ref_tau = model.tau
    if model.kind == "fopdt":
        tc = max(tc_ratio * th, tc_min)
        # Improved SIMC (Grimholt & Skogestad 2012): tau + theta/3 instead of tau. Same
        # as SIMC for lag-dominant loops; for delay-dominant ones (our 20 Hz paths) the
        # plain Ti = tau is too aggressive and fails the robustness check first.
        tau_e = model.tau + th / 3.0
        kp = tau_e / (model.K * (tc + th))
        ti = {"simc": min(tau_e, 4.0 * (tc + th)), "slow": 4.0 * (tc + th),
              "slower": 8.0 * (tc + th)}[ti_rule]
        g.kp, g.ki, g.kd = kp, kp / ti, 0.0
        g.kv = 1.0 / model.K
        g.ks = max(0.0, model.friction)
        return g
    # integrating (+ lag)
    tau2 = model.tau
    slow = {"simc": 1.0, "slow": 2.0, "slower": 4.0}[ti_rule]
    # D only pays off when the lag is clearly longer than the delay and the sample time.
    if use_derivative and tau2 > max(th, 3.0 * model.Ts):
        tc = max(tc_ratio * th, tc_min)
        kc = 1.0 / (model.K * (tc + th))
        ti, td = slow * 4.0 * (tc + th), tau2
        kp = kc * (1.0 + td / ti)                    # series -> parallel
        ti_p, td_p = ti + td, ti * td / (ti + td)
        g.kp, g.ki, g.kd = kp, kp / ti_p, kp * td_p
    else:
        th_e = th + tau2
        tc = max(tc_ratio * th_e, tc_min)
        kc = 1.0 / (model.K * (tc + th_e))
        ti = slow * 4.0 * (tc + th_e)
        g.kp, g.ki, g.kd = kc, kc / ti, 0.0
    g.kr = 1.0 / model.K
    if friction_ff and model.friction > kf_min_friction:
        g.kf = kf_frac * model.friction
        g.kf_band = max(kf_band, base.deadzone)
    return g
