"""Checks on candidate gains against an identified Model, before they touch a motor.

* closed_loop_poles / peak_sensitivity: the *sampled* loop, exactly as it runs:
  the discrete plant of sysid.Model (ZOH, integer delay) and the discrete PID of pid.py
  (backward-Euler I, D on the measurement through its first-order filter).
  Ms = max |1 / (1 + L(e^{jwTs}))| over 0 < w < pi/Ts.
  Ms <= 1.5 guarantees gain margin >= 3 (9.5 dB) and phase margin >= 38.9 deg.
* simulate_closed_loop: the real PID class against the nonlinear model (saturation,
  deadzone, friction, anti-windup included), for overshoot / settling / IAE.
"""
import dataclasses
import math

import numpy as np

from ..pid import PID, PIDGains
from .sysid import Model


# -- linear sampled-data loop --------------------------------------------------
def plant_poly(model: Model):
    """(B, A) in powers of z^-1."""
    a, d, K, Ts = model.a, model.delay_steps, model.K, model.Ts
    if model.kind == "fopdt":
        B = np.zeros(d + 2)
        B[d + 1] = (1 - a) * K
        A = np.array([1.0, -a])
    else:
        B = np.zeros(d + 3)
        B[d + 2] = (1 - a) * K * Ts
        A = np.convolve([1.0, -a], [1.0, -1.0])
    return B, A


def controller_poly(g: PIDGains, Ts):
    """Feedback part u = -C(z) y of pid.PID (setpoint and feedforward do not matter for
    stability). (B, A) in powers of z^-1."""
    alpha = Ts / (g.d_filter_tau + Ts) if g.d_filter_tau > 0.0 else 1.0
    one_m = np.array([1.0, -1.0])                    # 1 - z^-1
    filt = np.array([1.0, -(1.0 - alpha)])           # 1 - (1-alpha) z^-1
    A = np.convolve(one_m, filt)
    B = g.kp * A
    B = _add(B, g.ki * Ts * filt)
    B = _add(B, (g.kd * alpha / Ts) * np.convolve(one_m, one_m))
    if g.sp_K > 0.0:
        # Smith predictor (pid.py): the PID acts on y + M u, M = Gm(1 - z^-n), Gm the
        # delay-free model. u = -C (y + M u)  =>  u = -[C / (1 + C M)] y.
        am = math.exp(-Ts / g.sp_tau) if g.sp_tau > 0.0 else 0.0
        Am = np.array([1.0, -am])
        Bm = np.array([0.0, (1.0 - am) * g.sp_K])
        n = int(round(g.sp_delay / Ts))
        one_mn = np.zeros(n + 1)
        one_mn[0], one_mn[n] = 1.0, one_mn[n] - 1.0          # 1 - z^-n  (0 when n = 0)
        A_sp = _add(np.convolve(A, Am), np.convolve(B, np.convolve(Bm, one_mn)))
        B_sp = np.convolve(B, Am)
        return B_sp, A_sp
    return B, A


def _add(p, q):
    n = max(len(p), len(q))
    out = np.zeros(n)
    out[:len(p)] += p
    out[:len(q)] += q
    return out


def closed_loop_poles(model: Model, g: PIDGains):
    Bg, Ag = plant_poly(model)
    Bc, Ac = controller_poly(g, model.Ts)
    char = _add(np.convolve(Ag, Ac), np.convolve(Bg, Bc))
    char = np.trim_zeros(char, "b")
    return np.roots(char)


def spectral_radius(model, g):
    return float(np.max(np.abs(closed_loop_poles(model, g))))


def _polyval_zinv(p, zinv):
    return np.polyval(p[::-1], zinv)


def loop_gain(model: Model, g: PIDGains, w):
    zinv = np.exp(-1j * w * model.Ts)
    Bg, Ag = plant_poly(model)
    Bc, Ac = controller_poly(g, model.Ts)
    return (_polyval_zinv(Bg, zinv) * _polyval_zinv(Bc, zinv)) / \
        (_polyval_zinv(Ag, zinv) * _polyval_zinv(Ac, zinv))


def peak_sensitivity(model: Model, g: PIDGains, n=3000):
    """-> (Ms, w_at_peak). inf if the closed loop is unstable."""
    if spectral_radius(model, g) >= 1.0 - 1e-9:
        return math.inf, float("nan")
    w = np.geomspace(1e-3, math.pi / model.Ts * 0.999, n)
    S = 1.0 / np.abs(1.0 + loop_gain(model, g, w))
    i = int(np.argmax(S))
    return float(S[i]), float(w[i])


# -- nonlinear closed-loop simulation ------------------------------------------
def simulate_closed_loop(model: Model, g: PIDGains, sp, sp_rate=None, noise_std=0.0,
                         seed=0, stiction=True, i0=0.0, observer=None, load=None):
    """Real PID class against the identified model. -> (y, u) arrays.

    stiction: the identified friction acts as Coulomb friction with sticking, like a real
    gearbox (and mobility_core.JointPlant): a stopped joint stays stopped while |u| does
    not exceed the friction, and a moving joint that would reverse within one sample
    stops instead. Without it, the stick-slip hunting a strong integral causes on a parked
    steer wheel cannot be predicted.

    i0: initial integrator state (duty). A parked joint held by stiction keeps whatever
    integral it has, up to about the friction, without moving: the next move starts with
    that kick. Passing +/- friction checks that worst case.

    observer: optional ESOAddConfig (mobility_core.dynamic.eso): the ESO add-on runs beside
    the PID exactly as in WheelController (corrected with the measurement and last step's
    duty, its output added inside the PID before the clamp).
    load: optional array, an external load per sample in duty units (acts like -u)."""
    sp = np.asarray(sp, float)
    sp_rate = np.zeros_like(sp) if sp_rate is None else np.asarray(sp_rate, float)
    pid = PID(dataclasses.replace(g, angular=False))
    pid.integral = max(-g.i_limit, min(g.i_limit, i0))
    obs = None
    if observer is not None:
        from ..dynamic.eso import DisturbanceObserver
        obs = DisturbanceObserver(dataclasses.replace(observer, angular=False))
    u_last = 0.0
    rng = np.random.default_rng(seed)
    a, d, K, Ts = model.a, model.delay_steps, model.K, model.Ts
    fric, eps = model.friction, model.friction_eps
    n = len(sp)
    ys, us = np.empty(n), np.empty(n)
    ubuf = [0.0] * (d + 1)
    w = 0.0
    pos = 0.0
    for k in range(n):
        y = (pos if model.kind == "integrating" else w)
        ym = y + (rng.normal(0.0, noise_std) if noise_std else 0.0)
        rate = w if model.kind == "integrating" else None
        ua = obs.update(ym, u_last, Ts, freeze=obs.in_hold(sp[k] - ym, sp_rate[k])) \
            if obs is not None else 0.0
        u = pid.update(sp[k], ym, Ts, measured_rate=rate, setpoint_rate=sp_rate[k], u_add=ua)
        u_last = u
        ys[k], us[k] = y, u
        ubuf.append(u)
        u_del = ubuf.pop(0)
        if load is not None:
            u_del -= load[k]
        if stiction and fric > 0.0:
            if w == 0.0:
                if abs(u_del) <= fric:
                    w_next = 0.0
                else:
                    w_next = (1 - a) * K * (u_del - math.copysign(fric, u_del))
            else:
                w_next = a * w + (1 - a) * K * (u_del - math.copysign(fric, w))
                if w_next * w < 0.0:
                    w_next = 0.0              # friction stops it inside the sample
        else:
            w_next = a * w + (1 - a) * K * (u_del - fric * math.tanh(w / eps))
        if model.kind == "integrating":
            pos += Ts * w
        w = w_next
    return ys, us


def move_metrics(sp, y, u, Ts, target, move_start, move_end, band_rel=0.05, band_abs=0.0,
                 out_limit=1.0):
    """Response to one move of the setpoint to `target` (indices [move_start, move_end))."""
    seg_y = np.asarray(y[move_start:move_end], float)
    seg_sp = np.asarray(sp[move_start:move_end], float)
    step = abs(target - (sp[move_start - 1] if move_start > 0 else 0.0)) or abs(target) or 1.0
    sgn = 1.0 if target >= (sp[move_start - 1] if move_start > 0 else 0.0) else -1.0
    over = max(0.0, float(np.max(sgn * (seg_y - target)))) / step
    band = max(band_rel * step, band_abs)
    outside = np.nonzero(np.abs(seg_y - target) > band)[0]
    settle = (outside[-1] + 1) * Ts if len(outside) else 0.0
    tail = seg_y[-max(1, int(0.5 / Ts)):]
    ss_err = float(np.mean(np.abs(tail - target)))
    iae = float(np.sum(np.abs(seg_sp - seg_y)) * Ts)
    # oscillation: sign changes of the error after first entering the band
    e = seg_y - target
    inside = np.nonzero(np.abs(e) <= band)[0]
    flips = 0
    if len(inside):
        tail_e = e[inside[0]:]
        big = tail_e[np.abs(tail_e) > 0.5 * band]
        flips = int(np.sum(np.diff(np.sign(big)) != 0)) if len(big) > 1 else 0
    sat = float(np.mean(np.abs(np.asarray(u[move_start:move_end])) >= out_limit - 1e-3))
    return dict(overshoot=over, settle=settle, ss_err=ss_err, iae=iae, flips=flips,
                sat_frac=sat, settled=bool(settle < (move_end - move_start) * Ts - 0.25))


def verify_on_model(model: Model, g: PIDGains, amp, hold, rate=math.inf, noise_std=0.0,
                    band_abs=0.0, residual_integral=True, observer=None):
    """Simulate the verification move (0 -> amp -> 0) on the model; metrics of the out move.

    residual_integral: also start from a parked integrator of +friction and -friction
    (see simulate_closed_loop) and report the worst case of the three."""
    from .excitation import program, verify_legs
    sp, rt = program(verify_legs(amp, hold), model.Ts, rate)
    i0, i1 = out_move_window(sp, amp)
    starts = [0.0]
    if residual_integral and model.friction > 0.0:
        cap = g.hold_i_limit if g.hold_i_limit is not None else g.i_limit
        f = min(model.friction, cap)
        starts += [f, -f]
    worst = None
    for start in starts:
        y, u = simulate_closed_loop(model, g, sp, rt, noise_std, i0=start, observer=observer)
        m = move_metrics(sp, y, u, model.Ts, amp, i0, i1, band_abs=band_abs,
                         out_limit=g.out_limit)
        m["y"], m["u"], m["sp"], m["i0"] = y, u, sp, start
        if worst is None:
            worst = m
        else:
            for k in ("overshoot", "settle", "ss_err", "iae", "flips", "sat_frac"):
                if m[k] > worst[k]:
                    worst[k] = m[k]
            worst["settled"] = worst["settled"] and m["settled"]
    return worst


def out_move_window(sp, amp):
    """Indices [first sample that leaves 0, last sample at amp + 1) of a verify program."""
    sp = np.asarray(sp)
    i0 = int(np.argmax(np.abs(sp) > 1e-12))
    at = np.nonzero(np.isclose(sp, amp))[0]
    return i0, int(at[-1]) + 1


def hold_jitter(y, Ts, skip=1.0):
    """scripted_drive's parked-hold metric: back-and-forth travel (total path minus net
    change) after the first `skip` seconds. A one-way creep scores 0."""
    y = np.asarray(y, float)[int(skip / Ts):]
    if len(y) < 2:
        return 0.0
    return float(np.sum(np.abs(np.diff(y))) - abs(y[-1] - y[0]))


def hold_on_model(model: Model, g: PIDGains, amp, rate=math.inf, hold=5.0, observer=None):
    """Move to amp, then stay parked for `hold` s. -> back-and-forth jitter (y units)."""
    from .excitation import program
    sp, rt = program([(0.0, 0.5), (amp, hold, rate)], model.Ts)
    y, _ = simulate_closed_loop(model, g, sp, rt, observer=observer)
    i = int(np.argmax(np.isclose(sp, amp)))
    return hold_jitter(y[i:], model.Ts)


def load_on_model(model: Model, g: PIDGains, amp, rate=math.inf, load=0.15, observer=None):
    """Park at amp, then a load step of `load` duty for 3 s and its release.
    -> (peak |error|, IAE) from the step on."""
    from .excitation import program
    sp, rt = program([(0.0, 0.5), (amp, 6.0, rate)], model.Ts)
    i = int(np.argmax(np.isclose(sp, amp))) + int(1.5 / model.Ts)
    ld = np.zeros(len(sp))
    ld[i:i + int(3.0 / model.Ts)] = load
    y, _ = simulate_closed_loop(model, g, sp, rt, observer=observer, load=ld)
    e = np.abs(np.asarray(sp)[i:] - y[i:])
    return float(e.max()), float(e.sum() * model.Ts)
