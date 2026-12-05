"""Standalone ADRC: an extended state observer (ESO) plus a simple control law, as a
drop-in replacement for one PID loop. No PID, no kv/ks/kr feedforward, no autotuner gate:
the point is to see how the ESO idea behaves on its own (docs/DYNAMIC_PID.md, step "ESO").

The idea (Han; Gao's bandwidth tuning): write every loop as
    order 1 (drive, speed w):      w'  = b0 * u + f
    order 2 (steer, angle th):     th'' = b0 * u + f
b0 is the only model: how much acceleration one unit of duty gives. f is EVERYTHING else
(friction, slope, sand, back-EMF, a wrong b0), lumped into one unknown "total disturbance".

ESO: a small simulation of that equation runs beside the real joint, with f as an extra
state. Its output is compared with the measurement and the mismatch corrects all states:
    order 1: states z = [w_hat, f_hat]
    order 2: states z = [th_hat, w_hat, f_hat]
Discrete, predictor form, observer poles all at exp(-wo*dt) (wo = observer bandwidth):
    z[k+1] = Ad z[k] + Bd u[k] + L (y[k] - z1[k])
The duty fed to the observer is the duty actually applied (after the clamp), so the
observer never mistakes its own saturation for a disturbance.

Control law: cancel f_hat, then a plain P (order 1) or PD (order 2) on the estimates:
    order 1: u = (wc (r - w_hat) - f_hat) / b0
    order 2: u = (wc^2 (r - th_hat) + 2 wc (r' - w_hat) - f_hat) / b0
wc = closed-loop bandwidth. No integrator: f_hat removes steady errors.
Rule of thumb: wo = 3..10 x wc; both are limited by the loop delay (roughly wo * delay
well below 1), which is what the tests are for.
"""
import math
from dataclasses import dataclass

import numpy as np

from ..slew import wrap_angle


@dataclass
class ADRCGains:
    order: int = 1             # 1: speed loop (drive), 2: position loop (steer)
    b0: float = 100.0          # rad/s^2 per unit duty
    wc: float = 10.0           # rad/s, controller bandwidth
    wo: float = 40.0           # rad/s, observer bandwidth
    out_limit: float = 1.0
    f_limit: float = math.inf  # |f_hat| <= f_limit * b0 (i.e. in duty units); inf = off
    angular: bool = False      # wrap angle errors (steer)


def _observer_matrices(order, b0, wo, dt, tau=0.0):
    """tau > 0: the known part of the model includes a first-order lag (drive: speed' =
    -speed/tau + b0 u + f; steer: angle'' = -angle'/tau + b0 u + f), so f is only what the
    identified model does not explain."""
    a = math.exp(-dt / tau) if tau > 0.0 else 1.0
    g = tau * (1.0 - a) if tau > 0.0 else dt          # integral of exp over one step
    if order == 1:
        A = np.array([[a, g], [0.0, 1.0]])
        B = np.array([b0 * g, 0.0])
    else:
        A = np.array([[1.0, g, 0.5 * dt * g], [0.0, a, g], [0.0, 0.0, 1.0]])
        B = np.array([0.5 * b0 * dt * g, b0 * g, 0.0])
    n = order + 1
    p = math.exp(-wo * dt)
    # Ackermann's formula for the observer gain: poles of (A - L C) all at p.
    C = np.zeros(n)
    C[0] = 1.0
    O = np.array([C @ np.linalg.matrix_power(A, i) for i in range(n)])
    coeffs = np.poly([p] * n)                         # z^n + a1 z^(n-1) + ... + an
    phi = sum(c * np.linalg.matrix_power(A, n - i) for i, c in enumerate(coeffs))
    e_n = np.zeros(n)
    e_n[-1] = 1.0
    L = phi @ np.linalg.solve(O, e_n)
    return A, B, L


class ADRC:
    """Same interface as mobility_core.pid.PID (update/reset/output/saturated/error)."""

    def __init__(self, gains: ADRCGains):
        self.g = gains
        self._mats = None
        self.reset()

    def reset(self):
        self.z = None
        self.u_applied = 0.0
        self.output = 0.0
        self.saturated = False
        self.error = 0.0
        self.integral = 0.0          # f_hat in duty units, for diagnostics like the PID's I

    def _matrices(self, dt):
        key = (self.g.order, self.g.b0, self.g.wo, round(dt, 6))
        if self._mats is None or self._mats[0] != key:
            self._mats = (key, _observer_matrices(self.g.order, self.g.b0, self.g.wo, dt))
        return self._mats[1]

    def update(self, setpoint, measurement, dt, measured_rate=None, setpoint_rate=0.0,
               u_add=0.0):
        g = self.g
        if dt <= 0.0 or not (math.isfinite(setpoint) and math.isfinite(measurement)):
            return self.output
        A, B, L = self._matrices(dt)
        n = g.order + 1
        if self.z is None:
            self.z = np.zeros(n)
            self.z[0] = measurement
        # Correct with the measurement, predict with the duty applied last step.
        e_obs = measurement - self.z[0]
        if g.angular:
            e_obs = wrap_angle(e_obs)
        self.z = A @ self.z + B * self.u_applied + L * e_obs
        if g.angular:
            self.z[0] = wrap_angle(self.z[0])
        if math.isfinite(g.f_limit):
            lim = g.f_limit * g.b0
            self.z[-1] = max(-lim, min(lim, self.z[-1]))
        # Control law on the estimates.
        err = setpoint - self.z[0]
        if g.angular:
            err = wrap_angle(err)
        if g.order == 1:
            u0 = g.wc * err
        else:
            u0 = g.wc * g.wc * err + 2.0 * g.wc * (setpoint_rate - self.z[1])
        u_raw = (u0 - self.z[-1]) / g.b0 + u_add
        u = max(-g.out_limit, min(g.out_limit, u_raw))
        self.saturated = abs(u_raw) >= g.out_limit
        e = setpoint - measurement
        self.error = wrap_angle(e) if g.angular else e
        self.integral = -self.z[-1] / g.b0
        self.output = self.u_applied = u
        return u

    @property
    def f_hat(self):
        return 0.0 if self.z is None else float(self.z[-1])


@dataclass
class ESOAddConfig:
    """ESO beside the PID (add-on). The PID and its feedforward stay; the ESO adds
    u_add = -f_hat / b0 (clamped, rate-limited), cancelling only the load the identified
    model does not explain."""
    order: int = 1             # 1: drive speed loops, 2: steer angle loops
    b0: float = 100.0          # rad/s^2 per duty: K / tau of the autotuner's model
    tau: float = 0.0           # s, the model's lag (back-EMF etc.), so kv is not doubled
    wo: float = 20.0           # rad/s, observer bandwidth (keep below ~1/delay)
    out_limit: float = 0.5     # |u_add| at most (duty)
    rate_limit: float = 2.0    # duty/s; 0 = off
    angular: bool = False
    # Hold band (rad or rad/s), 0 = off: while the setpoint is steady and |error| is inside
    # it, the observer holds its output (like the PID's deadzone). Without it, on a
    # quantised sensor (8-bit steering encoder through the EKF) the observer chases the
    # count steps and the parked wheel hunts (bench harness, docs/DYNAMIC_PID.md sec. 7d).
    hold_band: float = 0.0
    # While held, |u_add| is eased (at rate_limit) down to at most hold_cap (duty). Set it
    # below the joint's static friction (the autotuner: 0.7 x identified friction, like
    # kf): a held push the size of the friction it learned while moving creeps the parked
    # joint, and on a quantised sensor that becomes a slow hunt. inf = hold as is.
    hold_cap: float = math.inf


class DisturbanceObserver:
    """The ESO alone: estimates f from the measurement and the duty actually applied."""

    def __init__(self, cfg: ESOAddConfig):
        self.cfg = cfg
        self._mats = None
        self.reset()

    def reset(self):
        self.z = None
        self.u_add = 0.0

    def in_hold(self, error, setpoint_rate):
        """True while parked on target: steady setpoint, |error| inside hold_band."""
        c = self.cfg
        if c.hold_band <= 0.0:
            return False
        if c.angular:
            error = wrap_angle(error)
        return abs(setpoint_rate) < 1e-9 and abs(error) < c.hold_band

    def update(self, measurement, u_applied, dt, freeze=False):
        """Correct with this measurement and predict with the duty applied over the last
        step. -> u_add (duty to add to the PID before its clamp).
        u_applied: the duty whose effect the observer should model; leave out any
        feedforward that already cancels a known load (e.g. the slope term), or the ESO
        will "find" that load and cancel it a second time.
        freeze: hold f_hat and the output (e.g. while parked: at standstill stiction breaks
        the model and the estimate drifts, letting the rover creep); the speed state
        follows the measurement so it restarts cleanly."""
        c = self.cfg
        if dt <= 0.0 or not math.isfinite(measurement) or not math.isfinite(u_applied):
            return self.u_add
        if freeze and self.z is not None:
            self.z[0] = measurement
            if c.order == 2:
                self.z[1] = 0.0
            if math.isfinite(c.hold_cap):
                target = max(-c.hold_cap, min(c.hold_cap, self.u_add))
                step = c.rate_limit * dt if c.rate_limit > 0.0 else math.inf
                self.u_add = max(self.u_add - step, min(self.u_add + step, target))
                # keep f_hat consistent with the output, so leaving the hold is bumpless
                self.z[-1] = -self.u_add * c.b0
            return self.u_add
        key = (c.order, c.b0, c.wo, c.tau, round(dt, 6))
        if self._mats is None or self._mats[0] != key:
            A, B, L = _observer_matrices(c.order, c.b0, c.wo, dt, c.tau)
            # plain floats: numpy's per-call overhead on a 3x3 is ~5x the arithmetic
            self._mats = (key, tuple(tuple(float(x) for x in r) for r in A),
                          tuple(float(x) for x in B), tuple(float(x) for x in L))
        _, A, B, L = self._mats
        z = self.z
        if z is None:
            z = [0.0] * (c.order + 1)
            z[0] = float(measurement)
        e = measurement - z[0]
        if c.angular:
            e = wrap_angle(e)
        n = len(z)
        z = [sum(A[i][k] * z[k] for k in range(n)) + B[i] * u_applied + L[i] * e
             for i in range(n)]
        if c.angular:
            z[0] = wrap_angle(z[0])
        self.z = z
        lim_f = c.out_limit * c.b0
        self.z[-1] = max(-lim_f, min(lim_f, self.z[-1]))      # no wind-up of f_hat
        target = -self.z[-1] / c.b0
        if c.rate_limit > 0.0:
            step = c.rate_limit * dt
            target = max(self.u_add - step, min(self.u_add + step, target))
        self.u_add = max(-c.out_limit, min(c.out_limit, target))
        return self.u_add

    @property
    def f_hat(self):
        return 0.0 if self.z is None else float(self.z[-1])
