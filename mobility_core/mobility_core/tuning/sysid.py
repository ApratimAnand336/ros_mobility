"""Fit a small plant model to logged closed-loop data (u = duty sent, y = feedback seen).

Two structures, both "first-order lag + pure delay" on the duty -> rate path:

  fopdt       (drive):  y = wheel speed            y[k+1] = a*y[k] + (1-a)*K*(u[k-d] - f*s[k])
  integrating (steer):  y = steer angle, w = rate  w[k+1] = a*w[k] + (1-a)*K*(u[k-d] - f*s[k])
                                                   y[k+1] = y[k] + Ts*w[k]

  a = exp(-Ts/tau), K in rad/s per unit duty, d = delay in samples (theta = d*Ts),
  f = Coulomb friction expressed as duty, s = tanh(measured rate / eps) (smooth sign).

Both are fitted on the rate signal (see fit()).
Output-error fit, not one-step-ahead (ARX): the model is *simulated* from u alone and
compared with y. That is unbiased under measurement noise and works with staircase
feedback (20 Hz encoder data re-sent at 100 Hz), which wrecks an ARX fit. For a fixed
(d, tau) the simulated output is linear in (K, K*f, initial condition), so the search is
a grid over d and tau with one small linear least squares each, then a 1-D refinement of
tau. Deterministic and fast (well under a second per joint).

All friction sits on the input side, before the delay-free state, and the same structure
is used again in validate.simulate_closed_loop, so fit and validation agree.
"""
import math
from dataclasses import asdict, dataclass

import numpy as np
from scipy.optimize import minimize_scalar
from scipy.signal import lfilter


@dataclass
class Model:
    kind: str                 # "fopdt" | "integrating"
    K: float                  # rad/s per unit duty (steady-state rate gain)
    tau: float                # s, lag time constant
    theta: float              # s, pure delay = delay_steps * Ts
    friction: float           # duty, Coulomb friction equivalent
    Ts: float                 # s, sample time of the fit
    friction_eps: float = 0.05   # rad/s, smooth-sign width used in the fit
    hold: int = 1                # detected sample-and-hold length of the feedback, samples
    r2: float = float("nan")         # held-out (blocked cross-validation)
    r2_train: float = float("nan")
    cond: float = float("nan")       # condition number of the normalised regressors
    rms_resid: float = float("nan")
    n: int = 0

    @property
    def delay_steps(self):
        return int(round(self.theta / self.Ts))

    @property
    def a(self):
        return math.exp(-self.Ts / max(self.tau, 1e-9))

    def scaled(self, K_scale=1.0, extra_delay_steps=0, tau_scale=1.0):
        """A perturbed copy (for robustness checks)."""
        m = Model(**asdict(self))
        m.K *= K_scale
        m.tau *= tau_scale
        m.theta = (self.delay_steps + extra_delay_steps) * self.Ts
        return m

    def to_dict(self):
        return {k: (float(v) if isinstance(v, (float, np.floating)) else v)
                for k, v in asdict(self).items()}


# -- signal helpers ------------------------------------------------------------
def resample(t_src, x_src, t_grid):
    """Zero-order hold of samples (t_src, x_src) onto t_grid. Grid points before the
    first sample take the first value."""
    t_src = np.asarray(t_src, float)
    x_src = np.asarray(x_src, float)
    idx = np.searchsorted(t_src, t_grid, side="right") - 1
    return x_src[np.clip(idx, 0, len(x_src) - 1)]


def make_grid(t_u, t_y, Ts):
    t0 = max(t_u[0], t_y[0])
    t1 = min(t_u[-1], t_y[-1])
    if t1 - t0 < 10 * Ts:
        raise ValueError("u and y logs barely overlap")
    return np.arange(t0, t1, Ts)


def _delay(x, d):
    if d <= 0:
        return x
    return np.concatenate([np.full(d, x[0]), x[:-d]])


def _lag(x, a):
    """Unit-gain discrete first-order lag with the same timing as the model:
    out[k+1] = a*out[k] + (1-a)*x[k], out[0] = 0."""
    return lfilter([0.0, 1.0 - a], [1.0, -a], x)


def smooth_rate(y, Ts, width=5):
    """Rate from positions: central difference, then a moving average (staircase-safe)."""
    g = np.gradient(y, Ts)
    if width > 1 and len(g) > width:
        g = np.convolve(g, np.ones(width) / width, mode="same")
    return g


def hold_length(x, min_frac=0.5):
    """Typical number of samples a value is held (1 = fresh every sample). Detects
    sample-and-hold feedback such as 20 Hz encoder data or Unity's per-frame updates."""
    x = np.asarray(x, float)
    same = np.abs(np.diff(x)) < 1e-12
    if len(same) == 0 or np.mean(same) < min_frac:
        return 1
    change = np.flatnonzero(~same)
    if len(change) < 3:
        return 1
    return max(1, int(round(float(np.median(np.diff(change))))))


def centred_mean(x, width):
    if width <= 1:
        return np.asarray(x, float)
    pad = width // 2
    xp = np.pad(np.asarray(x, float), (pad, width - 1 - pad), mode="edge")
    return np.convolve(xp, np.ones(width) / width, mode="valid")


def _regressors(u, s, n, d, a):
    """Columns of the linear model for fixed (d, a): duty, friction, initial condition."""
    r_u = _lag(_delay(u, d), a)
    r_f = _lag(s, a)
    r_ic = a ** np.arange(n)                     # decay of a non-zero initial rate
    return np.column_stack([r_u, -r_f, r_ic])


def _r2(y, yhat):
    v = float(np.var(y))
    if v <= 1e-12:
        return 0.0
    return 1.0 - float(np.mean((y - yhat) ** 2)) / v


def fit(kind, u, y, Ts, max_delay=0.25, friction_eps=0.05, rate=None,
        tau_range=(0.002, 2.0), stop_eps=None, rest_s=0.4, block_s=0.5):
    """Fit a Model to uniformly sampled u (duty) and y (speed for fopdt, angle for
    integrating).

    Both kinds are fitted on the *rate* path (duty -> rad/s). For the steer (integrating)
    loop the rate is `rate` if given, else the centred, smoothed derivative of the angle,
    which keeps the same delay as the angle the P term sees. Fitting the angle directly
    is fragile: a small duty that does not move a wheel stuck in stiction integrates
    into a large position drift and drags the fit.

    Samples where the wheel is (nearly) stopped are left out of the least squares
    (stiction is not in the model; they carry no dynamics anyway). stop_eps defaults to
    max(0.02, 3 x the rate noise during the first rest_s seconds).
    """
    if kind not in ("fopdt", "integrating"):
        raise ValueError(kind)
    u = np.asarray(u, float)
    y = np.asarray(y, float)
    n = len(y)
    if n != len(u) or n < 50:
        raise ValueError("need >= 50 equally long samples")
    if kind == "integrating":
        w = smooth_rate(np.unwrap(y), Ts) if rate is None else np.asarray(rate, float)
    else:
        w = y
    # Sample-and-hold feedback: fit the centre of the stairs. A stair is the true signal
    # held for L samples; its centred mean follows the signal delayed by about L/2,
    # which the delay search then picks up (the controller sees that delay too).
    hold = hold_length(w)
    w = centred_mean(w, hold)
    n_rest = max(5, int(rest_s / Ts))
    if stop_eps is None:
        stop_eps = max(0.02, 3.0 * float(np.std(w[:n_rest])))
    s = np.tanh(w / friction_eps)
    # Blocked cross-validation: every third block of block_s seconds is held out, so the
    # training and validation sets both see every leg of the excitation. (A plain
    # "last 30 %" split validates on a different regime than it trained on.)
    moving = np.abs(w) >= stop_eps
    blk = max(1, int(block_s / Ts))
    held = (np.arange(n) // blk) % 3 == 2
    tr = moving & ~held
    va = moving & held
    if tr.sum() < 20 or va.sum() < 10:
        raise ValueError("the joint hardly moved (too few samples above stop_eps)")

    def solve(d, tau):
        a = math.exp(-Ts / tau)
        X = _regressors(u, s, n, d, a)
        coef, *_ = np.linalg.lstsq(X[tr], w[tr], rcond=None)
        sse = float(np.sum((X[tr] @ coef - w[tr]) ** 2))
        return sse, coef, X

    d_max = int(round(max_delay / Ts))
    taus = np.geomspace(tau_range[0], tau_range[1], 40)
    best = (math.inf, 0, taus[0])
    for d in range(d_max + 1):
        for tau in taus:
            sse = solve(d, tau)[0]
            if sse < best[0]:
                best = (sse, d, tau)
    _, d, tau0 = best
    lo, hi = math.log(max(tau_range[0], tau0 / 1.6)), math.log(min(tau_range[1], tau0 * 1.6))
    tau = tau0
    if hi > lo:
        res = minimize_scalar(lambda lt: solve(d, math.exp(lt))[0], bounds=(lo, hi),
                              method="bounded", options={"xatol": 1e-3})
        if res.fun <= best[0]:
            tau = math.exp(res.x)
    sse, coef, X = solve(d, tau)
    K, Kf = float(coef[0]), float(coef[1])
    friction = Kf / K if abs(K) > 1e-9 else 0.0
    what = X @ coef
    Xn = X[tr][:, :2] / np.maximum(np.linalg.norm(X[tr][:, :2], axis=0), 1e-12)
    cond = float(np.linalg.cond(Xn)) if np.all(np.isfinite(Xn)) else math.inf
    return Model(kind=kind, K=K, tau=float(tau), theta=d * Ts, friction=float(friction),
                 Ts=Ts, friction_eps=friction_eps, hold=hold, r2=_r2(w[va], what[va]),
                 r2_train=_r2(w[tr], what[tr]), cond=cond,
                 rms_resid=float(math.sqrt(sse / max(1, int(tr.sum())))), n=n)


def simulate_open_loop(model: Model, u, y0=0.0, rate0=0.0, rate_for_sign=None):
    """Simulate the model from u alone (used by tests and plots)."""
    u = np.asarray(u, float)
    a, d = model.a, model.delay_steps
    w = rate0
    y = y0
    out = np.empty(len(u))
    for k in range(len(u)):
        out[k] = y
        uk = u[k - d] if k - d >= 0 else u[0]
        sgn_src = w if rate_for_sign is None else rate_for_sign[k]
        w_next = a * w + (1 - a) * model.K * (uk - model.friction *
                                              math.tanh(sgn_src / model.friction_eps))
        if model.kind == "integrating":
            y = y + model.Ts * w
        else:
            y = w_next
        w = w_next
    return out
