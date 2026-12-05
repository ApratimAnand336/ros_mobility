"""Scorecard: is a loop healthy, and is a change better than the baseline?

Three tiers (DYNAMIC_PID.md, section 3):
  A  hard safety: oscillation, saturation, chatter, integrator at its limit, error envelope.
     Any violation -> fall back to the baseline.
  B  performance: IAE (normalised), lag, p95 error, energy.
  C  adaptation health (switch rate etc.); computed by the adaptive layers themselves.

trace_metrics() works on arrays from one loop (a run, or a rolling window online).
compare() turns two metric dicts (baseline, candidate) into one score J: 1.0 = same as the
baseline, lower is better. A candidate is accepted only if it breaks no Tier A limit and
J <= 1 - margin (the margin covers run-to-run noise; lockstep runs repeat to ~0.1-0.4 deg).
"""
import math
from dataclasses import dataclass

import numpy as np


def _wrap(a):
    return (a + np.pi) % (2.0 * np.pi) - np.pi


def trace_metrics(t, sp, y, u, *, integral=None, i_limit=None, out_limit=1.0,
                  angular=False, band=None, sp_steady_rate=None, scale=None, max_lag=1.0):
    """Metrics of one loop over a trace.

    t, sp, y, u: equal-length arrays (s, setpoint, measurement, applied duty).
    integral / i_limit: the PID integrator trace and its limit (optional).
    band: error noise band for the oscillation count (default: the larger of 2 % of scale
        and 3x the measurement noise, estimated robustly from sample-to-sample changes, so
        plant ripple, e.g. Unity's wheel hulls, is not counted as loop oscillation).
    sp_steady_rate: |d sp/dt| below which the setpoint counts as steady (default 5 % of
        scale per s). Oscillation is counted only while the setpoint is steady.
    scale: normalisation (default: max(|sp|) or 1). IAE_n = IAE / (duration * scale).
    max_lag: s, search range for the setpoint -> measurement lag.
    Returns a dict (floats; nan where not defined).
    """
    t, sp, y, u = (np.asarray(a, float) for a in (t, sp, y, u))
    n = len(t)
    if n < 3:
        raise ValueError("need at least 3 samples")
    dt = np.diff(t)
    dur = float(t[-1] - t[0])
    e = sp - y
    if angular:
        e = _wrap(e)
    if scale is None:
        scale = float(np.max(np.abs(sp))) or 1.0
    if band is None:
        dy = np.diff(y)
        noise = 1.4826 * float(np.median(np.abs(dy - np.median(dy)))) / math.sqrt(2.0)
        band = max(1e-3, 0.02 * scale, 3.0 * noise)
    m_band = band
    sp_steady_rate = 0.05 * scale if sp_steady_rate is None else sp_steady_rate

    ae = np.abs(e)
    iae = float(np.sum(0.5 * (ae[1:] + ae[:-1]) * dt))
    m = dict(duration=dur, band=m_band, iae=iae, iae_n=iae / max(dur, 1e-9) / scale,
             e_p95=float(np.percentile(ae, 95)), e_max=float(ae.max()))

    # Saturation and chatter (RMS of the per-sample duty change, per second of data).
    m["sat_frac"] = float(np.mean(np.abs(u) >= 0.95 * out_limit))
    du = np.diff(u)
    m["chatter"] = float(np.sqrt(np.mean(du ** 2)))
    m["energy"] = float(np.sum(np.abs(u[:-1]) * dt))

    # Oscillation: sign changes of the error through +/- band (hysteresis), while steady.
    sp_rate = np.abs(np.gradient(sp, t)) if not angular else np.abs(np.gradient(np.unwrap(sp), t))
    steady = sp_rate < sp_steady_rate
    flips, state, steady_time = 0, 0, 0.0
    for k in range(1, n):
        if not steady[k]:
            state = 0
            continue
        steady_time += t[k] - t[k - 1]
        s = 1 if e[k] > band else (-1 if e[k] < -band else 0)
        if s != 0:
            if state != 0 and s != state:
                flips += 1
            state = s
    m["steady_time"] = steady_time
    m["osc_flips_per_s"] = flips / steady_time if steady_time > 0.5 else math.nan

    # Lag: the shift that best correlates (Pearson) the setpoint with the measurement.
    m["lag"] = math.nan
    if np.std(sp) > 1e-3 * scale and dur > 2 * max_lag:
        ts = float(np.median(dt))
        grid = np.arange(t[0], t[-1], ts)
        a = np.interp(grid, t, sp); a -= a.mean()
        b = np.interp(grid, t, y); b -= b.mean()
        kmax = int(max_lag / ts)
        best, best_k = -np.inf, 0
        for k in range(0, kmax + 1):
            x, z = a[:len(a) - k], b[k:]
            c = float(np.dot(x - x.mean(), z - z.mean())
                      / (np.std(x) * np.std(z) * len(x) + 1e-12))
            if c > best:
                best, best_k = c, k
        m["lag"] = best_k * ts

    m["i_near_limit_frac"] = math.nan
    if integral is not None and i_limit:
        m["i_near_limit_frac"] = float(np.mean(np.abs(np.asarray(integral)) >= 0.9 * i_limit))
    return m


@dataclass
class ScoreLimits:
    """Tier A limits. Starting values, to calibrate in Unity; e_p95 per loop type."""
    osc_flips_per_s: float = 4.0     # absolute; if the baseline already exceeds it, the
                                     # candidate may not exceed osc_ratio x the baseline
    osc_ratio: float = 1.25
    sat_frac: float = 0.20
    chatter_ratio: float = 2.0       # vs the baseline's chatter
    i_near_limit_frac: float = 0.5   # of the window (online windows are ~2 s)
    e_p95: float = math.inf          # steer: 5 deg; drive: 25 % of the speed scale


def check_limits(m, limits: ScoreLimits = None, baseline=None):
    """-> list of (name, value, limit) for every broken Tier A limit (empty = safe)."""
    lim = limits or ScoreLimits()
    bad = []

    def chk(name, value, limit):
        if value is not None and not math.isnan(value) and value > limit:
            bad.append((name, value, limit))
    osc_lim = lim.osc_flips_per_s
    if baseline is not None:
        b = baseline.get("osc_flips_per_s")
        if b is not None and not math.isnan(b) and b > osc_lim:
            osc_lim = lim.osc_ratio * b
    chk("osc_flips_per_s", m.get("osc_flips_per_s"), osc_lim)
    chk("sat_frac", m.get("sat_frac"), lim.sat_frac)
    chk("i_near_limit_frac", m.get("i_near_limit_frac"), lim.i_near_limit_frac)
    chk("e_p95", m.get("e_p95"), lim.e_p95)
    if baseline is not None and baseline.get("chatter", 0.0) > 1e-9:
        chk("chatter_ratio", m["chatter"] / baseline["chatter"], lim.chatter_ratio)
    return bad


WEIGHTS = {"iae": 1.0, "lag": 0.5, "chatter": 0.2}


def compare(baseline, candidate, weights=None, sat_weight=1.0, margin=0.10, limits=None):
    """Score a candidate against the baseline (same scenario, same seed).

    J = sum_k w_k * cand_k / base_k / sum_k w_k  +  sat_weight * (sat_c - sat_b)
    over the metrics both runs define. J = 1.0: same as the baseline; lower is better.
    -> dict(J, ratios, violations, accept) where accept = no Tier A violation and
    J <= 1 - margin.
    """
    w = weights or WEIGHTS
    num, den, ratios = 0.0, 0.0, {}
    for k, wk in w.items():
        b, c = baseline.get(k), candidate.get(k)
        if b is None or c is None or math.isnan(b) or math.isnan(c) or b <= 1e-12:
            continue
        ratios[k] = c / b
        num += wk * c / b
        den += wk
    J = (num / den if den else 1.0) + sat_weight * (candidate["sat_frac"] - baseline["sat_frac"])
    viol = check_limits(candidate, limits, baseline)
    return dict(J=J, ratios=ratios, violations=viol, accept=not viol and J <= 1.0 - margin)


def stuck_events(t, v_cmd, v_body, cmd_min=0.1, ratio=0.2, min_dur=1.0):
    """Vehicle level: intervals where |commanded speed| > cmd_min but the measured body
    speed (EKF, not wheels) is below ratio * commanded, for at least min_dur s.
    -> list of (t_start, t_end)."""
    t, vc, vb = (np.asarray(a, float) for a in (t, v_cmd, v_body))
    bad = (np.abs(vc) > cmd_min) & (np.abs(vb) < ratio * np.abs(vc))
    out, start = [], None
    for k in range(len(t)):
        if bad[k] and start is None:
            start = t[k]
        elif not bad[k] and start is not None:
            if t[k] - start >= min_dur:
                out.append((start, t[k]))
            start = None
    if start is not None and t[-1] - start >= min_dur:
        out.append((start, t[-1]))
    return out
