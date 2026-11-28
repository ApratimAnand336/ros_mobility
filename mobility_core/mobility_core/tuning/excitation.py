"""Setpoint programs for identification and verification, sampled at Ts.

Drive legs use several amplitudes and steer legs several ramp rates, so that the plant
gain and the friction can be separated.

The autotuner excites the plant *through* the running controller (closed loop): it only
chooses setpoints. A program is a list of (target, hold_s) legs; the setpoint moves to
each target at `rate` (inf = a step), then holds. Returned arrays are what gets published
every Ts: the setpoint and its rate (the steer loops use the rate as feedforward).

Drive legs alternate +a / -a so the rover ends roughly where it started.
"""
import math

import numpy as np


def program(legs, Ts, rate=math.inf, start=0.0):
    """legs: [(target, hold_s)] or [(target, hold_s, leg_rate)] -> (sp, sp_rate) arrays.
    A leg's own rate overrides `rate`."""
    sp, rt = [], []
    x = start
    for leg in legs:
        target, hold = leg[0], leg[1]
        r = leg[2] if len(leg) > 2 else rate
        if math.isfinite(r) and r > 0.0:
            step = r * Ts
            while abs(target - x) > 1e-12:
                dx = max(-step, min(step, target - x))
                x += dx
                sp.append(x)
                rt.append(dx / Ts)
        else:
            x = target
        n = max(1, int(round(hold / Ts)))
        sp.extend([x] * n)
        rt.extend([0.0] * n)
    return np.array(sp), np.array(rt)


def _clamp_amps(amps, max_amp):
    return [math.copysign(min(abs(a), max_amp), a) for a in amps if a != 0.0]


def drive_legs(amps, hold, max_amp, settle=0.5):
    """+a, -a for each amplitude (rad/s), then back to 0."""
    legs = [(0.0, settle)]
    for a in _clamp_amps(amps, max_amp):
        legs += [(abs(a), hold), (-abs(a), hold)]
    legs.append((0.0, hold))
    return legs


def steer_legs(amps, hold, max_amp, rates, settle=0.5):
    """+a, -a around straight ahead for each (amplitude rad, ramp rate rad/s) pair, then
    back to 0. Use at least two different rates: at a single speed the duty only takes two
    symmetric levels, and the plant gain cannot be told apart from Coulomb friction."""
    if len(rates) != len(amps):
        raise ValueError("one ramp rate per amplitude")
    legs = [(0.0, settle)]
    for a, r in zip(_clamp_amps(amps, max_amp), rates):
        legs += [(abs(a), hold, r), (-abs(a), hold, r)]
    legs.append((0.0, hold, min(rates)))
    return legs


def verify_legs(amp, hold, settle=0.5):
    """One move out and back: used for the model check and the real verification step."""
    return [(0.0, settle), (amp, hold), (0.0, hold)]
