"""Per-wheel feedback estimators for the real rover (pure maths, no ROS).

SteerEstimator: the elec team's steering EKF (rover_elec_ros2_2027,
  rover_mobility/controllers/explicit_steer.py, ExplicitController), ported with two
  changes:
    * it works in SI units (rad, rad/s). The original mixes degrees and 8-bit counts
      (their own review, finding #5). Converting raw counts is the adapter's job.
    * the PID is not in here. Our wheel_controller runs the loops.
  State x = [theta, theta_dot]. Model: theta' = theta + dt*theta_dot,
  theta_dot' = (1 - dt/t_motor)*theta_dot, the same F as the original.
  Measurements z = [mag angle, quad angle, imu rate]. H = [[1,0],[1,0],[0,1]].
  A sensor reported down is excluded by zeroing its row of H, not its R entry,
  the same as the original `trust` handling.

TickVelocity: wheel speed from a free-running encoder counter, rollover-safe,
  averaged over a short time window (the CAN side republishes the last value at a
  fixed rate, so a single sample delta is noisy: often 0, then a jump).
"""
import math

import numpy as np

from .slew import wrap_angle

H = np.array([[1.0, 0.0], [1.0, 0.0], [0.0, 1.0]])


class SteerEstimator:
    def __init__(self, t_motor=0.15, q_diag=(0.001, 0.01), r_diag=(0.05, 0.02, 0.01)):
        """q_diag: process noise (rad^2, (rad/s)^2) per second-ish step, as in the original.
        r_diag: measurement noise for mag (rad^2), quad (rad^2), imu ((rad/s)^2)."""
        if t_motor <= 0.0:
            raise ValueError("t_motor must be > 0")
        if min(r_diag) <= 0.0:
            raise ValueError("every r_diag entry must be > 0 (0 would mean 'trust fully')")
        self.t_motor = float(t_motor)
        self.Q = np.diag([float(q) for q in q_diag])
        self.R = np.diag([float(r) for r in r_diag])
        self.x = np.zeros(2)
        self.P = np.eye(2)
        self.initialised = False

    def reset(self, theta=0.0, theta_dot=0.0):
        self.x = np.array([wrap_angle(theta), theta_dot])
        self.P = np.eye(2) * 0.01
        self.initialised = True

    def predict(self, dt):
        if dt <= 0.0:
            return
        F = np.array([[1.0, dt], [0.0, max(0.0, 1.0 - dt / self.t_motor)]])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + self.Q
        self.x[0] = wrap_angle(self.x[0])

    def update(self, z, trust=(1, 1, 1)):
        """z = (mag_angle rad | None, quad_angle rad | None, imu_rate rad/s | None).
        trust: per channel 1/0. A None entry or trust 0 excludes that channel."""
        use = [1.0 if (t and v is not None and math.isfinite(v)) else 0.0
               for v, t in zip(z, trust)]
        if not any(use):
            return
        if not self.initialised:
            # Start from the first absolute angle instead of converging from 0.
            first = next((z[i] for i in (0, 1) if use[i]), None)
            self.reset(first if first is not None else 0.0)
        Heff = H * np.array(use).reshape(-1, 1)
        zz = [0.0 if v is None else float(v) for v in z]
        pred = Heff @ self.x
        y = np.array([use[0] * wrap_angle(zz[0] - pred[0]),
                      use[1] * wrap_angle(zz[1] - pred[1]),
                      use[2] * (zz[2] - pred[2])])
        S = Heff @ self.P @ Heff.T + self.R
        K = self.P @ Heff.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.x[0] = wrap_angle(self.x[0])
        self.P = (np.eye(2) - K @ Heff) @ self.P

    @property
    def theta(self):
        return float(self.x[0])

    @property
    def theta_dot(self):
        return float(self.x[1])


def signed_tick_delta(new, old, modulus):
    """Rollover-safe (new - old) for a free-running counter of `modulus` counts."""
    d = (new - old) % modulus
    return d - modulus if d > modulus / 2 else d


class TickVelocity:
    """Counter samples (time s, raw count) -> counts/s over the last `window` seconds."""

    def __init__(self, counter_bits=16, window=0.1, max_age=0.5):
        if counter_bits <= 0:
            raise ValueError("counter_bits must be > 0")
        self.mod = 1 << int(counter_bits)
        self.window = float(window)
        self.max_age = float(max_age)
        self.samples = []          # (t, unwrapped count)
        self.unwrapped = None
        self.last_raw = None

    def add(self, t, raw):
        raw = int(raw)
        if self.last_raw is None:
            self.unwrapped = 0
        else:
            self.unwrapped += signed_tick_delta(raw, self.last_raw, self.mod)
        self.last_raw = raw
        self.samples.append((float(t), self.unwrapped))
        # keep one sample older than the window so the span covers it
        while len(self.samples) > 2 and self.samples[1][0] <= t - self.window:
            self.samples.pop(0)

    def rate(self, now=None):
        """counts/s, or None until two samples span time. 0 if the data went stale."""
        if len(self.samples) < 2:
            return None
        (t0, c0), (t1, c1) = self.samples[0], self.samples[-1]
        if now is not None and now - t1 > self.max_age:
            return None
        if t1 - t0 <= 1e-6:
            return None
        return (c1 - c0) / (t1 - t0)
