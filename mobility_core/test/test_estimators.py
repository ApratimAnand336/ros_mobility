import math

import pytest

from mobility_core.estimators import SteerEstimator, TickVelocity, signed_tick_delta

DT = 0.01


def test_estimator_starts_from_first_absolute_angle():
    e = SteerEstimator()
    e.update((0.5, 0.5, 0.0))
    assert e.theta == pytest.approx(0.5, abs=1e-6)


def test_estimator_tracks_a_constant_rate_turn():
    e, theta, rate = SteerEstimator(), 0.0, 0.4
    for _ in range(300):
        theta += rate * DT
        e.predict(DT)
        e.update((theta, theta, rate))
    assert e.theta == pytest.approx(theta, abs=0.02)
    assert e.theta_dot == pytest.approx(rate, abs=0.05)


def test_estimator_is_wrap_aware_across_pi():
    e = SteerEstimator()
    e.update((math.pi - 0.05, math.pi - 0.05, 0.0))
    for _ in range(50):
        e.predict(DT)
        e.update((-math.pi + 0.05, -math.pi + 0.05, 0.0))
    assert abs(math.remainder(e.theta - (-math.pi + 0.05), 2 * math.pi)) < 0.02


def test_untrusted_channel_has_no_effect():
    a, b = SteerEstimator(), SteerEstimator()
    for _ in range(100):
        a.predict(DT)
        b.predict(DT)
        a.update((0.3, 0.3, 0.0), trust=(0, 1, 1))
        b.update((99.0, 0.3, 0.0), trust=(0, 1, 1))   # garbage mag, excluded
    assert a.theta == pytest.approx(b.theta, abs=1e-9)


def test_estimator_rejects_zero_r():
    with pytest.raises(ValueError):
        SteerEstimator(r_diag=(0.0, 0.02, 0.01))


def test_signed_tick_delta_rollover():
    assert signed_tick_delta(5, 65530, 1 << 16) == 11
    assert signed_tick_delta(65530, 5, 1 << 16) == -11


def test_tick_velocity_over_window_and_rollover():
    v = TickVelocity(counter_bits=16, window=0.1)
    t, c = 0.0, 65000
    for _ in range(20):            # 20 Hz, 100 counts per sample -> 2000 counts/s
        v.add(t, c % 65536)
        t += 0.05
        c += 100
    assert v.rate(now=t - 0.05) == pytest.approx(2000.0)
    assert v.rate(now=t + 1.0) is None   # stale
