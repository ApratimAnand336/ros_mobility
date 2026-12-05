import math

import pytest

from mobility_core.gnss import (GnssNoise, enu_to_geodetic, geodetic_to_enu, navsat_yaw_offset,
                                north_east, rotate, world_to_enu)

DATUM = (38.4063, -110.7917, 1350.0)


def test_unity_z_north_means_unity_x_east():
    # ROS world: x = Unity +z, y = -Unity x. "+z" north -> east = Unity +x = ROS -y.
    assert world_to_enu(1.0, 0.0, 0.0, "+z") == (0.0, 1.0, 0.0)
    assert world_to_enu(0.0, -1.0, 0.0, "+z") == (1.0, 0.0, 0.0)


@pytest.mark.parametrize("axis", ["+z", "-z", "+x", "-x"])
def test_enu_is_right_handed(axis):
    n, e = north_east(axis)
    assert e[0] * n[1] - e[1] * n[0] == pytest.approx(1.0)   # e x n = +up


@pytest.mark.parametrize("axis", ["+z", "-z", "+x", "-x"])
def test_yaw_offset_turns_imu_yaw_into_enu_yaw(axis):
    # A rover facing ROS-world direction psi: its true ENU heading is the angle of that
    # direction in (east, north); navsat computes yaw_offset + psi.
    off = navsat_yaw_offset(axis)
    for psi in (0.0, 0.7, -2.0):
        e, n, _ = world_to_enu(math.cos(psi), math.sin(psi), 0.0, axis)
        d = (off + psi) - math.atan2(n, e)
        assert math.remainder(d, 2 * math.pi) == pytest.approx(0.0, abs=1e-12)


def test_yaw_offset_plus_z_is_pi_over_2():
    assert navsat_yaw_offset("+z") == pytest.approx(math.pi / 2)


def test_bad_axis():
    with pytest.raises(ValueError):
        north_east("+y")


def test_geodetic_scale_and_round_trip():
    lat, lon, alt = enu_to_geodetic(0.0, 111.0, 0.0, *DATUM)
    assert (lat - DATUM[0]) == pytest.approx(0.001, rel=0.01)          # ~111 km per degree
    lat, lon, alt = enu_to_geodetic(87.3, 0.0, 0.0, *DATUM)
    assert (lon - DATUM[1]) == pytest.approx(87.3 / (111320 * math.cos(math.radians(DATUM[0]))), rel=0.01)
    e, n, u = geodetic_to_enu(*enu_to_geodetic(123.4, -56.7, 2.5, *DATUM), *DATUM)
    assert (e, n, u) == pytest.approx((123.4, -56.7, 2.5), abs=1e-6)


def test_noise_statistics():
    nz = GnssNoise(0.3, 0.5, 1.5, 2.5, 120.0, seed=3)
    assert nz.variances() == pytest.approx([0.09 + 2.25, 0.09 + 2.25, 0.25 + 6.25])
    errs = [nz.sample(0.2 * k) for k in range(20)]
    # over 4 s the drift barely moves: consecutive errors differ by ~white noise only
    jumps = [abs(a[0] - b[0]) for a, b in zip(errs, errs[1:])]
    assert max(jumps) < 1.5
    zero = GnssNoise(0, 0, 0, 0, 60.0)
    assert zero.sample(1.0) == [0.0, 0.0, 0.0]


def test_rotate():
    s = math.sqrt(0.5)
    assert rotate((0, 0, s, s), (1.0, 0.0, 0.0)) == pytest.approx((0.0, 1.0, 0.0))   # yaw +90
    assert rotate((0, 0, 0, 1), (-0.3, 0.0, 1.0)) == pytest.approx((-0.3, 0.0, 1.0))
