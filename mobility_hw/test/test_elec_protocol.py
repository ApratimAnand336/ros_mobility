import math
from types import SimpleNamespace

import pytest

from mobility_hw.elec_protocol import (arbitration_id, counts_to_rad, decode_arbitration_id,
                                       duty_to_dir_pwm, field, shape_duty)


def test_shape_duty_zero_stays_zero():
    assert shape_duty(0.0, deadband=0.1) == 0.0


def test_shape_duty_deadband_lift_sign_and_cap():
    assert shape_duty(0.01, deadband=0.1) == pytest.approx(0.1 + 0.9 * 0.01)
    assert shape_duty(-1.0, deadband=0.1) == pytest.approx(-1.0)
    assert shape_duty(1.0, max_duty=0.8) == pytest.approx(0.8)


def test_duty_to_dir_pwm_matches_elec_convention():
    # elec mobility_node._to_pwm_bytes: count = round(pwm*127) clamped, [int(count > 0), |count|]
    assert duty_to_dir_pwm(1.0) == (True, 127)
    assert duty_to_dir_pwm(-0.5) == (False, 64)
    assert duty_to_dir_pwm(0.0) == (False, 0)
    assert duty_to_dir_pwm(2.0, pwm_max=255) == (True, 255)


def test_arbitration_ids_match_elec_scheme():
    # node << 5 | msgtype: FL (2) drive_pwm (8) -> 0x48
    assert arbitration_id(2, 8) == 0x48
    assert decode_arbitration_id(0x48) == (2, 8)


def test_counts_to_rad_wraps_and_offsets():
    assert counts_to_rad(64, 256) == pytest.approx(math.pi / 2)
    assert counts_to_rad(192, 256) == pytest.approx(-math.pi / 2)
    assert counts_to_rad(10, 256, offset_counts=10) == pytest.approx(0.0)


def test_field_reads_suffixed_and_plain_names():
    m = SimpleNamespace(explicit_mag_fl=5, drive_quad=7)
    assert field(m, "explicit_mag", "fl") == 5
    assert field(m, "drive_quad", "fl") == 7
    assert field(m, "explicit_imu", "fl") is None


def test_frame_has_data_startup_guard():
    from mobility_hw.elec_protocol import frame_has_data
    assert not frame_has_data(0, 0, 0, 0)            # mobility_can before any MCU frame
    assert not frame_has_data(None, None, None, 0)
    assert frame_has_data(0, 0, 0, -1)               # any non-zero field counts
    assert frame_has_data(17, 0, 0, 0)
    assert not frame_has_data()
