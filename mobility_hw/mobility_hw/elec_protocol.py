"""The elec subdivision's mobility CAN interface (rover_elec_ros2_2027), pure Python.

On the rover the CAN bus belongs to the elec team's nodes; we never open it ourselves:

  can_adapter (ours)  --/drive_command (can_interfaces/DriveCommand)-->  mobility_can
  mobility_can  --/can_bus_to_controller (CanMessage)-->  can_controller  --socketcan-->  bus
  bus --> can_controller --/can_messages_received--> mobility_can
  mobility_can --/encoder_data_{FL,FR,BL,BR} (can_interfaces/MobilityData{FL,..})--> can_adapter
               --/sensor_check_{fl,..} (Int8MultiArray [mag_ok, imu_ok])--> can_adapter
               --/ls_{fl,..} (Int8MultiArray [switch, reserved])--> can_adapter

Reference: src/can_controller/can_controller/{arbitration_id,mobility_can,can_controller}.py.
Frame-level details (for reading candump, not used by our code):
  arbitration id = node << 5 | msgtype, 11-bit standard id, 500 kbit, little-endian
  nodes FR=1 FL=2 BR=3 BL=4
  msgtype 7 explicit_pwm, 8 drive_pwm: data [direction 0/1, pwm]
  msgtype 0 motor_data:  int16 steer quad, int16 drive quad, int16 steer current, int16 drive current
  msgtype 1 sensor_data: int16 mag, u8 imu_ok, int16 imu, u8 mag_ok
  msgtype 10 limit_switch: [ls1, ls2]
  msgtype 2 heartbeat (PC -> node, [a+i, b+i]), 6 reply (uint16 LE a+b+2i), every 100 ms
"""
from mobility_core import clamp

ARB = {"FR": 1, "FL": 2, "BR": 3, "BL": 4}
MSG = {"motor_data": 0, "sensor_data": 1, "heartbeat": 2, "sensor_check": 3,
       "heartbeat_reply": 6, "explicit_pwm": 7, "drive_pwm": 8, "limit_switch": 10}


def arbitration_id(node, msgtype):
    return ((node << 5) | msgtype) & 0x7FF


def decode_arbitration_id(arb_id):
    return (arb_id >> 5) & 0x3F, arb_id & 0x1F


def shape_duty(u, deadband=0.0, max_duty=1.0, zero_eps=1e-3):
    """u in [-1,1] -> duty in [-max_duty, max_duty] with deadband compensation:
    any non-zero command is lifted past the motor's static-friction duty."""
    if abs(u) < zero_eps:
        return 0.0
    s = 1.0 if u > 0 else -1.0
    d = deadband + (1.0 - deadband) * min(1.0, abs(u))
    return s * clamp(d, 0.0, max_duty)


def duty_to_dir_pwm(d, pwm_max=127):
    """Signed duty in [-1, 1] -> (direction bool, pwm int 0..pwm_max).
    direction True = positive duty, the same convention as the elec mobility_node
    (_to_pwm_bytes: int(pwm_count > 0))."""
    n = int(round(clamp(d, -1.0, 1.0) * pwm_max))
    return n > 0, abs(n)


def field(msg, base, suffix):
    """MobilityData{FL..} fields carry the wheel suffix (explicit_mag_fl). Accept both
    the suffixed and the plain spelling, so an EncoderData-style message also works."""
    for name in (f"{base}_{suffix}", base, f"{base.replace('mag', 'magn')}_{suffix}"):
        v = getattr(msg, name, None)
        if v is not None:
            return v
    return None


def frame_has_data(*values):
    """True if any raw field is non-zero. mobility_can starts its value arrays at 0 and
    publishes them from startup, so an all-zero MobilityData before the first real one
    means "no CAN frame from this wheel yet" (can_adapter startup_guard, Q24)."""
    return any(v is not None and int(v) != 0 for v in values)


def counts_to_rad(counts, counts_per_rev, offset_counts=0.0):
    """Absolute or relative angle counts -> rad, wrapped to [-pi, pi)."""
    import math
    a = (float(counts) - float(offset_counts)) * 2.0 * math.pi / float(counts_per_rev)
    return (a + math.pi) % (2.0 * math.pi) - math.pi
