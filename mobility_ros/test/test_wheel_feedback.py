"""WheelFeedback helpers: the controller must see exactly what the JointState gave it."""
import math
import random

from builtin_interfaces.msg import Time
from mobility_msgs.msg import WheelFeedback, WheelModuleState as M

from mobility_ros import common as C

WHEELS = ("fl", "fr", "bl", "br")
NAN = float("nan")


def build(present, pos, vel):
    """Both messages the way AdapterBase.publish_feedback builds them."""
    mods = []
    for w in WHEELS:
        s, d = f"{w}_steer", f"{w}_drive"
        if s not in present and d not in present:
            continue
        flags = (M.STEER_VALID if s in present else 0) | (M.DRIVE_VALID if d in present else 0)
        mods.append(dict(wheel=w, flags=flags,
                         steer_position=pos.get(s, NAN) if s in present else NAN,
                         steer_velocity=vel.get(s, NAN) if s in present else NAN,
                         drive_velocity=vel.get(d, NAN) if d in present else NAN))
    stamp = Time(sec=12, nanosec=345)
    wf = C.make_wheel_feedback(stamp, WheelFeedback.SOURCE_MOCK, 7, mods)
    js = C.make_joint_state(stamp, present, position=[pos.get(j, NAN) for j in present],
                            velocity=[vel.get(j, NAN) for j in present])
    return wf, js


def test_same_view_as_joint_state_randomised():
    rng = random.Random(3)
    joints = [f"{w}_{k}" for k in ("steer", "drive") for w in WHEELS]
    for _ in range(300):
        present = [j for j in joints if rng.random() < 0.8]
        pos = {j: rng.uniform(-3, 3) for j in joints if j.endswith("steer") and rng.random() < .9}
        vel = {j: (NAN if rng.random() < .1 else rng.uniform(-9, 9)) for j in joints
               if rng.random() < .9}
        wf, js = build(present, pos, vel)
        p1, v1, n1 = C.wheel_feedback_to_dicts(wf)
        p2, v2, _ = C.joint_state_to_dicts(js)
        assert p1 == p2 and v1 == v2
        assert sorted(n1) == sorted(js.name)


def test_defaults_and_header():
    stamp = Time(sec=1, nanosec=2)
    wf = C.make_wheel_feedback(stamp, WheelFeedback.SOURCE_REAL, 2 ** 32 + 5,
                               [dict(wheel="fl", flags=M.STEER_VALID, steer_position=0.1)])
    assert wf.header.frame_id == "base_link" and wf.header.stamp == stamp
    assert wf.source == WheelFeedback.SOURCE_REAL and wf.seq == 5          # wraps
    m = wf.modules[0]
    assert m.sample_time == stamp and m.seq == 0
    assert math.isnan(m.drive_velocity) and math.isnan(m.steer_current)
    assert math.isclose(m.steer_position, 0.1)


def test_invalid_joint_is_absent_even_with_a_value():
    wf = C.make_wheel_feedback(Time(), 0, 0, [dict(wheel="fl", flags=M.DRIVE_VALID,
                                                   steer_position=0.3, drive_velocity=2.0)])
    pos, vel, present = C.wheel_feedback_to_dicts(wf)
    assert pos == {} and vel == {"fl_drive": 2.0} and present == ["fl_drive"]
