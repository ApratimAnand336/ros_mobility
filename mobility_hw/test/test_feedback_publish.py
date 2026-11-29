"""AdapterBase.publish_feedback: WheelFeedback and its JointState mirror carry the same
data and stamp; flags, seq, extras and sample_time are filled as documented."""
import math

import pytest
import rclpy
from mobility_msgs.msg import WheelModuleState as M

from mobility_hw.base import AdapterBase
from mobility_ros import common as C


class Sink:
    def __init__(self):
        self.msgs = []

    def publish(self, m):
        self.msgs.append(m)


class Health(AdapterBase):
    def module_health(self, wheel):
        return (wheel != "fr", True, wheel == "bl")


@pytest.fixture(scope="module")
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def make(cls=AdapterBase):
    a = cls("test_adapter")
    a.wf_pub, a.js_pub = Sink(), Sink()
    return a


def test_mirror_matches_and_flags(ros):
    a = make()
    try:
        for i, j in enumerate(a.geo.joints):
            if j.endswith("steer"):
                a.pos[j] = 0.1 * i
            a.vel[j] = 1.0 + i
        a.drive_pos["fl_drive"] = 12.5
        a.var["fl_steer"] = 1e-4
        a.applied = {j: 0.2 for j in a.geo.joints}
        a.mark_new(["fl_steer", "fl_drive", "fr_drive"])
        a.mark_new(["fl_steer"])
        names = [j for j in a.geo.joints if j != "br_steer"]       # br_steer stale
        stamp = a.get_clock().now().to_msg()
        a.publish_feedback(stamp, names, a.pos, a.vel)
        wf, js = a.wf_pub.msgs[-1], a.js_pub.msgs[-1]
        assert wf.header.stamp == js.header.stamp == stamp
        p1, v1, n1 = C.wheel_feedback_to_dicts(wf)
        p2, v2, _ = C.joint_state_to_dicts(js)
        assert (p1, v1, sorted(n1)) == (p2, v2, sorted(js.name))
        m = {x.wheel: x for x in wf.modules}
        assert m["fl"].flags & M.STEER_NEW and m["fl"].flags & M.DRIVE_NEW
        assert m["fr"].flags & M.DRIVE_NEW and not m["fr"].flags & M.STEER_NEW
        assert not m["br"].flags & M.STEER_VALID and m["br"].flags & M.DRIVE_VALID
        assert math.isnan(m["br"].steer_position)
        assert m["fl"].seq == 2 and m["fr"].seq == 1 and m["bl"].seq == 0
        assert m["fl"].drive_position == 12.5 and math.isnan(m["fr"].drive_position)
        assert m["fl"].steer_position_variance == pytest.approx(1e-4)
        assert m["fl"].steer_effort == pytest.approx(0.2)
        assert not m["fl"].flags & M.HEALTH_REPORTED
        # NEW flags are consumed by the publish
        a.publish_feedback(stamp, names, a.pos, a.vel)
        assert all(not x.flags & (M.STEER_NEW | M.DRIVE_NEW) for x in a.wf_pub.msgs[-1].modules)
        assert a.wf_pub.msgs[-1].seq == wf.seq + 1
    finally:
        a.destroy_node()


def test_module_left_out_when_both_joints_stale_and_health(ros):
    a = make(Health)
    try:
        a.pos = {j: 0.0 for j in a.geo.steer_joints}
        a.vel = {j: 0.0 for j in a.geo.joints}
        names = [j for j in a.geo.joints if not j.startswith("fr_")]
        a.publish_feedback(a.get_clock().now().to_msg(), names, a.pos, a.vel)
        m = {x.wheel: x for x in a.wf_pub.msgs[-1].modules}
        assert "fr" not in m
        assert m["fl"].flags & M.HEALTH_REPORTED and m["fl"].flags & M.MAG_OK
        assert m["bl"].flags & M.LIMIT_SWITCH and not m["fl"].flags & M.LIMIT_SWITCH
    finally:
        a.destroy_node()


def test_sample_time_from_source_time(ros):
    a = make()
    try:
        a.pos, a.vel = {"fl_steer": 0.0}, {"fl_steer": 0.0, "fl_drive": 1.0}
        t0 = a.get_clock().now()
        a.src_time = {"fl_steer": t0, "fl_drive": t0 + rclpy.duration.Duration(seconds=0.01)}
        stamp = (t0 + rclpy.duration.Duration(seconds=0.05)).to_msg()
        a.publish_feedback(stamp, ["fl_steer", "fl_drive"], a.pos, a.vel)
        m = a.wf_pub.msgs[-1].modules[0]
        assert m.sample_time == a.src_time["fl_drive"].to_msg()      # the newest of the two
    finally:
        a.destroy_node()
