#!/usr/bin/env python3
"""Live check of /mobility/wheel_feedback against its /mobility/joint_states mirror.

Pairs the two messages by header stamp and checks that the controller's view of both is
identical (wheel_feedback_to_dicts vs joint_state_to_dicts). Also reports, per wheel, how
often each flag is set, seq gaps, and the age of sample_time vs header.stamp.

usage (with the stack running, workspace sourced):
  python3 tools/check_wheel_feedback.py [seconds=10]
Exit code 0 = every paired message matched and at least one pair was seen.
See mobility_bringup/docs/WHEEL_FEEDBACK.md.
"""
import collections
import sys
import time

import rclpy
from mobility_msgs.msg import WheelFeedback, WheelModuleState as M
from rclpy.node import Node
from sensor_msgs.msg import JointState

from mobility_ros import common as C

FLAGS = [("STEER_VALID", M.STEER_VALID), ("DRIVE_VALID", M.DRIVE_VALID),
         ("STEER_NEW", M.STEER_NEW), ("DRIVE_NEW", M.DRIVE_NEW),
         ("HEALTH_REPORTED", M.HEALTH_REPORTED), ("MAG_OK", M.MAG_OK), ("IMU_OK", M.IMU_OK),
         ("LIMIT_SWITCH", M.LIMIT_SWITCH)]
SOURCES = {0: "unknown", 1: "mock", 2: "gazebo", 3: "unity", 4: "real"}


def key(stamp):
    return (stamp.sec, stamp.nanosec)


class Checker(Node):
    def __init__(self):
        super().__init__("check_wheel_feedback")
        self.wf, self.js = {}, {}
        self.pairs = self.mismatch = 0
        self.n_wf = self.n_js = 0
        self.source = None
        self.flag_n = collections.defaultdict(collections.Counter)
        self.mods = collections.Counter()
        self.seq_last, self.seq_gaps = {}, collections.Counter()
        self.top_gaps = 0
        self.last_top = None
        self.age = collections.defaultdict(list)
        self.has = collections.defaultdict(collections.Counter)
        self.example = None
        self.create_subscription(WheelFeedback, C.WHEEL_FEEDBACK, self.on_wf, 100)
        self.create_subscription(JointState, C.JOINT_STATES, self.on_js, 100)

    def on_wf(self, msg):
        self.n_wf += 1
        self.source = msg.source
        if self.last_top is not None and msg.seq != self.last_top + 1:
            self.top_gaps += 1
        self.last_top = msg.seq
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        for m in msg.modules:
            self.mods[m.wheel] += 1
            for name, bit in FLAGS:
                if m.flags & bit:
                    self.flag_n[m.wheel][name] += 1
            prev = self.seq_last.get(m.wheel)
            if prev is not None and m.seq < prev:
                self.seq_gaps[m.wheel] += 1          # went backwards
            self.seq_last[m.wheel] = m.seq
            self.age[m.wheel].append(t - (m.sample_time.sec + m.sample_time.nanosec * 1e-9))
            for f in ("drive_position", "steer_position_variance", "steer_effort",
                      "steer_current"):
                if getattr(m, f) == getattr(m, f):    # not NaN
                    self.has[m.wheel][f] += 1
        if self.example is None and msg.modules:
            self.example = msg
        self.wf[key(msg.header.stamp)] = msg
        self.match(key(msg.header.stamp))

    def on_js(self, msg):
        self.n_js += 1
        self.js[key(msg.header.stamp)] = msg
        self.match(key(msg.header.stamp))

    def match(self, k):
        if k not in self.wf or k not in self.js:
            return
        wf, js = self.wf.pop(k), self.js.pop(k)
        p1, v1, n1 = C.wheel_feedback_to_dicts(wf)
        p2, v2, _ = C.joint_state_to_dicts(js)
        self.pairs += 1
        if (p1, v1, sorted(n1)) != (p2, v2, sorted(js.name)):
            self.mismatch += 1
            if self.mismatch <= 3:
                self.get_logger().error(f"MISMATCH at {k}: wf {p1} {v1} {n1} | js {p2} {v2} "
                                        f"{list(js.name)}")
        # forget stale halves (a stamp only one side ever had)
        for d in (self.wf, self.js):
            while len(d) > 200:
                d.pop(next(iter(d)))


def main():
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
    rclpy.init()
    n = Checker()
    t_end = time.monotonic() + secs
    while time.monotonic() < t_end:
        rclpy.spin_once(n, timeout_sec=0.05)
    print(f"source: {SOURCES.get(n.source, n.source)}; wheel_feedback {n.n_wf} msgs "
          f"({n.n_wf / secs:.1f}/s), joint_states {n.n_js} msgs; paired {n.pairs}, "
          f"mismatched {n.mismatch}; top-level seq gaps {n.top_gaps}")
    for w in sorted(n.mods):
        a = sorted(n.age[w])
        med = a[len(a) // 2] * 1e3 if a else float("nan")
        p95 = a[int(0.95 * (len(a) - 1))] * 1e3 if a else float("nan")
        flags = ", ".join(f"{k} {100 * v / n.mods[w]:.0f}%" for k, v in n.flag_n[w].items())
        has = ", ".join(f"{k} {100 * v / n.mods[w]:.0f}%" for k, v in n.has[w].items()) or "-"
        print(f"  {w}: {n.mods[w]} msgs, seq {n.seq_last.get(w)} (backwards {n.seq_gaps[w]}), "
              f"stamp - sample_time median {med:.1f} ms p95 {p95:.1f} ms\n"
              f"      flags: {flags}\n      non-NaN: {has}")
    if n.example is not None:
        m = n.example.modules[0]
        print(f"  example module: {m.wheel} steer {m.steer_position:+.4f} rad "
              f"{m.steer_velocity:+.3f} rad/s, drive {m.drive_position:+.3f} rad "
              f"{m.drive_velocity:+.3f} rad/s, var {m.steer_position_variance:.2e}, "
              f"effort {m.steer_effort:+.3f}/{m.drive_effort:+.3f}, flags {m.flags:#06x}")
    ok = n.pairs > 0 and n.mismatch == 0
    print("CHECK:", "OK" if ok else "FAIL")
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
