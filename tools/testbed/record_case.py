#!/usr/bin/env python3
"""ros_mobility TEST BED recorder: logs the controller's safety state, slip and Unity's
true pose at 10 Hz (JSON lines) and prints a summary when stopped (Ctrl-C / SIGINT):
per lane visited, max heat per motor, reports and events, time slipping, traction-limited
time, distance along the lane, max pitch / roll and whether the rover flipped.

  python3 tools/testbed/record_case.py --out run.jsonl
"""
import argparse
import json
import math
import signal

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String


class Rec(Node):
    def __init__(self, out):
        super().__init__("testbed_recorder",
                         parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.f = open(out, "w")
        self.stall, self.slip, self.lane = {}, {}, "?"
        self.pose = None
        self.lanes = {}
        self.create_subscription(String, "/mobility/stall", self.on_stall, 20)
        self.create_subscription(String, "/mobility/slip", self.on_slip, 20)
        self.create_subscription(String, "/testbed/status", self.on_status, 5)
        self.create_subscription(Odometry, "/odom", self.on_odom, 50)
        self.create_timer(0.1, self.tick)
        self.events_seen = set()

    def on_stall(self, m):
        try:
            self.stall = json.loads(m.data)
        except ValueError:
            pass

    def on_slip(self, m):
        try:
            self.slip = json.loads(m.data)
        except ValueError:
            pass

    def on_status(self, m):
        try:
            self.lane = json.loads(m.data).get("lane", "?")
        except ValueError:
            pass

    def on_odom(self, m):
        q = m.pose.pose.orientation
        p = m.pose.pose.position
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))))
        roll = math.degrees(math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x ** 2 + q.y ** 2)))
        v = m.twist.twist.linear
        self.pose = (p.x, p.y, pitch, roll, math.hypot(v.x, v.y))

    def tick(self):
        if self.pose is None:
            return
        t = self.get_clock().now().nanoseconds * 1e-9
        x, y, pitch, roll, sp = self.pose
        joints = self.stall.get("joints", {})
        L = self.lanes.setdefault(self.lane, dict(
            t0=t, t1=t, x0=(x, y), dist=0.0, pitch=0.0, roll=0.0, heat={}, states=set(),
            trac_t=0.0, slip_t=0.0, slide_t=0.0, alarm=None, events=[], flipped=False,
            mismatch=False))
        L["t1"] = t
        L["dist"] = max(L["dist"], math.hypot(x - L["x0"][0], y - L["x0"][1]))
        L["pitch"] = max(L["pitch"], abs(pitch))
        L["roll"] = max(L["roll"], abs(roll))
        L["flipped"] |= abs(pitch) > 70 or abs(roll) > 70
        for j, s in joints.items():
            L["heat"][j] = max(L["heat"].get(j, 0.0), s.get("heat", 0.0))
            if s.get("state", "ok") != "ok":
                L["states"].add(f"{j}:{s['state']}")
            L["mismatch"] |= bool(s.get("mismatch"))
        if any(s.get("traction") for s in joints.values()):
            L["trac_t"] += 0.1
        if any(s.get("slip_hold") for s in joints.values()):
            L["slide_t"] += 0.1
        if self.slip.get("any"):
            L["slip_t"] += 0.1
        if self.stall.get("overload") and L["alarm"] is None:
            a = self.stall["overload"]
            L["alarm"] = f"{a.get('kind')}/{a.get('state')}: {a.get('reason', '')[:80]}"
        for e in self.stall.get("events", []):
            if e not in self.events_seen:
                self.events_seen.add(e)
                L["events"].append(e)
        self.f.write(json.dumps(dict(t=round(t, 2), lane=self.lane, x=round(x, 3), y=round(y, 3),
                                     pitch=round(pitch, 2), roll=round(roll, 2),
                                     speed=round(sp, 3), stall=joints, slip=self.slip,
                                     alarm=self.stall.get("overload"))) + "\n")

    def summary(self):
        for lane, L in self.lanes.items():
            if lane == "?" and len(self.lanes) > 1:
                continue        # the moment before Unity moved the rover to its lane
            hd = {j: h for j, h in L["heat"].items() if j.endswith("drive")}
            hs = {j: h for j, h in L["heat"].items() if j.endswith("steer")}
            print(f"== lane {lane}: {L['t1'] - L['t0']:.0f} s, made {L['dist']:.2f} m, "
                  f"max pitch {L['pitch']:.1f} roll {L['roll']:.1f}"
                  + ("  ** FLIPPED **" if L["flipped"] else ""))
            print(f"   heat max: drive {max(hd.values(), default=0):.2f}, steering "
                  f"{max(hs.values(), default=0):.2f}; states seen: "
                  f"{', '.join(sorted(L['states'])) or 'all ok'}")
            print(f"   slip flagged {L['slip_t']:.1f} s, traction limiting {L['trac_t']:.1f} s, "
                  f"sliding back {L['slide_t']:.1f} s, sensor/model mismatch "
                  f"{'YES' if L['mismatch'] else 'no'}")
            if L["alarm"]:
                print(f"   alarm: {L['alarm']}")
            for e in L["events"][-8:]:
                print(f"   event {e}")
        self.f.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    r = Rec(a.out)
    stop = {"v": False}
    signal.signal(signal.SIGINT, lambda *_: stop.update(v=True))
    signal.signal(signal.SIGTERM, lambda *_: stop.update(v=True))
    while rclpy.ok() and not stop["v"]:
        rclpy.spin_once(r, timeout_sec=0.1)
    r.summary()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
