#!/usr/bin/env python3
"""ros_mobility TEST BED console (docs/TESTBED.md): pick a test case, the rover is moved
to its lane in Unity and the scripted drive runs while you watch Unity and the graphs;
or take a lane and drive yourself with the key window.

  python3 tools/testbed/testbed_console.py            (run_testbed.sh starts it)
"""
import json
import os
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

HERE = os.path.dirname(os.path.abspath(__file__))

# (lane, scripted_drive sequence, what it shows / what to watch)
CASES = [
    ("flat", "default", "Normal driving (ackermann, crab, explicit): tracking in spec, NO "
     "reports from the safety filter. Watch: heat stays low, windows never bind."),
    ("flat", "hold", "Parked steering with the self-locking worm: the steering motors rest "
     "at ~0 duty, no hunting. Watch: steering duty ~0 while parked."),
    ("ramp15", "slope", "15 deg ramp: the slope term holds the rover parked on the slope. "
     "Watch: drive current rises on the climb, heat stays well under 1."),
    ("ramp25", "slope", "25 deg ramp: hill start and parked hold on 25 deg. Watch: currents "
     "near the rating, roll-away floor (purple) when the PID would let it roll."),
    ("ramp25", "slope_crab", "Crabbing on the 25 deg ramp. Watch: steering current vs its "
     "2.5 A rating, steering heat."),
    ("side15", "slope_side", "Crab across a 15 deg side slope, park on it. Watch: roll angle, "
     "steering holds (worm), downhill wheels' current."),
    ("side25", "slope_side", "Crab across a 25 deg side slope (failed with placeholder "
     "ratings before). Watch: heat, reports, roll."),
    ("slip15", "slope", "15 deg ramp with an icy patch: wheels spin, the rover slides. "
     "Watch: slip flags, traction cap (orange) cutting the spin, 'SLIDING' report."),
    ("sand", "sand", "Sand that digs in when the wheels spin, then a 12 deg sandy rise. "
     "Watch: traction cap, slip ratio kept small, the rover keeps moving."),
    ("ramp35", "slope", "35 deg climb, beyond what the motors can do: 'cannot progress' / "
     "overload reported, roll-away floor, no runaway."),
    ("curb03", "block", "0.3 m curb: the rover climbs it with a short push."),
    ("wall05", "block", "0.5 m step: may climb or stall: no damage either way. Watch heat."),
    ("wall10s", "block", "1 m slippery wall: the rover stalls against it. Watch: 'limited' "
     "report, heat window holding the current at the rating."),
    ("wall10g", "block", "1 m GRIPPY wall: the front climbs it. No tipping rule yet: the "
     "rover can flip (this is the case the tipping rule is for)."),
]


class Console(Node):
    def __init__(self):
        super().__init__("testbed_console")
        self.goto = self.create_publisher(String, "/testbed/goto", 5)
        self.lane = None
        self.create_subscription(String, "/testbed/status", self.on_status, 5)

    def on_status(self, m):
        try:
            self.lane = json.loads(m.data).get("lane")
        except ValueError:
            pass

    def move_to(self, lane, timeout=8.0):
        self.lane = None
        t0 = time.time()
        while time.time() - t0 < timeout:
            self.goto.publish(String(data=lane))
            end = time.time() + 0.5
            while time.time() < end:
                rclpy.spin_once(self, timeout_sec=0.05)
            if self.lane == lane:
                return True
        return False


def params_args():
    files = os.environ.get("TESTBED_PARAMS", "").split(":")
    out = []
    for f in filter(None, files):
        out += ["--params-file", f]
    return out


def run(cmd):
    print("$ " + " ".join(cmd))
    try:
        return subprocess.call(cmd)
    except KeyboardInterrupt:
        return 130


def main():
    rclpy.init()
    c = Console()
    while True:
        print("\n=== ros_mobility test bed ===")
        for i, (lane, seq, what) in enumerate(CASES, 1):
            print(f"{i:2d}. {lane:8s} {seq:11s} {what[:88]}")
        print(" d <lane>  drive yourself on a lane (key window)    g <lane>  just move there"
              "\n i <n>     what case n shows                          q  quit")
        try:
            s = input("> ").strip()
        except (EOFError, KeyboardInterrupt):
            break
        if not s:
            continue
        if s == "q":
            break
        parts = s.split()
        if parts[0] == "i" and len(parts) > 1 and parts[1].isdigit():
            lane, seq, what = CASES[int(parts[1]) - 1]
            print(f"\n{lane} / {seq}:\n  {what}")
            continue
        if parts[0] in ("d", "g") and len(parts) > 1:
            if not c.move_to(parts[1]):
                print("Unity did not confirm the move (is the test bed scene playing?)")
                continue
            if parts[0] == "d":
                print("Key window: W/S speed, A/D steer, mode keys as shown in the window. "
                      "Close it to come back here.")
                run(["ros2", "run", "mobility_ros", "teleop_key_window", "--ros-args"]
                    + params_args() + ["-p", "use_sim_time:=false"])
            continue
        if parts[0].isdigit() and 1 <= int(parts[0]) <= len(CASES):
            lane, seq, what = CASES[int(parts[0]) - 1]
            print(f"\n--> {lane} / {seq}: {what}")
            if not c.move_to(lane):
                print("Unity did not confirm the move (is the test bed scene playing?)")
                continue
            time.sleep(1.0)
            run(["ros2", "run", "mobility_ros", "scripted_drive", "--ros-args"] + params_args()
                + ["-p", f"sequence:={seq}", "-p", "use_sim_time:=true",
                   "-p", "start_delay:=1.0"])
            continue
        print("?")
    rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
