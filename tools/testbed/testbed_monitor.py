#!/usr/bin/env python3
"""ros_mobility TEST BED monitor (docs/TESTBED.md): live graphs of what the controller is
doing, and the text of the panel drawn inside Unity (/testbed/hud).

Graphs (last `--window` s of sim time; keys 1-4 pick the wheel shown in the detail panels):
  wheel speed   setpoint (dashed) vs measured, 4 wheels, + the ground speed under the
                picked wheel (slip detector reference, dotted)
  steering      setpoint (dashed) vs measured, 4 wheels (deg)
  drive duty    the picked wheel's duty, with the CBF window (heat: shaded), the traction
                cap and the roll-away floor
  current       the picked wheel's drive and steering current: sensor vs model estimate,
                with each motor's continuous rating
  heat          all 8 motors (drive solid, steering dashed); 1 = continuous rating spent
  slip / tilt   slip ratio per wheel (left), Unity's true pitch and roll (right axis)

  ros2 run ... or: python3 tools/testbed/testbed_monitor.py [--window 20] [--no-plot]
"""
import argparse
import collections
import json
import math
import threading

import rclpy
from mobility_msgs.msg import WheelFeedback
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import String

W = ("fl", "fr", "bl", "br")
COL = {"fl": "tab:blue", "fr": "tab:orange", "bl": "tab:green", "br": "tab:red"}


class Monitor(Node):
    def __init__(self, window):
        super().__init__("testbed_monitor",
                         parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.window = window
        self.lock = threading.Lock()
        n = 4000
        self.d = collections.defaultdict(lambda: collections.deque(maxlen=n))
        self.stall, self.slip, self.lane = {}, {}, {}
        self.pitch = self.roll = self.speed = 0.0
        self.create_subscription(WheelFeedback, "/mobility/wheel_feedback", self.on_fb, 50)
        self.create_subscription(JointState, "/mobility/wheel_setpoints", self.on_sp, 50)
        self.create_subscription(JointState, "/mobility/effort_cmd", self.on_u, 50)
        self.create_subscription(String, "/mobility/stall", self.on_stall, 20)
        self.create_subscription(String, "/mobility/slip", self.on_slip, 20)
        self.create_subscription(String, "/testbed/status", self.on_status, 5)
        self.create_subscription(Odometry, "/odom", self.on_odom, 50)
        self.hud_pub = self.create_publisher(String, "/testbed/hud", 5)
        self.create_timer(0.25, self.publish_hud)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def add(self, key, t, v):
        if v is not None and math.isfinite(v):
            self.d[key].append((t, v))

    def on_fb(self, m):
        t = self.now()
        with self.lock:
            for mod in m.modules:
                w = mod.wheel
                self.add(f"{w}_drive_vel", t, mod.drive_velocity)
                self.add(f"{w}_steer_pos", t, math.degrees(mod.steer_position)
                         if math.isfinite(mod.steer_position) else None)
                self.add(f"{w}_drive_isens", t, mod.drive_current)
                self.add(f"{w}_steer_isens", t, mod.steer_current)

    def on_sp(self, m):
        t = self.now()
        with self.lock:
            for i, n in enumerate(m.name):
                w, kind = n.split("_")
                if kind == "steer" and i < len(m.position):
                    self.add(f"{w}_steer_sp", t, math.degrees(m.position[i]))
                if kind == "drive" and i < len(m.velocity):
                    self.add(f"{w}_drive_sp", t, m.velocity[i])

    def on_u(self, m):
        t = self.now()
        with self.lock:
            for i, n in enumerate(m.name):
                if i < len(m.effort):
                    self.add(f"{n}_u", t, m.effort[i])

    def on_stall(self, m):
        t = self.now()
        try:
            o = json.loads(m.data)
        except ValueError:
            return
        with self.lock:
            self.stall = o
            for j, s in o.get("joints", {}).items():
                self.add(f"{j}_heat", t, s.get("heat"))
                self.add(f"{j}_iest", t, abs(s["i_est"]) if s.get("i_est") is not None else None)
                self.add(f"{j}_iuse", t, abs(s.get("current", 0.0)))
                self.add(f"{j}_lo", t, s.get("lo"))
                self.add(f"{j}_hi", t, s.get("hi"))
                self.add(f"{j}_ut", t, s.get("u_t"))
                self.add(f"{j}_ur", t, s.get("u_r"))

    def on_slip(self, m):
        t = self.now()
        try:
            o = json.loads(m.data)
        except ValueError:
            return
        with self.lock:
            self.slip = o
            for w, r in o.get("ratio", {}).items():
                self.add(f"{w}_slip", t, max(-2.0, min(2.0, r)))
            for w, g in o.get("ground", {}).items():
                self.add(f"{w}_ground", t, g / 0.14985)

    def on_status(self, m):
        try:
            self.lane = json.loads(m.data)
        except ValueError:
            pass

    def on_odom(self, m):
        q = m.pose.pose.orientation
        sinp = 2 * (q.w * q.y - q.z * q.x)
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, sinp))))
        roll = math.degrees(math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x ** 2 + q.y ** 2)))
        v = m.twist.twist.linear
        t = self.now()
        with self.lock:
            self.pitch, self.roll, self.speed = pitch, roll, math.hypot(v.x, v.y)
            self.add("pitch", t, pitch)
            self.add("roll", t, roll)

    # -- the panel in Unity --------------------------------------------------------------
    def publish_hud(self):
        with self.lock:
            st, sl = dict(self.stall), dict(self.slip)
        lines = []
        joints = st.get("joints", {})
        if not joints:
            lines.append("CBF filter: no /mobility/stall yet (stall.enabled, method cbf?)")
        else:
            lines.append("<b>motor    state      current (A)        heat   window / limits</b>")
            for w in W:
                for kind in ("drive", "steer"):
                    j = f"{w}_{kind}"
                    s = joints.get(j)
                    if not s:
                        continue
                    flag = []
                    if s.get("traction"):
                        flag.append("<color=orange>TRACTION</color>")
                    if s.get("slip_hold"):
                        flag.append("<color=red>SLIDING</color>")
                    if s.get("mismatch"):
                        flag.append("<color=yellow>SENSOR?</color>")
                    state = s.get("state", "?")
                    col = "white" if state == "ok" else "red"
                    heat = s.get("heat", 0.0)
                    hcol = "white" if heat < 0.8 else "yellow" if heat < 1.0 else "red"
                    lim = f"[{s.get('lo', -1):+.2f}, {s.get('hi', 1):+.2f}]"
                    if s.get("u_t") is not None:
                        lim += f" cap {s['u_t']:+.2f}"
                    lines.append(
                        f"{j:9s} <color={col}>{state:9s}</color> "
                        f"{abs(s.get('current', 0)):5.1f} {s.get('src', '?')[:6]:6s} "
                        f"(model {abs(s.get('i_est', 0)):4.1f})  <color={hcol}>{heat:5.2f}</color>  "
                        f"{lim} {' '.join(flag)}")
        a = st.get("overload")
        if a:
            lines.append(f"<color=red><b>ALARM {a.get('kind')}: {a.get('state')}</b> "
                         f"{a.get('reason', '')[:90]}</color>")
        if sl:
            wf = sl.get("wheel", {})
            slipping = [w for w in W if wf.get(w)]
            lines.append("")
            lines.append("<b>slip detector</b>  "
                         + ("<color=orange>slipping: " + ", ".join(slipping) + "</color>"
                            if slipping else "all wheels gripping")
                         + ("  <color=orange>vehicle slip</color>" if sl.get("vehicle") else "")
                         + ("  <color=red>STUCK</color>" if sl.get("stuck") else ""))
            r = sl.get("ratio", {})
            lines.append("slip ratio  " + "  ".join(f"{w} {r.get(w, 0):+.2f}" for w in W))
        ev = st.get("events", [])
        if ev:
            lines.append("")
            lines.append("<b>recent controller events</b>")
            lines += [e[:110] for e in ev[-6:]]
        self.hud_pub.publish(String(data="\n".join(lines)))

    def series(self, key, t0):
        with self.lock:
            pts = [p for p in self.d.get(key, ()) if p[0] >= t0]
        return [p[0] - t0 for p in pts], [p[1] for p in pts]


def plot(mon):
    import matplotlib
    matplotlib.use("Qt5Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    fig, ax = plt.subplots(3, 2, figsize=(13, 9), sharex=True)
    fig.canvas.manager.set_window_title("ros_mobility test bed: live controller state")
    pick = {"w": "fl"}

    def on_key(ev):
        if ev.key in ("1", "2", "3", "4"):
            pick["w"] = W[int(ev.key) - 1]
    fig.canvas.mpl_connect("key_press_event", on_key)

    def draw(_):
        t1 = mon.now()
        t0 = t1 - mon.window
        w = pick["w"]
        for a in ax.flat:
            a.cla()
            a.grid(alpha=0.3)
        a = ax[0, 0]
        for x in W:
            a.plot(*mon.series(f"{x}_drive_sp", t0), "--", color=COL[x], lw=1)
            a.plot(*mon.series(f"{x}_drive_vel", t0), color=COL[x], lw=1.2, label=x)
        a.plot(*mon.series(f"{w}_ground", t0), ":", color="k", lw=1.5, label=f"ground under {w}")
        a.set_ylabel("wheel speed (rad/s)")
        a.legend(loc="upper left", fontsize=7, ncol=5)
        a = ax[0, 1]
        for x in W:
            a.plot(*mon.series(f"{x}_steer_sp", t0), "--", color=COL[x], lw=1)
            a.plot(*mon.series(f"{x}_steer_pos", t0), color=COL[x], lw=1.2)
        a.set_ylabel("steering (deg)")
        a = ax[1, 0]
        tl, lo = mon.series(f"{w}_drive_lo", t0)
        th, hi = mon.series(f"{w}_drive_hi", t0)
        n = min(len(tl), len(th))
        if n:
            a.fill_between(tl[:n], lo[:n], hi[:n], color="tab:green", alpha=0.12,
                           label="allowed (heat window)")
        a.plot(*mon.series(f"{w}_drive_ut", t0), color="tab:orange", lw=1.2, label="traction cap")
        a.plot(*mon.series(f"{w}_drive_ur", t0), color="tab:purple", lw=1.2, label="roll-away floor")
        a.plot(*mon.series(f"{w}_drive_u", t0), color="k", lw=1.2, label=f"{w} duty sent")
        a.set_ylim(-1.05, 1.05)
        a.set_ylabel(f"{w} drive duty")
        a.legend(loc="upper left", fontsize=7, ncol=2)
        a = ax[1, 1]
        for kind, c in (("drive", "tab:blue"), ("steer", "tab:red")):
            a.plot(*mon.series(f"{w}_{kind}_isens", t0), color=c, lw=0.6, alpha=0.5,
                   label=f"{kind} sensor (raw)")
            a.plot(*mon.series(f"{w}_{kind}_iuse", t0), color=c, lw=1.5, label=f"{kind} used")
            a.plot(*mon.series(f"{w}_{kind}_iest", t0), "--", color=c, lw=1,
                   label=f"{kind} model")
        a.axhline(10.0, color="tab:blue", ls=":", lw=1)
        a.axhline(2.5, color="tab:red", ls=":", lw=1)
        a.set_ylabel(f"{w} current (A); dotted = ratings")
        a.legend(loc="upper left", fontsize=7, ncol=3)
        a = ax[2, 0]
        for x in W:
            a.plot(*mon.series(f"{x}_drive_heat", t0), color=COL[x], lw=1.2, label=f"{x} drive")
            a.plot(*mon.series(f"{x}_steer_heat", t0), "--", color=COL[x], lw=1)
        a.axhline(1.0, color="r", lw=1)
        a.set_ylabel("heat (1 = rating spent)")
        a.set_xlabel(f"last {mon.window:g} s (sim time)")
        a.legend(loc="upper left", fontsize=7, ncol=4)
        a = ax[2, 1]
        for x in W:
            a.plot(*mon.series(f"{x}_slip", t0), color=COL[x], lw=1.2, label=f"{x} slip")
        a.set_ylim(-1.0, 2.0)
        a.set_ylabel("slip ratio")
        b = a.twinx()
        b.plot(*mon.series("pitch", t0), color="k", lw=1, label="pitch")
        b.plot(*mon.series("roll", t0), color="gray", lw=1, label="roll")
        b.set_ylabel("pitch / roll (deg, Unity truth)")
        a.legend(loc="upper left", fontsize=7, ncol=4)
        b.legend(loc="upper right", fontsize=7)
        a.set_xlabel("keys 1-4: wheel shown in the duty / current panels")
        lane = mon.lane.get("lane", "?")
        fig.suptitle(f"lane {lane}: {mon.lane.get('title', '')}   (wheel {w})", fontsize=11)
        return []

    mon.anim = FuncAnimation(fig, draw, interval=400, cache_frame_data=False)  # keep a ref
    plt.tight_layout()
    plt.show()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--window", type=float, default=20.0)
    ap.add_argument("--no-plot", action="store_true", help="only feed the Unity panel")
    a = ap.parse_args()
    rclpy.init()
    mon = Monitor(a.window)
    th = threading.Thread(target=rclpy.spin, args=(mon,), daemon=True)
    th.start()
    try:
        if a.no_plot:
            th.join()
        else:
            plot(mon)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
