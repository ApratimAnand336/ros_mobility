#!/usr/bin/python3
"""Unity domain (via ROS-TCP-Endpoint). Contract: mobility_bringup/docs/UNITY_BRIDGE.md.

Unity side: MobilityBridge.cs (~/ROS_unity/unity/Assets/Scripts/CoupledDiff), which
auto-attaches to the rover at Play and drives it only while this adapter's command stream
is fresh; otherwise Unity's keyboard controls run as before.

Feedback: /unity/joint_states (JointState, canonical names fl_steer.., rad and rad/s,
  already in the ROS sign convention) -> canonical via the joints.* map (all +1).
Actuation: /unity/effort_cmd (Float64MultiArray, [steer x4, drive x4] in command_order)
  output_mode: torque     -> N*m from the DC motor model (Unity applies it as joint torque)
               normalized -> raw u in [-1, 1]; MobilityBridge applies the motor model (default)

lockstep: true (launch: unity_control:=effort lockstep:=true). Unity no longer runs
physics on its own clock: it publishes a state, then waits. For every state this node
  1. publishes /clock = the state's stamp (Unity physics time; the other nodes run with
     use_sim_time, so ROS time *is* Unity time),
  2. passes it through the link emulator (mobility_core.link_emulator, params link.*):
     samples at link.fb_rate, delays/drops them, and publishes the ones that "arrive" on
     /mobility/joint_states, stamped with their arrival time,
  3. waits for wheel_controller (sync_to_feedback) to answer each of them (its
     effort_cmd carries the same stamp), queues the commands through the emulator's
     command delay,
  4. replies on /unity/step_cmd (Float64MultiArray [t_state, duration, steer x4, drive x4]):
     "from the state at t_state, apply this u for duration s, then report again".
The duration runs to the next emulator event (sample, arrival, command), at most max_step.
Emulated motor current sensor (lockstep only, current_sim.enabled, default off): every
link sample also carries each motor's current as the boards would measure it,
  i = (u V - ke G w) / R   with the PLANT's motor numbers (steer_motor / drive_motor here,
  which must match MobilityBridge's), the duty the driver applied and the true joint speed,
then (1 + scale_err) i + offset_err + N(0, noise), rounded to quant. It goes out in
WheelFeedback like the real rover's sensor, so the controller can be given a deliberately
different motor model and still see the true current. docs/DYNAMIC_PID.md section 11.
With every link.* at 0 the link is exactly zero: frame rate and ROS-TCP timing no longer
reach the loop at all, only the emulated link does.
"""
import math
import random
import time

from builtin_interfaces.msg import Time
from mobility_msgs.msg import WheelFeedback
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Float64MultiArray

from mobility_core import motor_torque
from mobility_core.link_emulator import LinkConfig, LinkEmulator

from sensor_msgs.msg import JointState as JointState_

from mobility_ros import common as C

from .base import AdapterBase
from .sim_motor import DRIVE_DEFAULT, STEER_DEFAULT, motor_params


def _time_msg(t):
    sec = int(math.floor(t))
    return Time(sec=sec, nanosec=min(999999999, int(round((t - sec) * 1e9))))


class UnityAdapter(AdapterBase):
    FEEDBACK_SOURCE = WheelFeedback.SOURCE_UNITY

    def __init__(self):
        super().__init__("unity_adapter", default_rate=100.0)
        self.steer_motor = motor_params(self, "steer_motor", STEER_DEFAULT)
        self.drive_motor = motor_params(self, "drive_motor", DRIVE_DEFAULT)
        self.order = list(C.param(self, "command_order", list(self.geo.names)))
        self.mode = C.param(self, "output_mode", "torque")
        # False in unity_control:=setpoint: the loops run in Unity, nothing to send.
        self.publish_effort = bool(C.param(self, "publish_effort", True))
        self.pub = self.create_publisher(
            Float64MultiArray, C.param(self, "effort_topic", "/unity/effort_cmd"), 10)
        self._link_up = False
        self.lockstep = bool(C.param(self, "lockstep", False))
        if self.lockstep:
            self._init_lockstep()
            self.create_timer(1.0, self._report_link)
            return
        self.start_joint_state_ingest()
        self.create_timer(1.0 / self.rate, self.step)
        self.get_logger().info(f"unity adapter up (output_mode={self.mode}); waiting for "
                               f"the MobilityBridge on {self.maps['fl_steer'].topic}")

    def _out(self, joint, u, motor):
        if self.mode == "normalized":
            val = u
        else:
            val = motor_torque(motor, u, self.vel.get(joint, 0.0))
        return self.maps[joint].cmd_sign * val

    def step(self):
        self.publish_joint_states()
        self._report_link()
        if not self.publish_effort:
            return
        u = self.current_effort()
        self.applied = dict(u)
        steer = [self._out(f"{w}_steer", u[f"{w}_steer"], self.steer_motor) for w in self.order]
        drive = [self._out(f"{w}_drive", u[f"{w}_drive"], self.drive_motor) for w in self.order]
        self.pub.publish(Float64MultiArray(data=steer + drive))

    def _report_link(self):
        """Say plainly whether Unity is talking to us, so a silent Unity is never a mystery."""
        alive = any(self._fresh(j, self.get_clock().now()) for j in self.src_time) \
            if self.src_time else False
        if alive != self._link_up:
            self._link_up = alive
            if alive:
                self.get_logger().info("Unity MobilityBridge connected: joint states arriving, "
                                       "ROS now drives the rover (F8 in Unity = keyboard only)")
            else:
                self.get_logger().warn("Unity joint states stopped")
        if not alive:
            self.get_logger().warn(
                "no /unity/joint_states from Unity: press Play in Unity, check the ROS HUD "
                "(top-left of the Game view) is green, and that Unity's ROS Settings point at "
                "127.0.0.1:10000. Until then Unity uses its own keyboard controls.",
                throttle_duration_sec=5.0)

    # -- lockstep ---------------------------------------------------------------------
    def _init_lockstep(self):
        if self.mode != "normalized":
            raise RuntimeError("lockstep needs output_mode: normalized")
        link = {k: v.value for k, v in self.get_parameters_by_prefix("link").items()}
        self.link_cfg = LinkConfig.from_dict(link)
        # Unity's physics step (RoverSolverSettings: 200 Hz); events within half a step of
        # a state count as at that state.
        self.physics_dt = float(C.param(self, "physics_dt", 0.005))
        self.emu = LinkEmulator(self.link_cfg, self.geo.steer_joints, self.geo.drive_joints,
                                tol=0.5 * self.physics_dt)
        self.max_step = float(C.param(self, "max_step", 0.01))
        cs = {k: v.value for k, v in self.get_parameters_by_prefix("current_sim").items()}
        self.cur_sim = bool(cs.get("enabled", False))
        self.cur_noise = float(cs.get("noise", 1.0))
        self.cur_off_err = float(cs.get("offset_err", 0.0))
        self.cur_scale_err = float(cs.get("scale_err", 0.0))
        self.cur_quant = float(cs.get("quant", 0.05))
        self.cur_rng = random.Random(int(cs.get("seed", 7)))
        self.cur_at = {}                 # sample time -> {joint: A}
        if self.cur_sim:
            self.get_logger().info(
                f"emulated current sensor: noise {self.cur_noise:g} A, offset error "
                f"{self.cur_off_err:g} A, scale error {self.cur_scale_err:+g}, quant "
                f"{self.cur_quant:g} A; plant steer {self.steer_motor}, drive {self.drive_motor}")
        self.reply_timeout = float(C.param(self, "reply_timeout", 0.2))     # wall s
        self.step_pub = self.create_publisher(
            Float64MultiArray, C.param(self, "step_topic", "/unity/step_cmd"), 10)
        self.clock_pub = self.create_publisher(Clock, "/clock", 10)
        topic = self.maps["fl_steer"].topic
        self.create_subscription(JointState_, topic, self._on_unity_state, 50)
        self.t_cur = None                # stamp of the state being answered
        self.pending = 0                 # controller answers still expected for t_cur
        self.wait_start = 0.0
        self.replied_t, self.reply_msg = None, None
        self.last_cmd_t = -math.inf
        self.ctl_alive, self.misses = True, 0
        self.sent_stamps = []            # recent feedback stamps (to recognise answers)
        self.st = dict(states=0, wait=0.0, t0_wall=time.monotonic(), t0_sim=None, timeouts=0)
        self.create_timer(0.02, self._check_timeout)
        self.create_timer(5.0, self._report_lockstep)
        c = self.link_cfg
        self.get_logger().info(
            f"LOCKSTEP: Unity steps only when answered; /clock = Unity physics time. Link: "
            f"{'ZERO' if c.is_zero() else 'emulated'} (fb {c.fb_rate:g} Hz +{c.fb_delay * 1e3:g}"
            f"..{(c.fb_delay + c.fb_jitter) * 1e3:g} ms, drop {c.fb_drop:g}; cmd "
            f"+{c.cmd_delay * 1e3:g}..{(c.cmd_delay + c.cmd_jitter) * 1e3:g} ms, drop "
            f"{c.cmd_drop:g}; quant {c.steer_quant:g} rad; drive vel {c.drive_vel_mode}; "
            f"noise {c.vel_noise:g})")

    def _on_unity_state(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t == 0.0:
            self.get_logger().error("lockstep needs stamped Unity joint states (update "
                                    "MobilityBridge.cs)", throttle_duration_sec=5.0)
            return
        if self.t_cur is not None and t <= self.t_cur + 1e-9:
            # A re-send (Unity got no answer in time) or a stale message.
            if self.replied_t is not None and abs(t - self.replied_t) < 1e-9:
                self.step_pub.publish(self.reply_msg)
            return
        if self.t_cur is None:
            self.get_logger().info(f"lockstep: first Unity state, t {t:.3f}")
        if self.pending:
            # A newer state while still waiting on the older one: Unity is not waiting
            # (not in lockstep yet, it streams freely), so the older answer is moot. Late
            # controller answers still count as commands.
            self.pending = 0
        self.t_cur = t
        self.st["states"] += 1
        if self.st["t0_sim"] is None:
            self.st["t0_sim"] = t
        self.clock_pub.publish(Clock(clock=msg.header.stamp))
        idx = {n: i for i, n in enumerate(msg.name)}
        pos, vel, dpos = {}, {}, {}
        wall = self.get_clock().now()
        for m in self.maps.values():
            i = idx.get(m.name)
            if i is None:
                continue
            if i < len(msg.velocity) and math.isfinite(msg.velocity[i]):
                vel[m.canonical] = m.rate_to_canonical(msg.velocity[i])
            if i < len(msg.position) and math.isfinite(msg.position[i]):
                if m.is_steer:
                    pos[m.canonical] = m.to_canonical(msg.position[i])
                else:
                    dpos[m.canonical] = m.rate_to_canonical(msg.position[i])
            self.src_time[m.canonical] = wall
        n0 = self.emu.stats["samples"]
        self.emu.on_state(t, pos, vel, dpos)
        if self.cur_sim and self.emu.stats["samples"] != n0:
            self.cur_at[round(t, 6)] = self._sensed_currents(t, vel)
            if len(self.cur_at) > 200:
                for k in sorted(self.cur_at)[:-100]:
                    del self.cur_at[k]
        stamp = msg.header.stamp
        for s in self.emu.due_feedback(t):
            names = [j for j in self.geo.joints if j in s.pos or j in s.vel]
            # stamp = arrival (the controller echoes it); sample_time = when the emulated
            # link sampled it, so the link delay is visible in the message.
            self.mark_new(names)
            cur = self.cur_at.pop(round(s.t_sample, 6), None) if self.cur_sim else None
            if cur:
                wall_now = self.get_clock().now()
                for j, a in cur.items():
                    self.set_current(j, a, wall_now)
            self.publish_feedback(stamp, names, s.pos, s.vel,
                                  sample_time=_time_msg(s.t_sample))
            self.pending += 1
        if self.pending:
            self.sent_stamps = (self.sent_stamps + [t])[-20:]
            if self.ctl_alive:
                self.wait_start = time.monotonic()
                return
            self.pending = 0
        self._reply()

    def _sensed_currents(self, t, vel):
        u = self.emu.applied(t)
        out = {}
        for j in self.geo.joints:
            if j not in vel:
                continue
            m = self.steer_motor if j.endswith("_steer") else self.drive_motor
            uj = max(-1.0, min(1.0, u.get(j, 0.0)))
            i = (uj * m.v_bus - m.ke * m.gear_ratio * vel[j]) / m.resistance
            i = (1.0 + self.cur_scale_err) * i + self.cur_off_err + \
                self.cur_rng.gauss(0.0, self.cur_noise)
            if self.cur_quant > 0.0:
                i = round(i / self.cur_quant) * self.cur_quant
            out[j] = i
        return out

    def _on_effort(self, msg):
        super()._on_effort(msg)
        if not self.lockstep or self.t_cur is None:
            return
        st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.emu.on_command(self.t_cur, {j: self.u[j] for j in self.geo.joints})
        self.last_cmd_t = self.t_cur
        if any(abs(st - x) < 1e-9 for x in self.sent_stamps):
            if not self.ctl_alive:
                self.get_logger().info("wheel_controller answering again: lockstep waits for it")
            self.ctl_alive, self.misses = True, 0
        if self.pending and abs(st - self.t_cur) < 1e-9:
            self.pending -= 1
            if self.pending == 0:
                self.st["wait"] += time.monotonic() - self.wait_start
                self._reply()

    def _check_timeout(self):
        if self.pending and time.monotonic() - self.wait_start > self.reply_timeout:
            self.pending = 0
            self.misses += 1
            self.st["timeouts"] += 1
            if self.misses >= 3 and self.ctl_alive:
                self.ctl_alive = False
                self.get_logger().warn(
                    "wheel_controller does not answer feedback (needs sync_to_feedback: "
                    "true and use_sim_time): stepping on without waiting for it")
            self._reply()

    def _reply(self):
        t = self.t_cur
        u = self.emu.applied(t)
        if t - self.last_cmd_t > self.effort_timeout:      # watchdog, on Unity's clock
            u = {j: 0.0 for j in u}
        nxt = self.emu.next_event(t)
        dur = min(self.max_step, nxt - t) if math.isfinite(nxt) else self.max_step
        dur = max(dur, self.physics_dt)
        steer = [u[f"{w}_steer"] * self.maps[f"{w}_steer"].cmd_sign for w in self.order]
        drive = [u[f"{w}_drive"] * self.maps[f"{w}_drive"].cmd_sign for w in self.order]
        self.reply_msg = Float64MultiArray(data=[t, dur] + steer + drive)
        self.replied_t = t
        self.step_pub.publish(self.reply_msg)

    def _report_lockstep(self):
        st = self.st
        if st["t0_sim"] is None or self.t_cur is None:
            self.get_logger().warn("lockstep: no Unity states yet (is MobilityBridge in "
                                   "effort mode and up to date?)", throttle_duration_sec=10.0)
            return
        wall = time.monotonic() - st["t0_wall"]
        sim = self.t_cur - st["t0_sim"]
        e = self.emu.stats
        self.get_logger().info(
            f"lockstep: t {self.t_cur:.3f}, {sim / max(wall, 1e-6):.2f}x real time, {st['states'] / max(wall, 1e-6):.0f} "
            f"exchanges/s, controller wait {1e3 * st['wait'] / max(st['states'], 1):.1f} ms/exchange, "
            f"timeouts {st['timeouts']}; link samples {e['samples']} (dropped {e['dropped_fb']}), "
            f"commands {e['commands']} (dropped {e['dropped_cmd']})")
        st.update(states=0, wait=0.0, t0_wall=time.monotonic(), t0_sim=self.t_cur, timeouts=0)

    def on_shutdown(self):
        if self.lockstep:
            if self.t_cur is not None:
                self.step_pub.publish(Float64MultiArray(
                    data=[self.t_cur, self.max_step] + [0.0] * (2 * len(self.order))))
            return
        if not self.publish_effort:
            return
        self.pub.publish(Float64MultiArray(data=[0.0] * (2 * len(self.order))))


def main():
    C.run(UnityAdapter)


if __name__ == "__main__":
    main()
