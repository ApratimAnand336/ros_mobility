#!/usr/bin/python3
"""Real rover adapter, speaking the elec subdivision's mobility interface (rover_elec_ros2_2027).

It replaces the elec team's `rover_mobility/mobility_node` (their kinematics + EKF + PID)
and talks to their `mobility_can` + `can_controller`, which own the CAN bus. See
elec_protocol.py for the full chain and docs/ELEC_INTERFACE.md for the reasoning.

Feedback (raw encoder counts -> canonical /mobility/joint_states):
  /encoder_data_{FL,FR,BL,BR}  can_interfaces/MobilityData{FL,..}
      explicit_mag_<w>   absolute steering angle, counts (steer.mag_counts_per_rev)
      explicit_quad_<w>  steering quadrature, counts (steer.quad_counts_per_rev)
      explicit_imu_<w>   steering rate, raw (steer.imu_scale -> rad/s)
      drive_quad_<w>     drive counter, free-running (drive.counter_bits, drive.ticks_per_rev)
  /sensor_check_<w>  Int8MultiArray [mag_ok, imu_ok]: a down sensor is left out of the EKF
  /ls_<w>            Int8MultiArray [switch, reserved]: logged, reserved for homing
  Steering: mag + quad + imu fused by SteerEstimator (the elec EKF, in rad).
  Drive: wheel speed from the counter over drive.velocity_window.

Actuation (u in [-1, 1] -> /drive_command, can_interfaces/DriveCommand):
  d = shape_duty(cmd_sign * u, deadband, max_duty); direction = d > 0; pwm = |d| * pwm_max
  arrays in command_order (mobility_can sends index i to node [FR, FL, BR, BL][i]).
  Zero commands on e-stop, controller silence (effort_timeout) and shutdown.

Motor current (current.*, base.py): if the feedback message carries the boards' current
readings (fields current.steer_field / current.drive_field, default steer_current /
drive_current, raw counts, as the C++ wheel_sensor_node's WheelEncoders does), they are
converted with joints.<j>.current_scale / current_offset (or current.scale / offset) and
published in WheelFeedback. A message type without those fields: no current (NaN).

Startup guard (startup_guard, default true): mobility_can publishes all-zero values before
any wheel MCU has answered, so a wheel's data is ignored until its first message with a
non-zero raw field (docs/WHEEL_FEEDBACK.md §8). Until then that wheel is not published and
the controller stays in feedback_stale. Disable with startup_guard:=false.

Feedback out: /mobility/wheel_feedback (with EKF variance, unwrapped drive angle, applied
u, mag/imu health and the limit switch) + the /mobility/joint_states mirror.

Steering zero calibration (wheels straight, then):
  ros2 param set /can_adapter zero_steer all      # or fl / fr / bl / br
  The new offsets are logged; copy them into real.yaml (wheels.<w>.mag_offset / quad_offset).

backend: elec (needs can_interfaces built from rover_elec_ros2_2027 and sourced)
         dryrun (no can_interfaces: logs the commands, no feedback; the controller stays
                 in feedback_stale)
"""
import math

from rcl_interfaces.msg import SetParametersResult
from mobility_msgs.msg import WheelFeedback
from std_msgs.msg import Bool, Int8MultiArray

from mobility_core.estimators import SteerEstimator, TickVelocity
from mobility_ros import common as C

from .base import AdapterBase
from .elec_protocol import counts_to_rad, duty_to_dir_pwm, field, frame_has_data, shape_duty

WHEELS = ("fl", "fr", "bl", "br")


class CanAdapter(AdapterBase):
    FEEDBACK_SOURCE = WheelFeedback.SOURCE_REAL

    def __init__(self):
        super().__init__("can_adapter", default_rate=100.0)
        p = lambda n, d: C.param(self, n, d)  # noqa: E731
        self.backend = p("backend", "elec")
        self.order = [w.lower() for w in p("command_order", ["fr", "fl", "br", "bl"])]
        if sorted(self.order) != sorted(WHEELS):
            raise ValueError(f"command_order must list fl, fr, bl, br once each, got {self.order}")
        self.pwm_max = int(p("pwm_max", 127))
        self.max_duty = float(p("max_duty", 0.9))
        self.deadband = {j: float(p(f"joints.{j}.deadband", p("deadband", 0.05)))
                         for j in self.geo.joints}
        # steering sensors
        self.mag_cpr = float(p("steer.mag_counts_per_rev", 256.0))
        self.quad_cpr = float(p("steer.quad_counts_per_rev", 256.0))
        self.imu_scale = float(p("steer.imu_scale", 2.0 * math.pi / 256.0))
        self.use = (bool(p("steer.use_mag", True)), bool(p("steer.use_quad", True)),
                    bool(p("steer.use_imu", True)))
        ekf = dict(t_motor=p("steer.t_motor", 0.15), q_diag=list(p("steer.q_diag", [0.001, 0.01])),
                   r_diag=list(p("steer.r_diag", [0.05, 0.02, 0.01])))
        # drive sensor
        self.ticks_per_rev = float(p("drive.ticks_per_rev", 1024.0))
        bits = int(p("drive.counter_bits", 16))
        window = float(p("drive.velocity_window", 0.1))
        # per-wheel calibration (counts)
        self.mag_off = {w: float(p(f"wheels.{w}.mag_offset", 0.0)) for w in WHEELS}
        self.quad_off = {w: float(p(f"wheels.{w}.quad_offset", 0.0)) for w in WHEELS}

        self.est = {w: SteerEstimator(**ekf) for w in WHEELS}
        self.vel_est = {w: TickVelocity(bits, window, max_age=self.source_timeout) for w in WHEELS}
        self.z = {w: None for w in WHEELS}             # newest (mag, quad, imu) rad, rad/s
        self.raw = {w: None for w in WHEELS}           # newest raw (mag, quad) counts
        self.health = {w: [1, 1] for w in WHEELS}      # [mag_ok, imu_ok]
        self.limit = {w: 0 for w in WHEELS}
        self.pending_zero = set()
        self.startup_guard = bool(p("startup_guard", True))
        self.seen = set()                              # wheels that sent a non-zero frame
        self.zero_frames = {w: 0 for w in WHEELS}
        self.last_step = None
        self.estop = False
        self.cur_fields = (p("current.steer_field", "steer_current"),
                           p("current.drive_field", "drive_current"))

        self.create_subscription(Bool, C.ESTOP, self._on_estop, C.STATE_SUB)
        self.zero_param = p("zero_steer", "")
        self.add_on_set_parameters_callback(self._on_params)
        self.DriveCommand = None
        if self.backend == "elec":
            self._connect_elec(p)
        elif self.backend == "dryrun":
            self.get_logger().warn("backend = dryrun: commands are only logged, no feedback")
        else:
            raise ValueError(f"backend must be elec or dryrun, got {self.backend!r}")
        self.create_timer(1.0 / self.rate, self.step)

    # -- wiring --------------------------------------------------------------
    def _connect_elec(self, p):
        try:
            import can_interfaces.msg as cim
        except ImportError as e:
            raise RuntimeError(
                "can_interfaces not found. Build it from rover_elec_ros2_2027 (src/can_interfaces) "
                "and source that workspace, or set can_adapter backend:=dryrun") from e
        self.DriveCommand = cim.DriveCommand
        cmd_topic = p("command_topic", "/drive_command")
        self.cmd_pub = self.create_publisher(self.DriveCommand, cmd_topic, 10)
        fb_topic = p("feedback_topic", "/encoder_data_{W}")
        fb_type = p("feedback_type", "MobilityData{W}")
        sc_topic = p("sensor_check_topic", "/sensor_check_{w}")
        ls_topic = p("limit_switch_topic", "/ls_{w}")
        subs = []
        for w in WHEELS:
            fmt = dict(W=w.upper(), w=w)
            typ = getattr(cim, fb_type.format(**fmt), None)
            if typ is None:
                raise RuntimeError(f"can_interfaces has no message {fb_type.format(**fmt)}")
            t = fb_topic.format(**fmt)
            self.create_subscription(typ, t, lambda m, w=w: self._on_encoder(w, m), 10)
            subs.append(t)
            if sc_topic:
                self.create_subscription(Int8MultiArray, sc_topic.format(**fmt),
                                         lambda m, w=w: self._on_health(w, m), 10)
            if ls_topic:
                self.create_subscription(Int8MultiArray, ls_topic.format(**fmt),
                                         lambda m, w=w: self._on_limit(w, m), 10)
        self.get_logger().info(f"elec interface: commands -> {cmd_topic} (order {self.order}), "
                               f"feedback <- {subs}")

    # -- feedback ------------------------------------------------------------
    def _on_encoder(self, w, msg):
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        mag, quad = field(msg, "explicit_mag", w), field(msg, "explicit_quad", w)
        imu, dq = field(msg, "explicit_imu", w), field(msg, "drive_quad", w)
        if self.startup_guard and w not in self.seen:
            if not frame_has_data(mag, quad, imu, dq):
                self.zero_frames[w] += 1           # reported from step()
                return
            self.seen.add(w)
            self.get_logger().info(f"{w}: first non-zero encoder data after "
                                   f"{self.zero_frames[w]} all-zero msgs, using it")
        got = []
        if mag is not None and quad is not None:
            self.raw[w] = (float(mag), float(quad))
            self.z[w] = (counts_to_rad(mag, self.mag_cpr, self.mag_off[w]),
                         counts_to_rad(quad, self.quad_cpr, self.quad_off[w]),
                         None if imu is None else float(imu) * self.imu_scale)
            self.src_time[f"{w}_steer"] = now
            got.append(f"{w}_steer")
        # motor currents, raw counts (only message types that carry them)
        # (a WheelEncoders-style frame says with has_motor whether they are filled)
        has_cur = bool(getattr(msg, "has_motor", True))
        for j, name in ((f"{w}_steer", self.cur_fields[0]), (f"{w}_drive", self.cur_fields[1])):
            raw = field(msg, name, w) if (name and has_cur) else None
            if raw is not None:
                self.set_current_raw(j, raw, now)
        if dq is not None:
            self.vel_est[w].add(t, dq)
            self.src_time[f"{w}_drive"] = now
            got.append(f"{w}_drive")
        if got:
            self.new_data = True
            self.mark_new(got)

    def module_health(self, wheel):
        if self.DriveCommand is None:
            return None                     # dryrun: no sensor topics
        mag_ok, imu_ok = self.health[wheel]
        return bool(mag_ok), bool(imu_ok), bool(self.limit[wheel])

    def _on_health(self, w, msg):
        if len(msg.data) >= 2:
            new = [int(msg.data[0]), int(msg.data[1])]
            if new != self.health[w]:
                self.get_logger().warn(f"{w}: sensor health mag={new[0]} imu={new[1]}")
            self.health[w] = new

    def _on_limit(self, w, msg):
        if msg.data:
            v = int(msg.data[0])
            if v and not self.limit[w]:
                self.get_logger().info(f"{w}: steering limit switch triggered")
            self.limit[w] = v

    # -- zero calibration ----------------------------------------------------
    def _on_params(self, params):
        for prm in params:
            if prm.name == "startup_guard":
                self.startup_guard = bool(prm.value)
                self.get_logger().info(f"startup_guard = {self.startup_guard}")
            if prm.name == "zero_steer" and prm.value:
                v = str(prm.value).lower()
                if v not in WHEELS + ("all",):
                    return SetParametersResult(successful=False, reason="use fl, fr, bl, br or all")
                self.pending_zero |= set(WHEELS) if v == "all" else {v}
        return SetParametersResult(successful=True)

    def _apply_zero(self):
        for w in sorted(self.pending_zero):
            if self.raw[w] is None:
                self.get_logger().warn(f"{w}: zero requested but no encoder data yet, ignored")
                continue
            self.mag_off[w], self.quad_off[w] = self.raw[w]
            self.est[w].reset(0.0)
            self.z[w] = None
            self.get_logger().info(f"{w}: steering zeroed. Put in real.yaml: wheels.{w}: "
                                   f"{{mag_offset: {self.raw[w][0]:g}, quad_offset: {self.raw[w][1]:g}}}")
        self.pending_zero.clear()

    # -- main tick -----------------------------------------------------------
    def step(self):
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        dt = 0.0 if self.last_step is None else t - self.last_step
        self.last_step = t
        if self.pending_zero:
            self._apply_zero()
        waiting = [w for w in WHEELS if self.zero_frames[w] and w not in self.seen]
        if self.startup_guard and waiting:
            self.get_logger().warn(
                "only all-zero encoder data so far from " + ", ".join(
                    f"{w} ({self.zero_frames[w]} msgs)" for w in waiting) +
                ": no frame from these wheel MCUs yet? Ignoring them (startup_guard). A wheel "
                "that really reads all zeros: nudge it or set startup_guard false",
                throttle_duration_sec=5.0)
        for w in WHEELS:
            est = self.est[w]
            est.predict(dt)
            if self.z[w] is not None:
                mag_ok, imu_ok = self.health[w]
                trust = (self.use[0] and mag_ok, self.use[1], self.use[2] and imu_ok)
                est.update(self.z[w], trust)
                self.z[w] = None
            s, d = self.maps[f"{w}_steer"], self.maps[f"{w}_drive"]
            if est.initialised:
                self.pos[s.canonical] = s.to_canonical(est.theta)
                self.vel[s.canonical] = s.rate_to_canonical(est.theta_dot)
                self.var[s.canonical] = s.scale ** 2 * float(est.P[0, 0])
            r = self.vel_est[w].rate(t)
            if r is not None:
                self.vel[d.canonical] = d.rate_to_canonical(r * 2.0 * math.pi / self.ticks_per_rev)
            if self.vel_est[w].unwrapped is not None:
                self.drive_pos[d.canonical] = d.rate_to_canonical(
                    self.vel_est[w].unwrapped * 2.0 * math.pi / self.ticks_per_rev)
        self.publish_joint_states()
        self.send(self.current_effort())

    # -- actuation -----------------------------------------------------------
    def commands(self, u):
        """-> (drive_dir, drive_pwm, steer_dir, steer_pwm), each in command_order."""
        out = ([], [], [], [])
        for w in self.order:
            for j, (di, pi) in ((f"{w}_drive", (0, 1)), (f"{w}_steer", (2, 3))):
                uj = 0.0 if self.estop else u[j]
                duty = shape_duty(self.maps[j].cmd_sign * uj, self.deadband[j], self.max_duty)
                direction, pwm = duty_to_dir_pwm(duty, self.pwm_max)
                out[di].append(direction)
                out[pi].append(pwm)
        return out

    def send(self, u):
        self.applied = {j: 0.0 if self.estop else u[j] for j in self.geo.joints}
        ddir, dpwm, sdir, spwm = self.commands(u)
        if self.DriveCommand is None:
            self.get_logger().info(f"drive_command (order {self.order}) drive dir {ddir} pwm {dpwm} "
                                   f"| steer dir {sdir} pwm {spwm}", throttle_duration_sec=1.0)
            return
        msg = self.DriveCommand()
        msg.drive_direction, msg.drive_pwm = ddir, dpwm
        msg.explicit_direction, msg.explicit_pwm = sdir, spwm
        self.cmd_pub.publish(msg)

    def _on_estop(self, msg):
        self.estop = msg.data

    def on_shutdown(self):
        zero = {j: 0.0 for j in self.geo.joints}
        for _ in range(3):
            self.send(zero)


def main():
    C.run(CanAdapter)


if __name__ == "__main__":
    main()
