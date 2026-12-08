"""Shared adapter machinery: joint mapping + feedback ingestion + effort watchdog.

Every adapter converts between the canonical interface and one domain:

    /mobility/effort_cmd (u in [-1,1])  --write()-->  domain actuators
    domain sensors  --ingest-->  /mobility/wheel_feedback (mobility_msgs/WheelFeedback)
                                 /mobility/joint_states   (JointState mirror, same values)
    (rad, rad/s, REP-103 signs; docs/WHEEL_FEEDBACK.md)

Per-joint mapping is pure config (`joints.<canonical>.*` in the domain yaml):

    joints:
      fl_steer:
        name: FLE_joint        # joint name in the domain's JointState / actuator list
        topic: /joint_states   # feedback topic carrying it (default: feedback_topic)
        sign: -1.0             # canonical = sign * scale * raw + offset
        scale: 1.0             # e.g. 0.0174533 for degrees, or 1/r for m/s -> rad/s
        offset: 0.0            # rad, steering zero offset
        cmd_sign: -1.0         # actuator sign (defaults to sign); real motors can
                               #   be wired opposite to their encoder
        field: position        # which JointState field holds the main quantity
        current_scale: 0.01    # motor current sensor: A per raw count (0 = not calibrated,
        current_offset: 512    #   not published); amps = scale * (raw - offset)

Motor current (current.*; docs/DYNAMIC_PID.md section 11): adapters whose source reports a
motor current call set_current_raw() (raw board counts) or set_current() (amps). It goes
out in WheelModuleState.steer_current / drive_current while fresh (source_timeout), NaN
otherwise. current.placement: motor (default; the sensor is in the motor lead) or supply
(it sits in the driver's supply, so it reads about |duty| x motor current and nothing while
braking: converted back as I / |u| above current.supply_min_duty, NaN below).
"""
import math

from mobility_msgs.msg import WheelFeedback, WheelModuleState
from rclpy.node import Node
from sensor_msgs.msg import JointState

from mobility_ros import common as C


class JointMap:
    def __init__(self, canonical, name, topic, sign=1.0, scale=1.0, offset=0.0,
                 cmd_sign=None, field=None):
        self.canonical = canonical
        self.is_steer = canonical.endswith("_steer")
        self.name, self.topic = name, topic
        self.sign, self.scale, self.offset = float(sign), float(scale), float(offset)
        self.cmd_sign = self.sign if cmd_sign is None else float(cmd_sign)
        self.field = field or ("position" if self.is_steer else "velocity")

    def to_canonical(self, raw):
        return self.sign * self.scale * raw + (self.offset if self.is_steer else 0.0)

    def rate_to_canonical(self, raw):
        return self.sign * self.scale * raw


class AdapterBase(Node):
    """Subclasses implement write(u: dict) and optionally use the JointState ingest.

    Feedback state the subclasses fill (canonical joint names, missing = unknown):
      pos, vel        steer angle / every joint's rate (the JointState mirror's content)
      drive_pos       drive joint -> accumulated wheel angle, rad
      var             steer joint -> angle variance rad^2, drive joint -> rate variance
      applied         joint -> the u last sent to the actuator
      src_time        joint -> time of its last source sample (freshness, sample_time)
    and call mark_new(joints) for every new measurement. module_health(w) reports
    sensor health where the domain has it (real rover).
    """

    FEEDBACK_SOURCE = WheelFeedback.SOURCE_UNKNOWN

    def __init__(self, name, default_rate=100.0):
        super().__init__(name, allow_undeclared_parameters=True,
                         automatically_declare_parameters_from_overrides=True)
        self.geo = C.declare_geometry(self)
        self.rate = C.param(self, "update_rate", default_rate)
        self.effort_timeout = C.param(self, "effort_timeout", 0.25)
        # A joint whose source (EKF, Gazebo, Unity) has been silent this long is no longer
        # published, so the controller's feedback_timeout trips instead of the adapter
        # re-sending a frozen value forever.
        self.source_timeout = C.param(self, "source_timeout", 0.15)
        default_topic = C.param(self, "feedback_topic", "/joint_states")
        self.maps = {}
        for j in self.geo.joints:
            got = {k: v.value for k, v in self.get_parameters_by_prefix(f"joints.{j}").items()}
            self.maps[j] = JointMap(j, got.get("name", j), got.get("topic", default_topic),
                                    got.get("sign", 1.0), got.get("scale", 1.0),
                                    got.get("offset", 0.0), got.get("cmd_sign"),
                                    got.get("field"))
        self.u = {j: 0.0 for j in self.geo.joints}
        self.u_time = None
        self.pos, self.vel = {}, {}
        self.src_time = {}          # joint -> time of its last source sample (ingest only)
        self.drive_pos, self.var, self.applied = {}, {}, {}
        # motor current sensors (raw counts -> A), see the module docstring
        self.cur, self.cur_time = {}, {}
        self.cur_scale = {j: float(self._jparam(j, "current_scale",
                                                C.param(self, "current.scale", 0.0)))
                          for j in self.geo.joints}
        self.cur_offset = {j: float(self._jparam(j, "current_offset",
                                                 C.param(self, "current.offset", 0.0)))
                           for j in self.geo.joints}
        self.cur_placement = str(C.param(self, "current.placement", "motor")).lower()
        self.cur_supply_min = float(C.param(self, "current.supply_min_duty", 0.2))
        self.new_joints = set()     # joints with a new measurement since the last publish
        self.mod_seq = {w: 0 for w in self.geo.names}
        self.fb_seq = 0
        # publish_on_new_data: publish /mobility/joint_states only when new source data has
        # arrived since the last publish (a Unity message, a CAN encoder frame), instead of
        # re-sending the latest values at the adapter rate. With wheel_controller
        # sync_to_feedback the PID then runs once per real measurement. Default off.
        self.publish_on_new_data = bool(C.param(self, "publish_on_new_data", False))
        self.new_data = False
        self._stale_logged = set()
        self.create_subscription(JointState, C.EFFORT_CMD, self._on_effort, 10)
        self.js_pub = self.create_publisher(JointState, C.JOINT_STATES, 10)
        self.wf_pub = self.create_publisher(WheelFeedback, C.WHEEL_FEEDBACK, 10)

    def _jparam(self, joint, key, default):
        got = self.get_parameters_by_prefix(f"joints.{joint}")
        return got[key].value if key in got and got[key].value is not None else default

    # -- motor current ----------------------------------------------------------
    def current_from_raw(self, joint, raw):
        """Raw sensor counts -> motor current in A (None if this joint is not calibrated)."""
        sc = self.cur_scale.get(joint, 0.0)
        if raw is None or sc == 0.0:
            return None
        return sc * (float(raw) - self.cur_offset.get(joint, 0.0))

    def set_current_raw(self, joint, raw, when=None):
        self.set_current(joint, self.current_from_raw(joint, raw), when)

    def set_current(self, joint, amps, when=None):
        """A new current sample (A, the sensor's reading). Supply placement is converted to
        motor current here (needs the applied duty)."""
        if amps is None or not math.isfinite(amps):
            return
        if self.cur_placement == "supply":
            u = abs(self.applied.get(joint, 0.0))
            if u < self.cur_supply_min:
                return
            amps = math.copysign(abs(amps) / u, self.applied.get(joint, 0.0))
        self.cur[joint] = float(amps)
        self.cur_time[joint] = when or self.get_clock().now()

    def _current_out(self, j, now):
        t = self.cur_time.get(j)
        if t is None:
            return None
        if self.source_timeout > 0.0 and (now - t).nanoseconds * 1e-9 > self.source_timeout:
            return None
        return self.cur.get(j)

    # -- effort in -----------------------------------------------------------
    def _on_effort(self, msg):
        _, _, eff = C.joint_state_to_dicts(msg)
        for j in self.geo.joints:
            if j in eff:
                self.u[j] = max(-1.0, min(1.0, eff[j]))
        self.u_time = self.get_clock().now()

    def current_effort(self):
        """Latest u per joint, or all zeros if the controller went quiet (watchdog)."""
        if self.u_time is None or \
                (self.get_clock().now() - self.u_time).nanoseconds * 1e-9 > self.effort_timeout:
            return {j: 0.0 for j in self.geo.joints}
        return dict(self.u)

    # -- feedback ingest (JointState sources: Gazebo, Unity, EKF) --------------
    def start_joint_state_ingest(self, qos=10):
        topics = sorted({m.topic for m in self.maps.values()})
        for t in topics:
            self.create_subscription(JointState, t,
                                     lambda msg, t=t: self._on_source(t, msg), qos)
        self.get_logger().info(f"feedback from {topics}")

    def _on_source(self, topic, msg):
        idx = {n: i for i, n in enumerate(msg.name)}
        now = self.get_clock().now()
        got = []
        for m in self.maps.values():
            if m.topic != topic or m.name not in idx:
                continue
            i = idx[m.name]
            arr = getattr(msg, m.field)
            if i < len(arr) and math.isfinite(arr[i]):
                if m.is_steer:
                    self.pos[m.canonical] = m.to_canonical(arr[i])
                else:
                    self.vel[m.canonical] = m.rate_to_canonical(arr[i])
                self.src_time[m.canonical] = now
                self.new_data = True
                got.append(m.canonical)
            # Drive joints: also keep the wheel angle when the source has one.
            if not m.is_steer and m.field == "velocity" and i < len(msg.position) and \
                    math.isfinite(msg.position[i]):
                self.drive_pos[m.canonical] = m.rate_to_canonical(msg.position[i])
            # Steer joints: also pass their rate through when the source has one.
            if m.is_steer and m.field == "position" and i < len(msg.velocity) and \
                    math.isfinite(msg.velocity[i]):
                self.vel[m.canonical] = m.rate_to_canonical(msg.velocity[i])
        self.mark_new(got)

    def mark_new(self, joints):
        """These joints just got a new measurement: sets their *_NEW flag in the next
        message and counts one sample for each module touched."""
        wheels = set()
        for j in joints:
            self.new_joints.add(j)
            wheels.add(j.rsplit("_", 1)[0])
        for w in wheels:
            if w in self.mod_seq:
                self.mod_seq[w] += 1

    def module_health(self, wheel):
        """-> None (the domain reports no sensor health) or (mag_ok, imu_ok, limit_switch)."""
        return None

    def _fresh(self, j, now):
        """Joints filled by ingest must have a recent source sample. Joints the adapter
        computes itself (mock plant) have no src_time and are always fresh."""
        t = self.src_time.get(j)
        if t is None or self.source_timeout <= 0.0:
            return True
        ok = (now - t).nanoseconds * 1e-9 <= self.source_timeout
        if not ok and j not in self._stale_logged:
            self.get_logger().warn(f"{j}: no source data for > {self.source_timeout:.2f} s, "
                                   "not publishing it (controller will stop)")
            self._stale_logged.add(j)
        elif ok and j in self._stale_logged:
            self.get_logger().info(f"{j}: source data back")
            self._stale_logged.discard(j)
        return ok

    def publish_joint_states(self):
        if self.publish_on_new_data and self.src_time:
            if not self.new_data:
                return
            self.new_data = False
        now = self.get_clock().now()
        names = [j for j in self.geo.joints
                 if (j in self.pos or j in self.vel) and self._fresh(j, now)]
        if not names:
            return
        self.publish_feedback(self.get_clock().now().to_msg(), names, self.pos, self.vel)

    def publish_feedback(self, stamp, names, pos, vel, new=None, sample_time=None):
        """Publish /mobility/wheel_feedback and its JointState mirror, same stamp and
        values. names: the fresh joints (others are marked invalid / left out).
        new: joints with a new measurement (default: those marked since the last call).
        sample_time: one time for every module (default: each module's newest src_time)."""
        nan = float("nan")
        F = WheelModuleState
        clear = new is None
        new = self.new_joints if new is None else set(new)
        present = set(names)
        modules = []
        t_now = self.get_clock().now()
        for w in self.geo.names:
            s, d = f"{w}_steer", f"{w}_drive"
            if s not in present and d not in present:
                continue
            flags = 0
            if s in present:
                flags |= F.STEER_VALID | (F.STEER_NEW if s in new else 0)
            if d in present:
                flags |= F.DRIVE_VALID | (F.DRIVE_NEW if d in new else 0)
            health = self.module_health(w)
            if health is not None:
                mag_ok, imu_ok, limit = health
                flags |= F.HEALTH_REPORTED | (F.MAG_OK if mag_ok else 0) | \
                    (F.IMU_OK if imu_ok else 0) | (F.LIMIT_SWITCH if limit else 0)
            st = sample_time
            if st is None:
                ts = [self.src_time[j] for j in (s, d) if j in self.src_time and j in present]
                st = max(ts, key=lambda t: t.nanoseconds).to_msg() if ts else stamp
            modules.append(dict(
                wheel=w, sample_time=st, seq=self.mod_seq.get(w, 0), flags=flags,
                steer_position=pos.get(s, nan) if s in present else nan,
                steer_velocity=vel.get(s, nan) if s in present else nan,
                drive_position=self.drive_pos.get(d, nan) if d in present else nan,
                drive_velocity=vel.get(d, nan) if d in present else nan,
                steer_position_variance=self.var.get(s), drive_velocity_variance=self.var.get(d),
                steer_effort=self.applied.get(s), drive_effort=self.applied.get(d),
                steer_current=self._current_out(s, t_now),
                drive_current=self._current_out(d, t_now)))
        if clear:
            self.new_joints = set()
        self.fb_seq += 1
        self.wf_pub.publish(C.make_wheel_feedback(stamp, self.FEEDBACK_SOURCE, self.fb_seq,
                                                  modules))
        self.js_pub.publish(C.make_joint_state(
            stamp, names, position=[pos.get(j, nan) for j in names],
            velocity=[vel.get(j, nan) for j in names]))

    def write(self, u):
        raise NotImplementedError
