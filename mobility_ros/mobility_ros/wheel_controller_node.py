#!/usr/bin/python3
"""8 PID loops: wheel setpoints + measured joint states -> normalised effort u in [-1, 1].

Sub:  /mobility/wheel_setpoints, /mobility/wheel_feedback (mobility_msgs/WheelFeedback;
      feedback_msg: joint_states reads the /mobility/joint_states mirror instead),
      /mobility/estop (latched Bool)
Srv:  /mobility/arm (SetBool)  -- outputs stay 0 until armed (auto_arm for sim)
Pub:  /mobility/effort_cmd (JointState, effort field = u per canonical joint)
      /mobility/diagnostics (DiagnosticArray: per-joint error/effort/saturation + state)

remote: true -> this node does NOT compute u. Something else runs the same 8 loops
(Unity's MobilityBridge, inside its physics step, to avoid the ROS-TCP frame delay). This
node then still owns the gains and the safety state machine, and publishes:
      /mobility/controller_config (String, JSON: the resolved per-joint gains, latched + 1 Hz)
      /mobility/controller_enable (Bool: true only while state == running)

Gains are parameters `steer.kp`, `drive.kv`, ... (see config/common.yaml and the
per-domain yaml). Any single joint can override them: `fl_drive.kp: 0.4`.

Gains can be changed while running (`ros2 param set`, or set_parameters_atomically from
the autotuner): new values are validated (finite, >= 0), then swapped in with bumpless
transfer (no jump in u). The resolved per-joint gains are always published, latched, on
/mobility/controller_gains (String, JSON, same layout as controller_config).

slope_ff.enabled: true (default false) adds the slope feedforward (mobility_core.dynamic,
docs/DYNAMIC_PID.md): the gravity direction is estimated from /imu/data (gyro + specific
force only, never the IMU's orientation) with the rover's own acceleration removed using
the wheel speeds, and each drive wheel gets k_slope * sin(slope along the wheel) extra
duty inside its PID (counted for saturation and anti-windup). Off without fresh IMU data.
Diagnostics on /mobility/slope_ff (String, JSON, at diagnostics_rate).
"""
import dataclasses
import json
import math

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from sensor_msgs.msg import JointState

from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool

from mobility_core import PIDGains, body_twist_from_wheels
from mobility_core.controller import WheelController
from mobility_core.dynamic import (ADRC, ADRCGains, DisturbanceObserver, ESOAddConfig,
                                   SlipConfig, SlipDetector, SlopeCalibConfig, SlopeCalibrator, SlopeEstimator,
                                   SlopeEstimatorConfig, SlopeFeedforward, SlopeFFConfig)
from sensor_msgs.msg import Imu

from . import common as C

GAIN_FIELDS = [k for k in vars(PIDGains()) if k != "angular"]


class WheelControllerNode(Node):
    def __init__(self):
        super().__init__("wheel_controller",
                         allow_undeclared_parameters=True,
                         automatically_declare_parameters_from_overrides=True)
        self.geo = C.declare_geometry_safe(self)
        p = self._param
        self.dt = 1.0 / p("update_rate", 100.0)
        self.fb_timeout = p("feedback_timeout", 0.2)
        self.sp_timeout = p("setpoint_timeout", 0.3)
        self.armed = bool(p("auto_arm", False))
        self.remote = bool(p("remote", False))
        # sync_to_feedback: run the 8 loops once per new feedback message (dt = the real time
        # since the last run) and hold u in between, instead of every update_rate tick on
        # possibly stale data. Use with the adapter's publish_on_new_data, so a message means
        # a new measurement (Unity: once per frame; rover: once per mobility_can message).
        # The timer keeps running the safety state machine. Default off.
        self.sync = bool(p("sync_to_feedback", False))
        self.sync_max_dt = float(p("sync_max_dt", 0.25))
        self.last_ctl_time = None
        # In sync mode each u answers one feedback message: dt comes from the feedback
        # stamps (when stamped) and the effort_cmd carries that same stamp, so whoever
        # sent the feedback can tell which command answers it (Unity lockstep waits on it).
        self.fb_stamp = None

        steer, drive, overrides = self._resolve_gains()
        self.adrc_joints = self._adrc_controllers()
        steer, drive, overrides, observers, drive_obs = self._eso_addon(steer, drive, overrides)
        self.ctl = WheelController(self.geo.names, steer, drive,
                                   cos_scaling=bool(p("cos_scaling", True)),
                                   per_joint_gains=overrides,
                                   steer_release=p("steer_release", 0.0),
                                   controllers=self.adrc_joints,
                                   observers=observers, drive_observer_common=drive_obs,
                                   stall_guard=self._stall_guard(),
                                   retreat=self._retreat_cfg(),
                                   park_retrace=self._park_retrace_cfg())

        self.setpoints, self.sp_time, self.sp_rates = {}, None, {}
        self.pos, self.vel = {}, {}
        self.fb_time = {}           # joint -> last time it appeared in joint_states
        self.estop = False
        self.state = "init"
        self.last_u = {j: 0.0 for j in self.geo.joints}

        self.create_subscription(JointState, C.SETPOINTS, self.on_setpoints, 10)
        C.subscribe_feedback(self, self.on_feedback)
        self.create_subscription(Bool, C.ESTOP, self.on_estop, C.STATE_SUB)
        self.create_service(SetBool, C.ARM_SRV, self.on_arm)
        self.eff_pub = self.create_publisher(JointState, C.EFFORT_CMD, 10)
        self.diag_pub = self.create_publisher(DiagnosticArray, C.DIAGNOSTICS, 10)
        self.create_timer(self.dt, self.step)
        if self.remote:
            self.cfg_msg = String(data=json.dumps(self.ctl.config()))
            self.cfg_pub = self.create_publisher(String, C.CONTROLLER_CONFIG, C.LATCHED)
            self.en_pub = self.create_publisher(Bool, C.CONTROLLER_ENABLE, 10)
            self.cfg_pub.publish(self.cfg_msg)
            # Re-sent at 1 Hz: the ROS-TCP endpoint does not replay latched messages.
            self.create_timer(1.0, lambda: self.cfg_pub.publish(self.cfg_msg))
            self.get_logger().info("remote mode: the 8 loops run elsewhere (Unity); "
                                   "publishing gains and the enable flag only")
        self._setup_slope_ff()
        self._setup_slip()
        self.gains_pub = self.create_publisher(String, C.CONTROLLER_GAINS, C.LATCHED)
        self.gains_pub.publish(String(data=json.dumps(self.ctl.config())))
        self.add_on_set_parameters_callback(self._check_params)
        self.add_post_set_parameters_callback(self._apply_params)
        self.create_timer(1.0 / max(0.1, p("diagnostics_rate", 5.0)), self.publish_diag)
        self.get_logger().info(f"wheel controller up, armed={self.armed}")

    # -- stall guard (opt-in) ---------------------------------------------------
    def _stall_guard(self):
        """stall.enabled (default false): per-joint motor current limit from an estimated
        current and heat, and stall handling (probe whether more push helps, else a gentle
        push). mobility_core/dynamic/stall.py, docs/DYNAMIC_PID.md section 11.
        Motor numbers: drive_motor.* / steer_motor.* (placeholders, OPEN Q26).
        Ratings: stall.* shared, stall.drive.* / stall.steer.* override per loop kind."""
        from mobility_core import MotorParams
        from mobility_core.dynamic import MotorElec, StallConfig, StallGuard
        p = self._param
        self.stall_on = bool(p("stall.enabled", False))
        if not self.stall_on:
            return None
        names = [f.name for f in dataclasses.fields(StallConfig)]
        base = StallConfig()
        shared = {n: type(getattr(base, n))(p(f"stall.{n}", getattr(base, n))) for n in names}
        motors, cfgs = {}, {}
        for kind, gear in (("drive", 50.0), ("steer", 100.0)):
            mp = MotorParams(gear_ratio=gear)
            me = MotorElec(v_bus=float(p(f"{kind}_motor.v_bus", mp.v_bus)),
                           resistance=float(p(f"{kind}_motor.resistance", mp.resistance)),
                           ke=float(p(f"{kind}_motor.ke", mp.ke)),
                           gear_ratio=float(p(f"{kind}_motor.gear_ratio", gear)))
            ck = StallConfig(**{n: type(shared[n])(p(f"stall.{kind}.{n}", shared[n]))
                                for n in names})
            for w in self.geo.names:
                motors[f"{w}_{kind}"] = me
                cfgs[f"{w}_{kind}"] = ck
            self.get_logger().warn(
                f"stall guard ON for {kind}: {me.v_bus} V, {me.resistance} ohm, gear "
                f"{me.gear_ratio}; i_cont {ck.i_cont} A, i_peak {ck.i_peak} A, tau_th "
                f"{ck.tau_th} s, blocked {ck.i_blocked} A, hold_policy {ck.hold_policy}")
        self.stall_method = str(p("stall.method", "guard"))
        if self.stall_method == "cbf":
            guard = self._cbf_filter(motors)
        else:
            guard = StallGuard(motors, cfgs=cfgs)
        self.stall_pub = self.create_publisher(String, "/mobility/stall", 10)
        self.create_timer(1.0 / max(0.5, float(self._param("stall.report_rate", 5.0))), self._publish_stall)
        return guard

    def _cbf_filter(self, motors):
        """stall.method: cbf (PROTOTYPE, branch cbf-filter; mobility_core/dynamic/cbf.py,
        docs/DYNAMIC_PID.md section 10): a control-barrier-function safety filter in place
        of the stall guard's modes. Heat barrier on every joint (soft), roll-away barrier
        on the drives (hard); one "cannot progress" report (/mobility/stall), no retreat,
        probe or retry (planner decisions). Ratings stall.{i_cont,i_peak,tau_th,move_min,
        err_min} (+ stall.drive.* / stall.steer.*); stall.cbf.* for the rest. The drive
        speed model b0 = K/tau, tau as the autotuner identified it (default: eso.drive.*)."""
        from mobility_core.dynamic import CbfConfig, CbfFilter
        p = self._param
        names = [f.name for f in dataclasses.fields(CbfConfig)]
        base = CbfConfig()
        cfgs = {}
        for kind in ("drive", "steer"):
            vals = {}
            for n in names:
                d = getattr(base, n)
                v = p(f"stall.cbf.{n}", p(f"stall.{kind}.{n}", p(f"stall.{n}", d)))
                vals[n] = type(d)(v)
            if kind == "drive":
                tau = float(p("stall.cbf.drive_tau", p("eso.drive.tau", 0.11)))
                vals["b0"] = float(p("stall.cbf.drive_b0", p("eso.drive.b0", 110.0)))
                vals["a"] = 1.0 / max(1e-3, tau)
            else:
                vals["rollaway"] = False
            ck = CbfConfig(**vals)
            for w in self.geo.names:
                cfgs[f"{w}_{kind}"] = ck
            self.get_logger().warn(
                f"stall: CBF safety filter (prototype) for {kind}: i_cont {ck.i_cont} A, "
                f"i_peak {ck.i_peak} A, tau_th {ck.tau_th} s"
                + (f", roll-away b0 {ck.b0:g} a {ck.a:.2f} alpha {ck.alpha_r:g} w_back "
                   f"{ck.w_back:g}" if ck.rollaway else ""))
        return CbfFilter(motors, cfgs=cfgs)

    def _retreat_cfg(self):
        """stall.retreat.enabled (default FALSE, 2026-12-05: the retreat cannot see what is
        behind the rover; on the rover the planner should own reverse motion): on a drive
        overload (cannot climb), back down the way it came, never further than the ground
        just driven over, then hold until the drive command stops.
        stall.retreat.{speed (m/s), max_distance (m), max_time (s)}."""
        from mobility_core.controller import RetreatConfig
        if not getattr(self, "stall_on", False):
            return None
        p = self._param
        if getattr(self, "stall_method", "guard") == "cbf":
            return None                     # CBF: decisions (retreat) belong to the planner
        if not bool(p("stall.retreat.enabled", False)):
            self.get_logger().warn("stall guard: retreat OFF (overload raises the alarm only)")
            return None
        r = self.geo.wheel_radius
        rc = RetreatConfig(speed=float(p("stall.retreat.speed", 0.1)) / r,
                           max_travel=float(p("stall.retreat.max_distance", 2.0)) / r,
                           max_time=float(p("stall.retreat.max_time", 20.0)))
        self.get_logger().warn(f"stall guard: on a drive overload the rover backs down at "
                               f"{rc.speed * r:.2f} m/s, at most {rc.max_travel * r:.1f} m "
                               f"(and never past the ground just driven over) / "
                               f"{rc.max_time:.0f} s")
        return rc

    def _park_retrace_cfg(self):
        """stall.park_retrace.enabled (default true with the guard on; 2026-12-05, the
        user's call: nothing else can save a parked rover whose hold is overheating on a
        slope): alarm the operator, then retrace the path just driven, never further than
        the ground just crossed and only downhill, at stall.retreat.speed, until the load
        drops; then hold until a drive command takes over. Off: alarm only."""
        from mobility_core.controller import RetreatConfig
        if not getattr(self, "stall_on", False):
            return None
        p = self._param
        if not bool(p("stall.park_retrace.enabled", True)):
            self.get_logger().warn("stall: parked-hold supervisor alarms only (no retrace)")
            return None
        r = self.geo.wheel_radius
        return RetreatConfig(speed=float(p("stall.retreat.speed", 0.1)) / r,
                             max_travel=float(p("stall.retreat.max_distance", 2.0)) / r,
                             max_time=float(p("stall.retreat.max_time", 20.0)))

    def _publish_stall(self):
        # Reporting only: it must never take the control loop down with it.
        try:
            g = self.ctl.guard
            if g is None:
                return
            recent = getattr(self, "_stall_recent", [])
            for t, j, a, b, why in g.pop_events():
                msg = f"stall guard {j}: {a} -> {b} ({why})"
                recent = (recent + [f"t{t:.1f} {j}: {why}" if a == b else
                                    f"t{t:.1f} {j}: {a} -> {b} ({why})"])[-8:]
                # rclpy needs one severity per call site: two separate calls
                if b in ("probe", "blocked", "hold_hot"):
                    self.get_logger().warn(msg)
                else:
                    self.get_logger().info(msg)
            for kind, msg in self.ctl.alarm_events:
                if kind == "parked_hot":
                    self.get_logger().error(
                        f"PARKED ON A SLOPE, MOTORS OVERHEATING: {msg}. Operator / planner: "
                        "move the rover to flatter ground; a drive command takes over.")
                elif kind == "overload":
                    self.get_logger().error(
                        f"DRIVE OVERLOAD: {msg}. Planner: flag this path and choose another; "
                        "do not re-attempt this climb (README, 'Caution: slopes the motors "
                        "cannot climb').")
                else:
                    self.get_logger().warn(f"drive overload: {msg}")
            self.ctl.alarm_events.clear()
            self._stall_recent = recent
            a = self.ctl.alarm
            alarm = None if a is None else {
                "kind": "parked_hot" if a.get("parked") else "overload",
                "state": a["state"], "reason": a["reason"], "joints": a["joints"],
                "t": round(a["t"], 2), "retreat_travel_m": round(
                    a["travel"] * self.geo.wheel_radius, 2)}
            self.stall_pub.publish(String(data=json.dumps(
                {"overload": alarm, "blocked": g.blocked(), "joints": g.status(),
                 "events": recent})))
        except Exception as e:      # noqa: BLE001
            self.get_logger().error(f"stall guard report failed: {e}",
                                    throttle_duration_sec=5.0)

    # -- ESO add-on beside the PID (opt-in) ------------------------------------
    def _eso_addon(self, steer, drive, overrides):
        """eso.loops: none (default) | drive | steer | all. The PID and its feedforward stay;
        an extended state observer estimates the load the identified model (b0 = K/tau,
        tau) does not explain and adds -f_hat/b0 inside the PID. The PID's ki is scaled by
        eso.ki_scale (default 0.25) on those loops so the integrator and the ESO do not
        cancel the same load twice. Drive uses one observer in common mode unless
        eso.drive.common is false."""
        p = self._param
        loops = str(p("eso.loops", "none"))
        self.eso_loops = loops
        if loops == "none":
            return steer, drive, overrides, {}, None
        ki_scale = float(p("eso.ki_scale", 0.25))
        observers, drive_obs = {}, None
        for kind, order, d in (("drive", 1, (110.0, 0.11, 20.0)),
                               ("steer", 2, (450.0, 0.016, 20.0))):
            if loops not in (kind, "all"):
                continue
            cfg = ESOAddConfig(order=order, b0=float(p(f"eso.{kind}.b0", d[0])),
                               tau=float(p(f"eso.{kind}.tau", d[1])),
                               wo=float(p(f"eso.{kind}.wo", d[2])),
                               out_limit=float(p(f"eso.{kind}.out_limit", 0.5)),
                               rate_limit=float(p(f"eso.{kind}.rate_limit", 2.0)),
                               angular=(kind == "steer"),
                               # steer: hold while parked on target, push eased below the
                               # friction (0 / inf = off). The autotuner suggests both.
                               hold_band=float(p(f"eso.{kind}.hold_band", 0.0)),
                               hold_cap=float(p(f"eso.{kind}.hold_cap", math.inf)))
            if kind == "drive" and bool(p("eso.drive.common", True)):
                drive_obs = DisturbanceObserver(cfg)
            else:
                for w in self.geo.names:
                    observers[f"{w}_{kind}"] = DisturbanceObserver(dataclasses.replace(cfg))
            if kind == "drive":
                drive = dataclasses.replace(drive, ki=drive.ki * ki_scale)
            else:
                steer = dataclasses.replace(steer, ki=steer.ki * ki_scale)
            for j in list(overrides):
                if j.endswith(f"_{kind}"):
                    overrides[j] = dataclasses.replace(overrides[j], ki=overrides[j].ki * ki_scale)
            self.get_logger().warn(
                f"ESO add-on on {kind}: b0 {cfg.b0}, tau {cfg.tau}, wo {cfg.wo}, limit "
                f"{cfg.out_limit}, hold band {cfg.hold_band} cap {cfg.hold_cap}, {'common mode' if drive_obs and kind == 'drive' else 'per joint'}"
                f"; PID ki x{ki_scale}")
        return steer, drive, overrides, observers, drive_obs

    # -- standalone ADRC (opt-in, for testing the ESO on its own) ------------------
    def _adrc_controllers(self):
        """adrc.loops: none (default) | drive | steer | all. Each selected joint runs
        mobility_core.dynamic.ADRC instead of its PID: no PID, no kv/ks/kr feedforward.
        Gains: adrc.drive.{b0, wc, wo, f_limit}, adrc.steer.{...}."""
        p = self._param
        loops = str(p("adrc.loops", "none"))
        if loops == "none":
            return {}
        out = {}
        for kind, order, d in (("drive", 1, (110.0, 10.0, 40.0)), ("steer", 2, (500.0, 8.0, 40.0))):
            if loops not in (kind, "all"):
                continue
            g = ADRCGains(order=order, b0=float(p(f"adrc.{kind}.b0", d[0])),
                          wc=float(p(f"adrc.{kind}.wc", d[1])),
                          wo=float(p(f"adrc.{kind}.wo", d[2])),
                          f_limit=float(p(f"adrc.{kind}.f_limit", math.inf)),
                          angular=(kind == "steer"))
            for w in self.geo.names:
                out[f"{w}_{kind}"] = ADRC(dataclasses.replace(g))
            self.get_logger().warn(f"ADRC replaces the {kind} PIDs: b0 {g.b0}, wc {g.wc}, "
                                   f"wo {g.wo}, f_limit {g.f_limit}")
        return out

    # -- slope feedforward (opt-in) ---------------------------------------------
    def _setup_slope_ff(self):
        p = self._param
        self.slope_on = bool(p("slope_ff.enabled", False))
        self.slope_extra = {}
        if not self.slope_on:
            return
        if self.remote:
            self.get_logger().warn("slope_ff is not available in remote mode; ignored")
            self.slope_on = False
            return
        ecfg = SlopeEstimatorConfig(
            tau=float(p("slope_ff.tau", 1.0)),
            filter_tau=float(p("slope_ff.filter_tau", 0.1)),
            compensate_accel=bool(p("slope_ff.compensate_accel", True)),
            max_mismatch=float(p("slope_ff.max_mismatch", 0.15)),
            max_accel=float(p("slope_ff.max_accel", 3.0)))
        fcfg = SlopeFFConfig(
            k_slope=float(p("slope_ff.k_slope", 0.0)),
            cg_height=float(p("slope_ff.cg_height", 0.0)),
            max_duty=float(p("slope_ff.max_duty", 0.3)),
            deadband=float(p("slope_ff.deadband", 0.02)),
            rate_limit=float(p("slope_ff.rate_limit", 1.0)))
        self.slope_est = SlopeEstimator(ecfg)
        self.slope_ff = SlopeFeedforward(self.geo.stations, fcfg)
        self.imu_timeout = float(p("slope_ff.imu_timeout", 0.2))
        # slope_ff.learn: refine k_slope and cg_height while parked still on a slope
        # (SlopeCalibrator); off by default.
        self.slope_learn = bool(p("slope_ff.learn", False))
        self.slope_cal = SlopeCalibrator(
            self.geo.stations, k0=fcfg.k_slope, h0=fcfg.cg_height,
            cfg=SlopeCalibConfig(min_slope_deg=float(p("slope_ff.learn_min_deg", 8.0))))
        self.v_body = None
        self.imu_time, self.imu_t_prev = None, None
        self.create_subscription(Imu, p("slope_ff.imu_topic", "/imu/data"), self.on_imu, 50)
        self.slope_pub = self.create_publisher(String, "/mobility/slope_ff", 10)
        self.get_logger().info(f"slope feedforward ON: k_slope {fcfg.k_slope}, max_duty "
                               f"{fcfg.max_duty}, cg_height {fcfg.cg_height}")

    # -- slip detection (opt-in, diagnostics + gates the slope estimator/calibration) ----
    def _setup_slip(self):
        p = self._param
        self.slip_on = bool(p("slip.enabled", False))
        self.slip_out = None
        if not self.slip_on:
            return
        if not self.slope_on:
            self.get_logger().warn("slip.enabled needs slope_ff.enabled (IMU + gravity "
                                   "estimate); only the rigid-body check will run")
        self.slip = SlipDetector(self.geo.stations, self.geo.wheel_radius, SlipConfig(
            resid_abs=float(p("slip.resid_abs", 0.12)),
            accel_thresh=float(p("slip.accel_thresh", 1.2)),
            speed_abs=float(p("slip.speed_abs", 0.12)),
            max_latch=float(p("slip.max_latch", 3.0))))
        self.slip_pub = self.create_publisher(String, "/mobility/slip", 10)
        self.create_timer(0.1, self._publish_slip)
        self.get_logger().info("slip detection ON")

    def _slip_update(self, dt, gyro=None, accel=None):
        names = self.geo.names
        ws = {w: self.vel.get(f"{w}_drive") for w in names}
        st = {w: self.pos.get(f"{w}_steer") for w in names}
        if any(v is None for v in (*ws.values(), *st.values())):
            return
        g = self.slope_est.g if (self.slope_on and self.slope_est.ready) else None
        v_cmd = None
        if self.setpoints:
            v_cmd = max(abs(self.setpoints.get(f"{w}_drive", 0.0)) for w in names) \
                * self.geo.wheel_radius
        self.slip_out = o = self.slip.update(dt, ws, st, gyro=gyro, accel=accel, g=g,
                                             v_cmd=v_cmd)
        # Into the controller: a spinning wheel is not a stalled one (stall guard), and the
        # CBF filter's traction rule needs the ground speed under each wheel.
        self.ctl.slipping = {f"{w}_drive": bool(o["wheel"].get(w) or o["vehicle"])
                             for w in names}
        guard = getattr(self.ctl, "guard", None)
        if guard is not None and hasattr(guard, "set_ground") and o.get("ground"):
            r = self.geo.wheel_radius
            guard.set_ground({f"{w}_drive": v / r for w, v in o["ground"].items()})

    def _publish_slip(self):
        o = self.slip_out
        if o is None:
            return
        self.slip_pub.publish(String(data=json.dumps({
            "any": o["any"], "vehicle": o["vehicle"], "stuck": o["stuck"],
            "wheel": o["wheel"], "v_ref": list(o["v_ref"]), "v_wheels": list(o["v_wheels"]),
            "accel_mismatch": o["accel_mismatch"],
            "resid": {k: round(v, 4) for k, v in o["resid"].items()},
            "ratio": {k: round(v, 3) for k, v in o["ratio"].items()},
            "ground": {k: round(v, 3) for k, v in o.get("ground", {}).items()}})))

    @property
    def slipping(self):
        return bool(self.slip_on and self.slip_out is not None and self.slip_out["any"])

    def on_imu(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        dt = None if self.imu_t_prev is None else t - self.imu_t_prev
        self.imu_t_prev = t
        self.imu_time = self.get_clock().now()
        v_body = None
        names = self.geo.names
        if all(f"{w}_steer" in self.pos and f"{w}_drive" in self.vel for w in names):
            vx, vy, _ = body_twist_from_wheels(
                self.geo, [self.pos[f"{w}_steer"] for w in names],
                [self.vel[f"{w}_drive"] for w in names])
            v_body = (vx, vy)
        self.v_body = v_body
        a, w = msg.linear_acceleration, msg.angular_velocity
        if dt is None:
            dt = 0.01                  # first sample only initialises the estimator
        if dt <= 0.0 or dt > 0.5:
            return
        if self.slip_on:
            self._slip_update(dt, (w.x, w.y, w.z), (a.x, a.y, a.z))
        self.slope_est.update(dt, (w.x, w.y, w.z), (a.x, a.y, a.z), v_body=v_body,
                              slipping=self.slipping)

    def _slope_terms(self, dt):
        fresh = self.imu_time is not None and self._age(self.imu_time) < self.imu_timeout
        g = self.slope_est.g if (fresh and self.slope_est.ready) else None
        angles = {w: self.pos.get(f"{w}_steer") for w in self.geo.names}
        out = self.slope_ff.compute(g, angles, dt)    # g None -> ramps to 0
        return {f"{w}_drive": u for w, u in out.items()}

    def _slope_learn(self, dt, u):
        if not (self.slope_learn and self.slope_est.ready and self.v_body is not None):
            return
        names = self.geo.names
        parked = all(abs(self.setpoints.get(f"{w}_drive", 0.0)) < 1e-3 for w in names)
        steer = {w: self.pos[f"{w}_steer"] for w in names if f"{w}_steer" in self.pos}
        duty = {w: u[f"{w}_drive"] for w in names if f"{w}_drive" in u}
        if self.slope_cal.update(dt, parked, math.hypot(*self.v_body), self.slope_est.g,
                                 steer, duty, slipping=self.slipping):
            self.slope_pending = True
        # Apply a learned value only once the rover moves again: changing the feedforward
        # while parked makes the integrators re-settle and the rover creep (Unity: 0.9 cm).
        if getattr(self, "slope_pending", False) and not parked:
            self.slope_pending = False
            c = self.slope_ff.cfg
            old = (c.k_slope, c.cg_height)
            c.k_slope, c.cg_height = self.slope_cal.k, self.slope_cal.h
            m = self.slope_cal.last
            self.get_logger().info(
                f"slope_ff learned (parked on {math.degrees(math.asin(m['sin'])):.1f} deg): "
                f"measured k {m['k']:.3f} h {m['h'] if m['h'] is not None else float('nan'):.3f}"
                f" -> k_slope {old[0]:.3f} -> {c.k_slope:.3f}, cg_height {old[1]:.3f} -> "
                f"{c.cg_height:.3f}")

    def _publish_slope_diag(self):
        if not self.slope_on:
            return
        d = {"ready": self.slope_est.ready, "trust": self.slope_est.trust,
             "duty": self.slope_extra, "k_slope": self.slope_ff.cfg.k_slope,
             "cg_height": self.slope_ff.cfg.cg_height, "learned": self.slope_cal.n_updates}
        if self.slope_est.ready:
            pitch, roll = self.slope_est.pitch_roll()
            d.update(pitch_deg=math.degrees(pitch), roll_deg=math.degrees(roll),
                     g=list(self.slope_est.g), a_own=list(self.slope_est.a_own))
        self.slope_pub.publish(String(data=json.dumps(d)))

    # -- params ------------------------------------------------------------
    def _param(self, name, default):
        if not self.has_parameter(name):
            self.declare_parameter(name, default)
        return self.get_parameter(name).value

    def _resolve_gains(self):
        """-> (steer, drive, {joint: override}) from the current parameters."""
        steer = self._gains("steer", PIDGains(kp=3.0, ki=1.0, kd=0.1, i_limit=0.3,
                                              d_filter_tau=0.01, deadzone=0.002))
        drive = self._gains("drive", PIDGains(kp=0.3, ki=1.0, kv=0.0625, ks=0.03,
                                              i_limit=0.5, hold_i_limit=0.3))
        overrides = {}
        for j in self.geo.joints:
            if self.get_parameters_by_prefix(j):
                overrides[j] = self._gains(j, steer if j.endswith("_steer") else drive)
        return steer, drive, overrides

    def _is_gain_param(self, name):
        head, _, field = name.rpartition(".")
        return field in GAIN_FIELDS and head in (["steer", "drive"] + list(self.geo.joints))

    def _check_params(self, params):
        for prm in params:
            if not self._is_gain_param(prm.name):
                continue
            v = prm.value
            if isinstance(v, bool) or not isinstance(v, (int, float)):
                if prm.name.endswith(".hold_i_limit") and v is None:
                    continue
                return SetParametersResult(successful=False,
                                           reason=f"{prm.name} must be a number")
            if not math.isfinite(float(v)) or float(v) < 0.0:
                return SetParametersResult(successful=False,
                                           reason=f"{prm.name}={v}: must be finite and >= 0")
        return SetParametersResult(successful=True)

    def _apply_params(self, params):
        if not any(self._is_gain_param(prm.name) for prm in params):
            return
        steer, drive, overrides = self._resolve_gains()
        if self.eso_loops != "none":
            ks = float(self._param("eso.ki_scale", 0.25))
            if self.eso_loops in ("drive", "all"):
                drive = dataclasses.replace(drive, ki=drive.ki * ks)
            if self.eso_loops in ("steer", "all"):
                steer = dataclasses.replace(steer, ki=steer.ki * ks)
            for j in list(overrides):
                kind = j.rsplit("_", 1)[-1]
                if self.eso_loops in (kind, "all"):
                    overrides[j] = dataclasses.replace(overrides[j], ki=overrides[j].ki * ks)
        for j in self.geo.joints:
            base = steer if j.endswith("_steer") else drive
            if j in self.adrc_joints:
                continue                 # runs ADRC, not a PID: PID gains don't apply
            self.ctl.set_gains(j, dataclasses.replace(overrides.get(j, base)))
        cfg = json.dumps(self.ctl.config())
        self.gains_pub.publish(String(data=cfg))
        if self.remote:
            self.cfg_msg = String(data=cfg)
            self.cfg_pub.publish(self.cfg_msg)
        self.get_logger().info("gains updated: " + ", ".join(sorted(
            {p.name for p in params if self._is_gain_param(p.name)})))

    def _gains(self, prefix, base: PIDGains):
        vals = dict(vars(base))
        got = self.get_parameters_by_prefix(prefix)
        for k in GAIN_FIELDS:
            if k in got and got[k].value is not None:
                vals[k] = float(got[k].value)
        return PIDGains(**vals)

    # -- inputs ------------------------------------------------------------
    def on_setpoints(self, msg):
        pos, vel, _ = C.joint_state_to_dicts(msg)
        sp = {j: pos[j] for j in self.geo.steer_joints if j in pos}
        sp.update({j: vel[j] for j in self.geo.drive_joints if j in vel})
        self.sp_rates = {j: vel[j] for j in self.geo.steer_joints if j in vel}
        self.setpoints, self.sp_time = sp, self.get_clock().now()

    def on_feedback(self, pos, vel, present, st, _msg):
        self.pos.update(pos)
        self.vel.update(vel)
        # Motor current sensors (WheelFeedback steer_current / drive_current, A; NaN = none):
        # the CBF filter's heat rule uses them instead of its estimate while they are fresh.
        guard = getattr(self.ctl, "guard", None)
        mods = getattr(_msg, "modules", None)
        if mods and guard is not None and hasattr(guard, "set_measured"):
            cur = {}
            for m in mods:
                for kind in ("steer", "drive"):
                    a = getattr(m, f"{kind}_current", float("nan"))
                    if math.isfinite(a):
                        cur[f"{m.wheel}_{kind}"] = a
            if cur:
                guard.set_measured(cur)
        now = self.get_clock().now()
        for j in present:
            self.fb_time[j] = now
        self.fb_stamp = st if (st.sec or st.nanosec) else None
        if self.sync and not self.remote:
            self.step(from_feedback=True)

    def on_estop(self, msg):
        self.estop = msg.data
        self.get_logger().warn(f"e-stop {'ENGAGED' if self.estop else 'released'}")

    def on_arm(self, req, resp):
        self.armed = req.data
        self.ctl.reset()
        resp.success, resp.message = True, f"armed={self.armed}"
        self.get_logger().info(resp.message)
        return resp

    # -- loop --------------------------------------------------------------
    def _age(self, t):
        return float("inf") if t is None else (self.get_clock().now() - t).nanoseconds * 1e-9

    def step(self, from_feedback=False):
        if self.estop:
            state = "estop"
        elif not self.armed:
            state = "disarmed"
        elif max(self._age(self.fb_time.get(j)) for j in self.geo.joints) > self.fb_timeout:
            # Every one of the 8 joints must be fresh: one dead wheel stops all of them.
            state = "feedback_stale"
        elif self._age(self.sp_time) > self.sp_timeout:
            state = "setpoints_stale"
        else:
            state = "running"
        if state != self.state:
            text = f"controller state: {self.state} -> {state}"
            if state == "running":
                self.get_logger().info(text)
                self.ctl.reset()       # fresh integrators every time we (re)start
                if self.slope_on:
                    self.slope_ff.reset()
                self.last_ctl_time = None
            else:
                self.get_logger().warn(text)
            self.state = state

        if self.remote:
            self.en_pub.publish(Bool(data=state == "running"))
            return
        if state == "running":
            dt = self.dt
            if self.sync:
                if not from_feedback:
                    return             # hold u until the next measurement
                now = (self.fb_stamp.sec + self.fb_stamp.nanosec * 1e-9) \
                    if self.fb_stamp is not None else self.get_clock().now().nanoseconds * 1e-9
                if self.last_ctl_time is not None:
                    dt = min(self.sync_max_dt, max(1e-3, now - self.last_ctl_time))
                self.last_ctl_time = now
            if self.slope_on:
                self.slope_extra = self._slope_terms(dt)
            u = self.ctl.update(self.setpoints, self.pos, self.vel, dt, self.sp_rates,
                                extra=self.slope_extra if self.slope_on else None)
            if self.slope_on:
                self._slope_learn(dt, u)
        else:
            u = {j: 0.0 for j in self.geo.joints}
        self.last_u = u
        names = self.geo.joints
        stamp = self.fb_stamp if (from_feedback and self.fb_stamp is not None) \
            else self.get_clock().now().to_msg()
        self.eff_pub.publish(C.make_joint_state(stamp, names,
                                                effort=[u.get(j, 0.0) for j in names]))

    def publish_diag(self):
        self._publish_slope_diag()
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        top = DiagnosticStatus(name="mobility/controller", hardware_id="mobility")
        top.level = DiagnosticStatus.OK if self.state == "running" else DiagnosticStatus.WARN
        top.message = self.state
        top.values = [KeyValue(key="armed", value=str(self.armed)),
                      KeyValue(key="estop", value=str(self.estop))]
        arr.status.append(top)
        if getattr(self.ctl, "alarm", None) is not None:
            a = self.ctl.alarm
            arr.status.append(DiagnosticStatus(
                name="mobility/drive_overload", hardware_id="mobility",
                level=DiagnosticStatus.ERROR,
                message=f"{a['state']}: {a['reason']}"))
        for j, (err, u, sat) in self.ctl.status().items():
            st = DiagnosticStatus(name=f"mobility/{j}", hardware_id="mobility")
            st.level = DiagnosticStatus.WARN if sat and self.state == "running" \
                else DiagnosticStatus.OK
            st.message = "saturated" if sat else "ok"
            st.values = [KeyValue(key="setpoint", value=f"{self.setpoints.get(j, 0.0):.4f}"),
                         KeyValue(key="error", value=f"{err:.4f}"),
                         KeyValue(key="effort", value=f"{self.last_u.get(j, 0.0):.3f}")]
            arr.status.append(st)
        self.diag_pub.publish(arr)

    def on_shutdown(self):
        if self.remote:
            self.en_pub.publish(Bool(data=False))
            return
        names = self.geo.joints
        self.eff_pub.publish(C.make_joint_state(self.get_clock().now().to_msg(), names,
                                                effort=[0.0] * len(names)))


def main():
    C.run(WheelControllerNode)


if __name__ == "__main__":
    main()
