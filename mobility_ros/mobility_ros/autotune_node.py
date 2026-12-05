#!/usr/bin/python3
"""Bounded model-based PID autotuner for the 8 wheel loops (docs/PID_AUTOTUNING.md).

Runs instead of swerve_kinematics (launch arg autotune:=true): it is the only publisher of
/mobility/wheel_setpoints while it runs. wheel_controller keeps running the loops with its
current gains and keeps all of its safety logic (arm, e-stop, freshness, watchdog); this
node only chooses setpoints, logs what happens, and changes gains through parameters.

  wait      feedback for all 8 joints and controller state "running" (arm the real rover)
  precheck  hold still: measure the noise of every joint
  drive_id  4 drive wheels: +a/-a speed steps (steer held at 0)
  steer_id  4 steer joints: +a/-a ramps at two rates (drive held at 0)
  fit       per joint, in a background thread (setpoints keep flowing):
            fit -> SIMC -> gate (mobility_core.tuning), wheel consistency check
  apply     set_parameters_atomically on wheel_controller (per-joint overrides, bumpless)
  verify    one move per loop kind on the real plant; a tuned joint that oscillates,
            overshoots or saturates rolls back every joint of that kind
  done      report JSON + candidate YAML in output_dir, exit 0

Abort at any point (e-stop, controller leaves "running", tracking error or saturation
beyond the limits, time cap) -> setpoints to 0, applied gains rolled back, exit 1.

Sub: /mobility/joint_states, /mobility/effort_cmd, /mobility/diagnostics, /mobility/estop,
     /mobility/controller_gains (resolved gains from wheel_controller)
Pub: /mobility/wheel_setpoints, /mobility/autotune/status (String)
"""
import dataclasses
import datetime
import json
import math
import os
import threading

import numpy as np
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String

from mobility_core import PIDGains
from mobility_core.tuning import pipeline, sysid, validate

from mobility_core.dynamic import k_slope_from_fit

from . import common as C

TUNED_FIELDS = ("kp", "ki", "kd", "kv", "ks", "kr", "ref_delay", "ref_tau", "kf", "kf_band",
                "sp_K", "sp_tau", "sp_delay")


def _nested(node, prefix):
    """Parameters under `prefix.` as a plain dict (one level)."""
    return {k: v.value for k, v in node.get_parameters_by_prefix(prefix).items()}


class Log:
    """Time-stamped samples per joint: u (effort), y (main quantity), r (rate)."""

    def __init__(self, joints):
        # u, y, r: the signals the tuner fits. uc, yr, rr: the ROS-side command and feedback,
        # logged as well when u/y come from another clock (link measurement, see below).
        self.d = {j: {"u": [], "y": [], "r": [], "uc": [], "yr": [], "rr": []}
                  for j in joints}

    def add(self, j, key, t, v):
        self.d[j][key].append((t, v))

    def window(self, j, key, t0, t1):
        s = [(t, v) for t, v in self.d[j][key] if t0 <= t <= t1]
        if not s:
            return np.array([]), np.array([])
        t, v = zip(*s)
        return np.array(t), np.array(v)


class AutotuneNode(Node):
    def __init__(self):
        super().__init__("autotune", allow_undeclared_parameters=True,
                         automatically_declare_parameters_from_overrides=True)
        self.geo = C.declare_geometry(self)
        p = lambda n, d: C.param(self, n, d)  # noqa: E731
        self.Ts = 1.0 / float(p("update_rate", 100.0))
        self.apply_gains = bool(p("apply", True))
        self.do_verify = bool(p("verify", True))
        self.loops = [x for x in p("loops", ["drive", "steer"]) if x in pipeline.KINDS]
        self.max_duration = float(p("max_duration", 90.0))
        self.wait_timeout = float(p("wait_timeout", 30.0))
        self.precheck_time = float(p("precheck_time", 2.0))
        self.sat_abort_time = float(p("sat_abort_time", 0.5))
        self.consistency_tol = float(p("consistency_tol", 0.3))
        # On the ground the chassis couples the 4 drive wheels rigidly: one wheel's duty
        # barely changes its own speed. Identify the common mode (mean duty -> mean speed,
        # what moves the rover) and give all 4 the same gains. Steer stays per joint.
        self.drive_common = bool(p("drive_common_mode", True))
        # Before applying, run the verification move with the CURRENT gains too. New gains
        # that miss the absolute limits still pass if they are no worse than the old ones on
        # the same move: a plant that is rough by itself (Unity's faceted wheel hulls, real
        # terrain) would otherwise fail any gains.
        self.verify_baseline = bool(p("verify_baseline", True))
        # Steering ESO add-on gate on the fitted models: report only (never applied).
        self._p_eso_gate = bool(p("eso_gate", True))
        self.baseline = {}                 # joint -> metrics of the move with the old gains
        self.baseline_queue = []
        self.domain = str(p("domain", "unknown"))
        out = str(p("output_dir", "")) or os.path.expanduser("~/.ros/mobility_autotune")
        self.output_dir = out
        self.controller = str(p("controller_node", "wheel_controller"))
        params = {"gate": _nested(self, "gate"), "drive": _nested(self, "drive"),
                  "steer": _nested(self, "steer")}
        self.settings = {lp: pipeline.loop_settings(params, lp) for lp in self.loops}
        for lp in self.loops:
            self.settings[lp][0].Ts = self.Ts

        self.joints = list(self.geo.joints)
        self.kind_joints = {"drive": list(self.geo.drive_joints),
                            "steer": list(self.geo.steer_joints)}
        self.log = Log(self.joints)
        self.last_fb = {}
        self.state_ctl = None              # wheel_controller state from diagnostics
        self.estop = False
        self.gains0 = None                 # {joint: PIDGains} before we changed anything
        self.applied = {}                  # {joint: PIDGains} we set
        self.results = {}
        self.sigma = {}
        self.events = []
        self.exit_code = None
        self.aborting = None
        self.foreign = {"u": False, "y": False}   # signal stamped on a non-ROS clock?
        self.clock_offset = float("inf")           # ROS time - foreign stamp (min seen)
        self.arrivals = {"u": [], "y": []}         # (ROS arrival, foreign stamp) per message
        self.current_gains = {}            # latest /mobility/controller_gains
        self.done_loops = {}               # loop -> (t0, t1) of its identification run
        self.verify_queue = []
        self.pending_gains = {}
        self.rollback_note = None
        self.fit_error = None
        self.fit_inputs = {}               # joint -> resampled (u, y, base, sigma, rate)
        self.measured_jitter = 0.0

        self.sp_pub = self.create_publisher(JointState, C.SETPOINTS, 10)
        self.status_pub = self.create_publisher(String, "/mobility/autotune/status", 10)
        # Where u and y come from. Default: the controller's own output and the adapter's
        # feedback. Unity setpoint mode (the loops run inside Unity): the duty Unity applied
        # (/unity/controller_state) and Unity's joint states, both stamped with Unity's
        # physics time (a foreign clock, mapped to ROS time below).
        self.u_topic = str(p("u_topic", C.EFFORT_CMD))
        self.y_topic = str(p("y_topic", C.JOINT_STATES))
        self.create_subscription(JointState, self.y_topic, self.on_js, 50)
        self.create_subscription(JointState, self.u_topic, self.on_effort, 50)
        # When u/y are taken from the plant's side (Unity's applied duty and stamped joint
        # states), also log what ROS sent and what the controller saw. Comparing the two
        # fits gives the link delay; arrival - stamp gives the feedback jitter
        # (tools/autotune_link.py).
        # Feedback jitter: a stamped feedback topic (Unity: /unity/joint_states; rover: the
        # stamped encoder data once the elec side provides it). arrival - stamp of each
        # message, minus the smallest, is how late it is; its p95 during identification goes
        # into the gate's robustness check (gate.jitter). "" = not measured.
        self.jitter_topic = str(p("jitter_topic", ""))
        self.jitter_samples = []           # (ROS arrival, stamp)
        if self.jitter_topic:
            self.create_subscription(JointState, self.jitter_topic, self.on_jitter_msg, 50)
        if self.u_topic != C.EFFORT_CMD:
            self.create_subscription(JointState, C.EFFORT_CMD, self.on_effort_ros, 50)
        if self.y_topic != C.JOINT_STATES:
            self.create_subscription(JointState, C.JOINT_STATES, self.on_js_ros, 50)
        self.create_subscription(DiagnosticArray, C.DIAGNOSTICS, self.on_diag, 10)
        self.create_subscription(Bool, C.ESTOP, self.on_estop, C.STATE_SUB)
        self.create_subscription(String, C.CONTROLLER_GAINS, self.on_gains, C.LATCHED)
        self.params = AsyncParameterClient(self, self.controller)

        self.t_start = self.now()
        self.phase = None
        self.enter("wait")
        self.create_timer(self.Ts, self.tick)
        self.get_logger().info(
            f"autotune up: loops={self.loops} apply={self.apply_gains} verify={self.do_verify}"
            f" -> {self.output_dir}")

    # -- io ---------------------------------------------------------------------------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def stamp(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def sample_time(self, msg, sig):
        """Sample time of msg in the signal's own clock. A stamp far from ROS time comes
        from another clock (Unity physics): remember the smallest arrival - stamp offset
        seen, which win() uses to place those samples on the ROS timeline."""
        now = self.now()
        st = self.stamp(msg)
        if st == 0.0:
            self.foreign[sig] = False
            return now
        if abs(now - st) > 5.0:
            self.foreign[sig] = True
            self.clock_offset = min(self.clock_offset, now - st)
            self.arrivals[sig].append((now, st))
        else:
            self.foreign[sig] = False
        return st

    def win(self, j, key, t0, t1):
        """Samples of joint j, signal key ('u', 'y', 'r'), in ROS time [t0, t1]."""
        sig = "u" if key == "u" else "y"
        if self.foreign.get(sig) and self.clock_offset < float("inf"):
            off = self.clock_offset
            t, v = self.log.window(j, key, t0 - off, t1 - off)
            return t + off, v
        return self.log.window(j, key, t0, t1)

    def on_js(self, msg):
        t = self.sample_time(msg, "y")
        pos, vel, _ = C.joint_state_to_dicts(msg)
        for j in self.joints:
            if j.endswith("_steer"):
                if j in pos:
                    self.log.add(j, "y", t, pos[j])
                    self.last_fb[j] = self.now()
                if j in vel:
                    self.log.add(j, "r", t, vel[j])
            elif j in vel:
                self.log.add(j, "y", t, vel[j])
                self.last_fb[j] = self.now()

    def on_jitter_msg(self, msg):
        st = self.stamp(msg)
        if st != 0.0:
            self.jitter_samples.append((self.now(), st))

    def measure_jitter(self):
        """p95 lateness (s) of the jitter_topic samples that arrived during identification."""
        if not self.jitter_samples or not self.done_loops:
            return 0.0
        a = np.array(self.jitter_samples)
        late = a[:, 0] - a[:, 1]
        late = late - late.min()
        sel = np.zeros(len(a), dtype=bool)
        for t0, t1 in self.done_loops.values():
            sel |= (a[:, 0] >= t0) & (a[:, 0] <= t1)
        if sel.sum() < 20:
            return 0.0
        return float(np.percentile(late[sel], 95))

    def on_effort_ros(self, msg):
        t = self.stamp(msg) or self.now()
        _, _, eff = C.joint_state_to_dicts(msg)
        for j in self.joints:
            if j in eff:
                self.log.add(j, "uc", t, eff[j])

    def on_js_ros(self, msg):
        t = self.stamp(msg) or self.now()
        pos, vel, _ = C.joint_state_to_dicts(msg)
        for j in self.joints:
            if j.endswith("_steer"):
                if j in pos:
                    self.log.add(j, "yr", t, pos[j])
                if j in vel:
                    self.log.add(j, "rr", t, vel[j])
            elif j in vel:
                self.log.add(j, "yr", t, vel[j])

    def on_effort(self, msg):
        t = self.sample_time(msg, "u")
        _, _, eff = C.joint_state_to_dicts(msg)
        for j in self.joints:
            if j in eff:
                self.log.add(j, "u", t, eff[j])

    def on_diag(self, msg):
        for st in msg.status:
            if st.name == "mobility/controller":
                self.state_ctl = st.message

    def on_estop(self, msg):
        self.estop = bool(msg.data)

    def on_gains(self, msg):
        try:
            cfg = json.loads(msg.data)
        except ValueError:
            return
        fields = {f.name for f in dataclasses.fields(PIDGains)}
        g = {}
        for row in cfg.get("joints", []):
            vals = {k: v for k, v in row.items() if k in fields}
            if vals.get("hold_i_limit", 0.0) is not None and vals.get("hold_i_limit", 0.0) < 0:
                vals["hold_i_limit"] = None
            g[row["name"]] = PIDGains(**vals)
        self.current_gains = g
        if self.gains0 is None and g:
            self.gains0 = {j: dataclasses.replace(v) for j, v in g.items()}

    def publish_setpoints(self, steer=None, drive=None, steer_rate=None):
        steer = steer or {}
        drive = drive or {}
        steer_rate = steer_rate or {}
        sj, dj = self.geo.steer_joints, self.geo.drive_joints
        nan = float("nan")
        msg = C.make_joint_state(
            self.get_clock().now().to_msg(), self.joints,
            position=[steer.get(j, 0.0) for j in sj] + [nan] * len(dj),
            velocity=[steer_rate.get(j, 0.0) for j in sj] + [drive.get(j, 0.0) for j in dj])
        self.sp_pub.publish(msg)

    def status(self, text, warn=False):
        # Separate call sites: rclpy refuses one call site logging at two severities.
        if warn:
            self.get_logger().warning(text)
        else:
            self.get_logger().info(text)
        self.events.append((round(self.now() - self.t_start, 2), text))
        self.status_pub.publish(String(data=text))

    # -- phases -------------------------------------------------------------------------
    def enter(self, phase, **kw):
        self.phase = phase
        self.t_phase = self.now()
        self.phase_kw = kw
        self.sat_since = {}
        self.err_since = {}
        if phase not in ("wait",):
            self.status(f"phase: {phase}")

    def elapsed(self):
        return self.now() - self.t_phase

    def fresh(self):
        now = self.now()
        return all(now - self.last_fb.get(j, -1e9) < 0.3 for j in self.joints)

    def tick(self):
        if self.exit_code is not None:
            return
        try:
            if not self.aborting:
                if self.now() - self.t_start > self.max_duration and self.phase != "wait":
                    return self.abort(f"time cap of {self.max_duration:.0f} s exceeded")
                if self.estop and self.phase != "wait":
                    return self.abort("e-stop engaged")
            getattr(self, f"_{self.phase}")()
        except SystemExit:
            raise
        except Exception as e:  # noqa: BLE001 - never leave unverified gains behind
            self.get_logger().error(f"autotune crashed in phase {self.phase}: "
                                    f"{type(e).__name__}: {e}")
            if self.aborting:
                self.finish(f"{self.aborting}; then crashed: {e}", code=1)
            self.abort(f"internal error in phase {self.phase}: {type(e).__name__}: {e}")

    def _wait(self):
        self.publish_setpoints()            # zeros keep the controller's setpoints fresh
        if self.fresh() and self.state_ctl == "running" and self.gains0:
            self.t_start = self.now()       # the time cap counts from here
            self.enter("precheck")
        elif self.elapsed() > self.wait_timeout:
            self.abort(f"no feedback / controller not running after {self.wait_timeout:.0f}"
                       f" s (state={self.state_ctl}, fresh={self.fresh()}, "
                       f"gains={'yes' if self.gains0 else 'no'}). Arm the controller?")

    def _precheck(self):
        self.publish_setpoints()
        if not self.guard():
            return
        if self.elapsed() < self.precheck_time:
            return
        t1 = self.now()
        t0 = t1 - self.precheck_time + 0.5
        for j in self.joints:
            _, y = self.win(j, "y", t0, t1)
            self.sigma[j] = float(np.std(np.unwrap(y) if j.endswith("_steer") else y)) \
                if len(y) > 5 else 0.0
        self.status("noise at rest: " + ", ".join(f"{j} {v:.4f}" for j, v in
                                                  self.sigma.items()))
        self.next_id()

    def next_id(self):
        todo = [lp for lp in ("drive", "steer") if lp in self.loops
                and lp not in self.done_loops]
        if todo:
            lp = todo[0]
            cfg, exc = self.settings[lp]
            sp, rt = pipeline.excitation_program(lp, exc, self.Ts)
            self.enter("excite", loop=lp, sp=sp, rt=rt, purpose="id",
                       limit=float(exc["max_track_error"]))
        else:
            self.start_fit()

    def _excite(self):
        kw = self.phase_kw
        lp, sp, rt = kw["loop"], kw["sp"], kw["rt"]
        k = int(self.elapsed() / self.Ts)
        if k >= len(sp):
            self.publish_setpoints()
            window = (self.t_phase, self.now())
            if kw["purpose"] == "id":
                self.done_loops[lp] = window
                self.next_id()
            elif kw["purpose"] == "baseline":
                self.finish_baseline(lp, window)
            else:
                self.finish_verify(lp, window)
            return
        joints = self.kind_joints[lp]
        val = {j: float(sp[k]) for j in joints}
        if lp == "drive":
            self.publish_setpoints(drive=val)
        else:
            self.publish_setpoints(steer=val, steer_rate={j: float(rt[k]) for j in joints})
        self.guard(lp, val, kw["limit"])

    def guard(self, loop=None, sp=None, limit=None):
        """Abort conditions while the plant is being moved. -> False if aborted."""
        if self.state_ctl != "running":
            if self.elapsed() > 0.5:
                self.abort(f"controller state is {self.state_ctl!r}, not running")
                return False
        if not self.fresh():
            self.abort("feedback went stale")
            return False
        now = self.now()
        for j in (self.kind_joints[loop] if loop else self.joints):
            u = self.log.d[j]["u"][-1][1] if self.log.d[j]["u"] else 0.0
            if abs(u) >= 0.98:
                self.sat_since.setdefault(j, now)
                if now - self.sat_since[j] > self.sat_abort_time:
                    self.abort(f"{j} saturated for > {self.sat_abort_time} s")
                    return False
            else:
                self.sat_since.pop(j, None)
            if sp is not None and self.log.d[j]["y"]:
                y = self.log.d[j]["y"][-1][1]
                e = abs(sp[j] - y)
                if loop == "steer":
                    e = abs(math.remainder(sp[j] - y, 2 * math.pi))
                if e > limit:
                    self.err_since.setdefault(j, now)
                    if now - self.err_since[j] > 0.5:
                        self.abort(f"{j} tracking error {e:.2f} > {limit} for > 0.5 s")
                        return False
                else:
                    self.err_since.pop(j, None)
        return True

    # -- fit (background thread) ------------------------------------------------------------
    def start_fit(self):
        self.enter("fit")
        self.fit_thread = threading.Thread(target=self.run_fits, daemon=True)
        self.fit_thread.start()

    def run_fits(self):
        try:
            res = {}
            jit = self.measure_jitter()
            self.measured_jitter = jit
            for cfg, _ in self.settings.values():
                cfg.jitter = jit
            for lp, (t0, t1) in self.done_loops.items():
                cfg, _ = self.settings[lp]
                kind = pipeline.KINDS[lp]
                if lp == "drive" and self.drive_common:
                    res.update(self.tune_drive_common(cfg, t0, t1))
                    continue
                for j in self.kind_joints[lp]:
                    res[j] = self.tune_joint(j, kind, cfg, t0, t1)
            per_joint = [r for j, r in res.items()
                         if not (self.drive_common and j in self.kind_joints["drive"])]
            flags = pipeline.consistency(per_joint, self.consistency_tol)
            for j, why in flags.items():
                r = res[j]
                if r.accepted:
                    r.accepted = False
                r.reasons.append(f"inconsistent with the other wheels: {why} "
                                 "(check this wheel's hardware)")
            # Gain bound relative to the current gains: a joint refused only by its upper
            # limit gets a second chance (up to bound_hi_consistent x) when its model agrees
            # with the other wheels and fits very well. Poor defaults should not block good
            # gains; a garbage identification rarely agrees with three other wheels.
            for r in per_joint:
                j = r.joint
                cfg = self.settings["steer" if j.endswith("_steer") else "drive"][0]
                if (j in flags or r.accepted or r.model is None or j not in self.fit_inputs
                        or r.model.r2 < cfg.r2_consistent
                        or not pipeline.only_upper_bound_failed(r)):
                    continue
                u, y, base, sigma, rate = self.fit_inputs[j]
                r2 = pipeline.tune_loop(j, r.kind, u, y, base, pipeline.relaxed(cfg), sigma,
                                        rate)
                if r2.accepted:
                    r2.metrics["bound"] = (f"relaxed to {cfg.bound_hi_consistent:g} x "
                                           "(consistent with the other wheels, R2 "
                                           f"{r2.model.r2:.2f})")
                    self.status(f"{j}: accepted with the relaxed gain bound "
                                f"({r2.metrics['bound']})")
                    res[j] = r2
            self.results = res
        except Exception as e:  # noqa: BLE001 - reported, then abort from the timer
            self.fit_error = f"{type(e).__name__}: {e}"

    def tune_joint(self, j, kind, cfg, t0, t1):
        tu, u = self.win(j, "u", t0, t1)
        ty, y = self.win(j, "y", t0, t1)
        if len(tu) < 50 or len(ty) < 50:
            return pipeline.TuneResult(joint=j, kind=kind, accepted=False,
                                       reasons=["too few logged samples"])
        grid = sysid.make_grid(tu, ty, self.Ts)
        ug, yg = sysid.resample(tu, u, grid), sysid.resample(ty, y, grid)
        rg = None
        if kind == "integrating":
            yg = np.unwrap(yg)
            tr, r = self.win(j, "r", t0, t1)
            if len(tr) >= 50:
                rg = sysid.resample(tr, r, grid)
        base = self.gains0[j]
        self.fit_inputs[j] = (ug, yg, base, self.sigma.get(j, 0.0), rg)
        return pipeline.tune_loop(j, kind, ug, yg, base, cfg, self.sigma.get(j, 0.0), rg)

    def tune_drive_common(self, cfg, t0, t1):
        """One model for the 4 drive wheels: mean duty -> mean speed (common mode)."""
        joints = self.kind_joints["drive"]
        series = {}
        for j in joints:
            tu, u = self.win(j, "u", t0, t1)
            ty, y = self.win(j, "y", t0, t1)
            if len(tu) < 50 or len(ty) < 50:
                return {jj: pipeline.TuneResult(joint=jj, kind="fopdt", accepted=False,
                                                reasons=[f"too few logged samples ({j})"])
                        for jj in joints}
            series[j] = (tu, u, ty, y)
        lo = max(max(s[0][0], s[2][0]) for s in series.values())
        hi = min(min(s[0][-1], s[2][-1]) for s in series.values())
        grid = np.arange(lo, hi, self.Ts)
        U = np.array([sysid.resample(s[0], s[1], grid) for s in series.values()])
        Y = np.array([sysid.resample(s[2], s[3], grid) for s in series.values()])
        u_mean, y_mean = U.mean(axis=0), Y.mean(axis=0)
        # Wheels fighting each other: duty spread around the mean while all turn together.
        fight = float(np.mean(np.abs(U - u_mean), axis=1).max())
        sigma = float(np.mean([self.sigma.get(j, 0.0) for j in joints]))
        r = pipeline.tune_loop("drive (common mode)", "fopdt", u_mean, y_mean,
                               self.gains0[joints[0]], cfg, sigma)
        r.metrics["wheel_duty_spread"] = fight
        if r.model is not None:
            # Rough slope-feedforward gain from the same common-mode fit (on the ground the
            # fit includes the rover's mass): k_slope = g / (r * K / tau). docs/DYNAMIC_PID.md
            k, why = k_slope_from_fit(r.model.K, r.model.tau, self.geo.wheel_radius, r.model.Ts)
            self.k_slope_fit = (k, why)
            if k is not None:
                r.metrics["k_slope_from_fit"] = k
                self.status(f"slope feedforward: k_slope ~ {k:.3f} from this fit ({why}); "
                            "valid only if the wheels carried the rover during the test")
        if fight > 0.05:
            self.status(f"drive wheels fight each other: duty spread up to {fight:.2f} around"
                        " the mean while turning together (independent integrators on a "
                        "rigid chassis)", warn=True)
        out = {}
        for j in joints:
            rj = pipeline.TuneResult(joint=j, kind="fopdt", accepted=r.accepted,
                                     model=r.model, tc_ratio=r.tc_ratio,
                                     reasons=list(r.reasons), metrics=dict(r.metrics))
            if r.gains is not None:
                rj.gains = dataclasses.replace(
                    self.gains0[j], **{f: getattr(r.gains, f) for f in TUNED_FIELDS})
            out[j] = rj
        return out

    def _fit(self):
        self.publish_setpoints()
        if self.fit_thread.is_alive():
            return
        if self.fit_error:
            return self.abort(f"fit crashed: {self.fit_error}")
        if self.jitter_topic:
            self.status(f"feedback jitter on {self.jitter_topic}: p95 "
                        f"{self.measured_jitter * 1e3:.0f} ms beyond the fastest sample "
                        "(added to the gate's perturbed delay)")
        for j, r in self.results.items():
            m = r.model
            desc = (f"K={m.K:.3g} tau={m.tau * 1e3:.0f}ms delay={m.theta * 1e3:.0f}ms "
                    f"R2={m.r2:.2f}") if m else "no model"
            if r.accepted:
                g = r.gains
                self.status(f"{j}: ACCEPT {desc} -> kp={g.kp:.4g} ki={g.ki:.4g} kd={g.kd:.4g}"
                            f" kv={g.kv:.4g} ks={g.ks:.4g} kr={g.kr:.4g} (tc_ratio "
                            f"{r.tc_ratio:g}, {r.metrics.get('ti_rule')}, Ms "
                            f"{r.metrics.get('ms', float('nan')):.2f})")
            else:
                self.status(f"{j}: REJECT {desc}: {'; '.join(r.reasons)}", warn=True)
        accepted = {j: r.gains for j, r in self.results.items() if r.accepted}
        if not accepted:
            return self.finish("no joint passed the gate; gains unchanged")
        if not self.apply_gains:
            return self.finish("apply: false -> gains NOT applied (identify-only run)")
        self.pending_gains = accepted
        if self.do_verify and self.verify_baseline:
            self.baseline_queue = [lp for lp in ("drive", "steer")
                                   if any(j in accepted for j in self.kind_joints[lp])]
            return self.baseline_next()
        self.set_gains(accepted, then="verify_next")

    def baseline_next(self):
        if not self.baseline_queue:
            return self.set_gains(self.pending_gains, then="verify_next")
        lp = self.baseline_queue.pop(0)
        cfg, _ = self.settings[lp]
        sp, rt = pipeline.verify_program(cfg, self.Ts)
        self.enter("settle", loop=lp, sp=sp, rt=rt, purpose="baseline")

    # -- apply / rollback ---------------------------------------------------------------
    def set_gains(self, gains, then):
        plist = []
        for j, g in gains.items():
            for f in TUNED_FIELDS:
                plist.append(Parameter(f"{j}.{f}", Parameter.Type.DOUBLE, float(getattr(g, f))))
        if not self.params.services_are_ready():
            self.params.wait_for_services(timeout_sec=2.0)
        self.pending = (self.params.set_parameters_atomically(plist), gains, then)
        self.enter("applying")

    def _applying(self):
        self.publish_setpoints()
        fut, gains, then = self.pending
        if not fut.done():
            if self.elapsed() > 5.0:
                self.abort("wheel_controller did not answer the parameter change")
            return
        res = fut.result()                  # SetParametersAtomically: one result for all
        # Trust what wheel_controller publishes, not only the service reply: another node
        # with the same name (Gazebo's ros2_control has an inactive "wheel_controller")
        # can answer the same service and refuse.
        landed = self.gains_match(gains)
        ok = landed or (res is not None and res.result.successful)
        if ok and not landed:
            if self.elapsed() < 2.0:
                return                      # reply came first; wait for the gains topic
            ok = False
        if not ok:
            why = res.result.reason if res is not None else "no response"
            if not landed and self.elapsed() < 2.0 and res is not None:
                return                      # maybe the other node answered; keep watching
            if then == "rolled_back":
                return self.finish(f"ROLLBACK FAILED: {why}", code=1)
            return self.abort(f"wheel_controller did not take the gains: {why}")
        if res is not None and not res.result.successful:
            self.status("a node named like the controller refused the change, but "
                        "wheel_controller applied it (duplicate node name?)", warn=True)
        if then == "rolled_back":
            for j in gains:
                self.applied.pop(j, None)
            return self.after_rollback()
        self.applied.update(gains)
        self.status(f"applied gains on {len(gains)} joints")
        if self.aborting:                   # abort arrived while the change was in flight
            return self.rollback(list(self.applied), "abort")
        self.verify_queue = [lp for lp in ("drive", "steer")
                             if any(j in gains for j in self.kind_joints[lp])]
        self.verify_next()

    def gains_match(self, gains, tol=1e-9):
        cur = self.current_gains
        for j, g in gains.items():
            c = cur.get(j)
            if c is None or any(abs(getattr(c, f) - getattr(g, f)) > tol
                                for f in TUNED_FIELDS):
                return False
        return True

    def rollback(self, joints, reason, then_finish=None):
        if not joints:
            if then_finish:
                self.finish(then_finish)
            return
        self.status(f"rolling back {sorted(joints)}: {reason}", warn=True)
        self.rollback_note = then_finish
        self.set_gains({j: self.gains0[j] for j in joints}, then="rolled_back")

    def after_rollback(self):
        if self.aborting:
            return self.finish(self.aborting, code=1)
        if self.rollback_note:
            return self.finish(self.rollback_note)
        self.verify_next()

    # -- verify -------------------------------------------------------------------------
    def verify_next(self):
        if not self.do_verify or not self.verify_queue:
            return self.finish("done")
        lp = self.verify_queue.pop(0)
        cfg, exc = self.settings[lp]
        sp, rt = pipeline.verify_program(cfg, self.Ts)
        self.enter("settle", loop=lp, sp=sp, rt=rt)

    def _settle(self):
        # Half a second parked before the verification move (lets the swap settle).
        self.publish_setpoints()
        if not self.guard():
            return
        if self.elapsed() >= 0.5:
            kw = self.phase_kw
            _, exc = self.settings[kw["loop"]]
            self.enter("excite", loop=kw["loop"], sp=kw["sp"], rt=kw["rt"],
                       purpose=kw.get("purpose", "verify"),
                       limit=float(exc["max_track_error"]))

    def measure_move(self, j, lp, window, sp):
        """Metrics of the verification move for joint j. -> (metrics, yg) or (None, None)."""
        cfg, _ = self.settings[lp]
        t0, t1 = window
        ty, y = self.win(j, "y", t0, t1)
        tu, u = self.win(j, "u", t0, t1)
        if len(ty) < 20 or len(tu) < 20:
            return None, None
        grid = t0 + np.arange(len(sp)) * self.Ts
        yg = sysid.resample(ty, y, grid)
        ug = sysid.resample(tu, u, grid)
        r = self.results.get(j)
        # Feedback lags the setpoint by the identified delay; compare like with like.
        d = r.model.delay_steps if r is not None and r.model else 0
        i0, i1 = validate.out_move_window(sp, cfg.verify_amp)
        i1 = min(len(sp), i1 + d)
        out_limit = r.gains.out_limit if r is not None and r.gains else 1.0
        m = validate.move_metrics(sp, yg, ug, self.Ts, cfg.verify_amp, i0, i1,
                                  band_abs=cfg.verify_band_abs, out_limit=out_limit)
        at = np.nonzero(np.isclose(sp, cfg.verify_amp))[0]
        m["hold_jitter"] = validate.hold_jitter(yg[at[0]:at[-1] + 1], self.Ts)
        return m, yg

    def finish_baseline(self, lp, window):
        sp = self.phase_kw["sp"]
        cfg, _ = self.settings[lp]
        for j in self.kind_joints[lp]:
            if j in self.pending_gains:
                m, _ = self.measure_move(j, lp, window, sp)
                if m is not None:
                    self.baseline[j] = m
                    self.status(f"baseline {j} (current gains): overshoot "
                                f"{m['overshoot'] * abs(cfg.verify_amp):.3g}, steady error "
                                f"{m['ss_err']:.3g}, flips {m['flips']}, IAE {m['iae']:.3g}")
        self.baseline_next()

    def finish_verify(self, lp, window):
        cfg, _ = self.settings[lp]
        sp = self.phase_kw["sp"]
        failed = []
        for j in self.kind_joints[lp]:
            r = self.results.get(j)
            if r is None or not r.accepted or j not in self.applied:
                continue
            m, yg = self.measure_move(j, lp, window, sp)
            if m is None:
                failed.append((j, "no data during verification"))
                continue
            band = max(cfg.verify_band_abs, 0.05 * abs(cfg.verify_amp))
            over = m["overshoot"] * abs(cfg.verify_amp)
            lim = cfg.overshoot_abs_max if cfg.overshoot_abs_max > 0 else \
                cfg.overshoot_max * abs(cfg.verify_amp)
            r.metrics.update({f"real_{k}": v for k, v in m.items()})
            pred = r.metrics.get("pred_overshoot", 0.0) * abs(cfg.verify_amp)
            r.metrics["model_mismatch"] = bool(abs(over - pred) > max(0.3 * lim, 0.3 * pred))
            why = []
            if m["flips"] > 4 and m["ss_err"] >= band:
                why.append(f"oscillates ({m['flips']} sign changes, error {m['ss_err']:.3g})")
            if over > 1.5 * lim:
                why.append(f"overshoot {over:.3g} > 1.5 x {lim:.3g}")
            if m["ss_err"] > 1.5 * band:
                why.append(f"steady error {m['ss_err']:.3g} > 1.5 x band {band:.3g}")
            if m["sat_frac"] > 0.2:
                why.append(f"saturated {100 * m['sat_frac']:.0f} % of the move")
            jit = m["hold_jitter"]
            if cfg.hold_jitter_max > 0.0:
                # Hunting while parked, measured as scripted_drive's hold test does. Only
                # meaningful when the sensor noise is far below the limit (noise adds path).
                r.metrics["real_hold_jitter"] = jit
                if self.sigma.get(j, 0.0) * 20 < cfg.hold_jitter_max:
                    # Warn above the limit; roll back only for clear hunting (3x, ~1 count of
                    # the 8-bit steering encoder): hunting at the sensor resolution happens
                    # with any integral action and needs a deadzone, not other gains.
                    if jit > 3.0 * cfg.hold_jitter_max:
                        why.append(f"hunts when parked: back-and-forth {jit:.4f} > 3 x "
                                   f"{cfg.hold_jitter_max}")
                    elif jit > cfg.hold_jitter_max:
                        self.status(f"{j}: parked back-and-forth {jit:.4f} rad exceeds "
                                    f"{cfg.hold_jitter_max} (sensor resolution? consider a "
                                    "larger steer deadzone)", warn=True)
                else:
                    r.metrics["hold_jitter_check"] = "skipped: sensor too noisy"
            b = self.baseline.get(j)
            if why and b is not None:
                b_over = b["overshoot"] * abs(cfg.verify_amp)
                no_worse = (m["iae"] <= 1.15 * b["iae"]
                            and over <= max(1.5 * lim, 1.2 * b_over)
                            and m["ss_err"] <= max(1.5 * band, 1.2 * b["ss_err"])
                            and m["sat_frac"] <= max(0.2, 1.2 * b["sat_frac"])
                            and (cfg.hold_jitter_max <= 0.0      # parked jitter: steer only
                                 or jit <= max(3.0 * cfg.hold_jitter_max,
                                               1.2 * b["hold_jitter"])))
                r.metrics.update({f"baseline_{k}": v for k, v in b.items()})
                if no_worse:
                    self.status(f"verify {j}: misses the absolute limits ({'; '.join(why)}) "
                                f"but is no worse than the previous gains on the same move "
                                f"(IAE {m['iae']:.3g} vs {b['iae']:.3g}): the roughness is the "
                                "plant's, accepted", warn=True)
                    r.metrics["verified"] = "no worse than previous gains"
                    continue
            self.status(f"verify {j}: overshoot {over:.3g} (predicted {pred:.3g}), steady "
                        f"error {m['ss_err']:.3g}, flips {m['flips']}"
                        + (f", IAE {m['iae']:.3g} vs {b['iae']:.3g} before" if b else "")
                        + f" -> {'FAIL: ' + '; '.join(why) if why else 'ok'}", warn=bool(why))
            if why:
                failed.append((j, "; ".join(why)))
                r.reasons.append("verification failed: " + "; ".join(why))
                r.metrics["verified"] = False
            else:
                r.metrics["verified"] = True
        if failed:
            joints = [j for j in self.kind_joints[lp] if j in self.applied]
            for j in joints:
                self.results[j].accepted = False
            return self.rollback(joints, f"{lp} verification failed on "
                                 f"{', '.join(j for j, _ in failed)}")
        self.verify_next()

    # -- end ----------------------------------------------------------------------------
    def abort(self, reason):
        if self.exit_code is not None or self.aborting:
            return
        self.status(f"ABORT: {reason}", warn=True)
        self.aborting = f"aborted: {reason}"
        self.publish_setpoints()
        if self.phase == "applying":
            return                          # _applying rolls back once the change lands
        if self.applied:
            self.rollback(list(self.applied), "abort")
        else:
            self.finish(self.aborting, code=1)

    def finish(self, summary, code=0):
        self.publish_setpoints()
        report = self.write_outputs(summary)
        self.status(f"FINISHED: {summary}. Report: {report}")
        self.exit_code = code
        raise SystemExit(code)

    def eso_suggestion(self):
        """Steering ESO add-on (docs/DYNAMIC_PID.md section 7d): run pipeline.eso_gate on
        each steer joint's accepted model and gains. Report only: nothing is applied. One
        shared setting (eso.steer.* is shared) is suggested only if every steer joint
        passes: median b0 and tau, the slowest observer, the smallest hold cap."""
        if "steer" not in self.settings or not bool(self._p_eso_gate):
            return None
        cfg = self.settings["steer"][0]
        per, why = {}, []
        for j in self.kind_joints["steer"]:
            r = self.results.get(j)
            if r is None or not r.accepted or r.model is None:
                why.append(f"{j}: no accepted PID")
                continue
            try:
                gte = pipeline.eso_gate(r.model, r.gains, cfg)
            except Exception as e:          # a report must never crash the tuner
                why.append(f"{j}: gate error {e}")
                continue
            per[j] = {k: gte[k] for k in ("accepted", "wo", "b0", "tau", "hold_band",
                                          "hold_cap", "ki_scale", "reasons")}
            per[j]["metrics"] = gte["metrics"]
            if not gte["accepted"]:
                why.append(f"{j}: " + "; ".join(gte["reasons"][:2]))
        out = dict(joints=per, suggested=None, why_not=why)
        if per and not why and len(per) == len(self.kind_joints["steer"]):
            v = list(per.values())
            out["suggested"] = dict(
                b0=float(np.median([x["b0"] for x in v])),
                tau=float(np.median([x["tau"] for x in v])),
                wo=float(min(x["wo"] for x in v)),
                hold_band=float(min(x["hold_band"] for x in v)),
                hold_cap=float(min(x["hold_cap"] for x in v)),
                ki_scale=float(v[0]["ki_scale"]))
            self.status("steering ESO add-on passes its gate on all steer joints: "
                        f"{out['suggested']} (report only, not applied)")
        elif per:
            self.status("steering ESO add-on not suggested: " + " | ".join(why))
        return out

    def write_outputs(self, summary):
        os.makedirs(self.output_dir, exist_ok=True)
        eso = self.eso_suggestion()
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        base = os.path.join(self.output_dir, f"autotune_{self.domain}_{stamp}")
        rep = dict(summary=summary, domain=self.domain, time=stamp,
                   apply=self.apply_gains, verify=self.do_verify,
                   noise=self.sigma, events=self.events,
                   feedback_jitter_p95_s=self.measured_jitter,
                   gains_before={j: {f: getattr(g, f) for f in TUNED_FIELDS}
                                 for j, g in (self.gains0 or {}).items()},
                   gains_active={j: {f: getattr(g, f) for f in TUNED_FIELDS}
                                 for j, g in self.applied.items()},
                   joints={j: r.to_dict() for j, r in self.results.items()},
                   k_slope_from_fit=getattr(self, "k_slope_fit", (None, "no common-mode fit")),
                   eso_steer=eso)
        with open(base + ".json", "w") as f:
            json.dump(rep, f, indent=2, default=float)
        # Raw samples (time, value) per joint and signal, for offline analysis and re-fits:
        # np.load(base + ".npz") -> keys "<joint>/<u|y|r>", arrays of shape (n, 2).
        raw = {f"{j}/{k}": np.array(v, dtype=float).reshape(-1, 2)
               for j, sig in self.log.d.items() for k, v in sig.items()}
        raw["phases"] = np.array([[*w] for w in self.done_loops.values()], dtype=float) \
            .reshape(-1, 2)
        # Samples of a signal on a foreign clock (Unity physics time) are stored raw; add
        # clock_offset to put them on the ROS timeline of "phases".
        raw["clock_offset"] = np.array([self.clock_offset if self.clock_offset < float("inf")
                                        else 0.0])
        raw["foreign"] = np.array([int(self.foreign["u"]), int(self.foreign["y"])])
        for sig in ("u", "y"):
            raw[f"arrivals_{sig}"] = np.array(self.arrivals[sig], dtype=float).reshape(-1, 2)
        np.savez_compressed(base + ".npz", **raw)
        good = {j: r for j, r in self.results.items() if r.accepted}
        if good:
            lines = [f"# autotune {stamp}, domain={self.domain}: {summary}",
                     "# Per-joint gains that passed the gate"
                     + (" and the verification step." if self.applied else
                        " (NOT applied or verified on the plant)."),
                     "# Use with extra_params:=<this file>, or copy into config/"
                     f"{self.domain}.yaml.", "wheel_controller:", "  ros__parameters:"]
            for j in self.joints:
                if j in good:
                    g, m = good[j].gains, good[j].model
                    vals = ", ".join(f"{f}: {getattr(g, f):.6g}" for f in TUNED_FIELDS)
                    lines.append(f"    {j}: {{{vals}}}   # K={m.K:.4g} tau={m.tau:.4g} "
                                 f"delay={m.theta:.3f}")
            ks = getattr(self, "k_slope_fit", (None, ""))
            if ks[0] is not None:
                # Commented out: the fit's inertia is the bare wheel's if the test ran on the
                # stand (wheels in the air), so this k_slope can be off by a large factor.
                # Only an on-ground fit is even a start value; the parked calibration is the
                # real source (docs/DYNAMIC_PID.md section 5).
                lines.append(f"    # slope_ff.k_slope: {ks[0]:.4g}   # ROUGH, from the common-mode drive"
                             f" fit ({ks[1]}); meaningless if the wheels were in the air")
            if eso and eso.get("suggested"):
                e = eso["suggested"]
                lines += ["    # Steering ESO add-on: passed its gate on the identified models",
                          "    # (docs/DYNAMIC_PID.md section 7d). Opt-in: uncomment to use.",
                          "    # eso.loops: steer",
                          f"    # eso.ki_scale: {e['ki_scale']:g}"]
                lines += [f"    # eso.steer.{k}: {e[k]:.5g}"
                          for k in ("b0", "tau", "wo", "hold_band", "hold_cap")]
            with open(base + ".yaml", "w") as f:
                f.write("\n".join(lines) + "\n")
        return base + ".json"


def main():
    import sys

    import rclpy
    rclpy.init()
    node = AutotuneNode()
    code = 1
    try:
        rclpy.spin(node)
    except SystemExit as e:
        code = e.code
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.publish_setpoints()
        except Exception:  # noqa: BLE001
            pass
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
