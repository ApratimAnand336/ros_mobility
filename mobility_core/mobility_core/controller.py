"""The 8-loop wheel controller (4 steer position loops + 4 drive velocity loops).

Pure Python so the full closed loop can be unit-tested against the mock plant.
Inputs and outputs are dicts keyed by canonical joint name ("fl_steer", "fl_drive", ...).
"""
import math
from dataclasses import dataclass

from .pid import PID, PIDGains
from .slew import wrap_angle


@dataclass
class RetreatConfig:
    """What WheelController does when the stall guard reports a drive OVERLOAD (the rover
    cannot climb: stopped on a slope with its motors at their limit and being pushed back).
    It takes over the drive setpoints: backs down the way it came at `speed` (wheel
    rad/s, steering held where it was) until the motors' load is back under on_ground x
    i_cont for t_ground s (gentler ground), or after max_travel rad of wheel travel or
    max_time s, or if a wheel stalls on the way; then it holds (drive setpoints 0) and
    keeps the alarm up until the incoming drive commands have been ~0 for release_time s
    (the planner or operator acknowledged by stopping). The alarm is the planner's cue to
    flag that path and choose another (README, "Caution: slopes the motors cannot climb").

    The retreat has NO perception of what is behind the rover (review 2026-12-05). So
    with cap_to_driven it never backs further than the net ground the rover drove forward
    under the current drive command (since the command last came from ~0), i.e. only over
    ground it has just crossed; if that is ~0 it holds at once. The node keeps the retreat
    OFF unless stall.retreat.enabled is set (Unity tests); on the rover the planner or rear
    perception should own (or approve) any reverse motion."""
    speed: float = 0.67          # rad/s wheel speed back down (0.1 m/s at r 0.15)
    on_ground: float = 0.8       # load under this x i_cont = gentler ground
    t_ground: float = 1.0        # s of that, while moving, to stop the retreat
    max_travel: float = 13.3     # rad of wheel travel (2 m at r 0.15)
    max_time: float = 20.0       # s
    release_time: float = 0.5    # s of ~0 drive commands to clear the alarm
    cap_to_driven: bool = True   # never back further than the ground just driven over


class WheelController:
    def __init__(self, wheel_names, steer_gains: PIDGains, drive_gains: PIDGains,
                 cos_scaling=True, per_joint_gains=None, steer_release=0.0,
                 controllers=None, observers=None, drive_observer_common=None,
                 stall_guard=None, retreat: RetreatConfig = None,
                 park_retrace: RetreatConfig = None):
        """per_joint_gains: optional {joint_name: PIDGains} overriding the shared ones.
        steer_release: rad. If a wheel's drive target is 0 and its steer error is above
        this, the drive loop lets the wheel roll freely (u = 0, integrator cleared)
        instead of braking, so steering in place doesn't fight a locked wheel. 0 = off.
        controllers: optional {joint_name: controller} replacing that joint's PID with any
        object of the same interface (e.g. mobility_core.dynamic.ADRC).
        observers: optional {joint_name: DisturbanceObserver}: the ESO add-on. Each step
        it is fed the joint's measurement and the duty applied last step, and its output
        is added inside that joint's PID (like `extra`).
        drive_observer_common: optional DisturbanceObserver for the drive wheels in COMMON
        MODE (mean speed, mean applied duty; the same correction for all 4), because the
        chassis couples the wheels.
        stall_guard: optional mobility_core.dynamic.StallGuard: per joint, a motor current
        limit from an estimated current and heat, and stall handling (probe, then a
        gentle push if more push does not help). Its duty window goes inside each PID's
        clamp (PID.update u_lim). self.slipping {joint: bool} may be set from outside
        (slip detector) so a spinning wheel is not taken for a stalled one.
        retreat: optional RetreatConfig: on a drive overload from the stall guard, back the
        rover down the way it came, then hold (self.alarm describes it). None = alarm
        only (the guard still holds the rover: no limits on an overloaded joint).
        park_retrace: optional RetreatConfig for the PARKED supervisor: when the guard
        reports a parked hold that is overheating (hot_holds(): on a slope above the
        continuous rating, heat budget nearly spent), raise the alarm and, if this is
        given and it is safe, retrace the last path driven (only the ground just crossed,
        and only if that is downhill: the hold pushes the way the rover came up), then
        hold. Without it, or when retracing is not safe: alarm only (the operator acts).
        Either way the alarm stays up until a drive command arrives (acknowledged)."""
        self.wheels = list(wheel_names)
        per_joint_gains = per_joint_gains or {}
        self.pids = {}
        for w in self.wheels:
            sg = per_joint_gains.get(f"{w}_steer", steer_gains)
            sg.angular = True
            self.pids[f"{w}_steer"] = PID(sg)
            self.pids[f"{w}_drive"] = PID(per_joint_gains.get(f"{w}_drive", drive_gains))
        for j, c in (controllers or {}).items():
            if j in self.pids:
                self.pids[j] = c
        self.observers = dict(observers or {})
        self.drive_obs = drive_observer_common
        self.last_u = {}
        self.last_ext = {}
        self.freeze_parked = True
        self.eso_out = {}        # joint -> last ESO duty (diagnostics)
        self.cos_scaling = cos_scaling
        self.steer_release = steer_release
        self.drive_target = {}   # after cos scaling, for diagnostics
        self.guard = stall_guard
        self.retreat = retreat
        self.alarm = None        # None | dict(state, reason, t, travel, ...)
        self.driven = 0.0        # rad: net wheel travel along the current drive command
        self.park_retrace = park_retrace
        self.seg = None          # last motion: dict(driven rad, dirs {drive: -1..1}, steer)
        self.alarm_events = []   # (kind, message) for the node to log once
        self.slipping = {}
        self.u_lim = {}

    @property
    def joints(self):
        return list(self.pids.keys())

    def reset(self):
        for p in self.pids.values():
            p.reset()
        for o in getattr(self, "observers", {}).values():
            o.reset()
        if getattr(self, "drive_obs", None) is not None:
            self.drive_obs.reset()
        self.last_u = {}
        self.last_ext = {}

    def update(self, setpoints, positions, velocities, dt, setpoint_rates=None, extra=None):
        """setpoints: {fl_steer: rad, fl_drive: rad/s, ...}
        positions/velocities: measured, same keys (drive position unused).
        setpoint_rates: optional {fl_steer: rad/s, ...} for steer rate feedforward.
        extra: optional {joint: duty} added inside each PID before its clamp (disturbance
        feedforward, e.g. the slope term; see mobility_core.dynamic).
        Returns {joint: u in [-1, 1]}."""
        setpoint_rates = setpoint_rates or {}
        if self.guard is not None:
            setpoints = self._overload_response(setpoints, velocities, dt)
        ext = dict(extra or {})        # feedforward from outside (e.g. the slope term)
        extra = dict(ext)
        # ESO add-on: correct each observer with this measurement and last step's duty.
        for j, obs in self.observers.items():
            meas = positions.get(j) if j.endswith("_steer") else velocities.get(j)
            if meas is not None:
                # Parked on target (steady setpoint, error inside the observer's hold band):
                # hold its output, eased below the friction (ESOAddConfig.hold_cap).
                hold = j in setpoints and obs.in_hold(setpoints[j] - meas,
                                                      setpoint_rates.get(j, 0.0))
                self.eso_out[j] = obs.update(
                    meas, self.last_u.get(j, 0.0) - self.last_ext.get(j, 0.0), dt,
                    freeze=hold)
                extra[j] = extra.get(j, 0.0) + self.eso_out[j]
        if self.drive_obs is not None:
            dj = [f"{w}_drive" for w in self.wheels if f"{w}_drive" in velocities]
            if dj:
                # The slope term already cancels a known load: leave it out of the
                # observer's input so it estimates only the rest. Freeze while parked.
                parked = all(abs(setpoints.get(j, 0.0)) < 1e-3 for j in dj)
                ua = self.drive_obs.update(
                    sum(velocities[j] for j in dj) / len(dj),
                    sum(self.last_u.get(j, 0.0) - self.last_ext.get(j, 0.0)
                        for j in dj) / len(dj), dt, freeze=parked and self.freeze_parked)
                for j in dj:
                    self.eso_out[j] = ua
                    extra[j] = extra.get(j, 0.0) + ua
        lims = {}
        if self.guard is not None:
            cfg = self.guard.config
            want = {}
            for w in self.wheels:
                s, d = f"{w}_steer", f"{w}_drive"
                if s in setpoints and s in positions:
                    want[s] = abs(wrap_angle(setpoints[s] - positions[s])) >= cfg(s).err_min
                want[d] = abs(setpoints.get(d, 0.0)) >= cfg(d).move_min
            sign = {}
            for w in self.wheels:
                s, d = f"{w}_steer", f"{w}_drive"
                if s in setpoints and s in positions:
                    e = wrap_angle(setpoints[s] - positions[s])
                    sign[s] = 1 if e > 0 else -1 if e < 0 else 0
                v = setpoints.get(d, 0.0)
                sign[d] = 1 if v > 0 else -1 if v < 0 else 0
            tgt = {f"{w}_drive": abs(setpoints.get(f"{w}_drive", 0.0)) for w in self.wheels}
            lims = self.guard.update(dt, self.last_u, velocities, want, self.slipping, sign,
                                     tgt)
        self.u_lim = lims
        out = {}
        for w in self.wheels:
            s, d = f"{w}_steer", f"{w}_drive"
            if s not in setpoints or s not in positions:
                out[s] = out[d] = 0.0
                continue
            out[s] = self.pids[s].update(setpoints[s], positions[s], dt,
                                         measured_rate=velocities.get(s),
                                         setpoint_rate=setpoint_rates.get(s, 0.0),
                                         u_add=extra.get(s, 0.0), u_lim=lims.get(s))
            target = setpoints.get(d, 0.0)
            if self.cos_scaling:
                # Don't push while the wheel is still far from its heading.
                err = wrap_angle(setpoints[s] - positions[s])
                target *= max(0.0, math.cos(err))
            self.drive_target[d] = target
            if self.steer_release > 0.0 and abs(target) < 1e-6 and \
                    abs(wrap_angle(setpoints[s] - positions[s])) > self.steer_release:
                self.pids[d].reset()
                out[d] = 0.0
            elif d in velocities:
                out[d] = self.pids[d].update(target, velocities[d], dt,
                                             u_add=extra.get(d, 0.0), u_lim=lims.get(d))
                post = getattr(self.guard, "post", None)    # CBF filter: hard rules
                if post is not None:
                    out[d] = post(d, out[d])
            else:
                out[d] = 0.0
        self.last_u = dict(out)
        self.last_ext = ext
        return out

    def _parked_alarm(self, hot, drives):
        """Parked hold overheating on a slope -> alarm; retrace the last path if safe."""
        g, pr, seg = self.guard, self.park_retrace, self.seg
        heat = max(g.j[j].heat for j in hot)
        why_not = None
        if pr is None:
            why_not = "retracing is off (stall.park_retrace.enabled)"
        elif seg is None or seg["driven"] <= 1e-3:
            why_not = "no path just driven to retrace"
        elif not all(self.last_u.get(j, 0.0) * seg["dirs"].get(j, 0.0) > 0.0 for j in hot):
            # the hold must push the way the rover last drove (it came UP that way);
            # otherwise retracing would climb
            why_not = "retracing would go uphill"
        limit = 0.0 if why_not else min(pr.max_travel, seg["driven"])
        reason = (f"parked hold on a slope is overheating ({', '.join(hot)}, heat {heat:.2f}; "
                  "the hold draws more than the continuous rating)")
        reason += (f"; retracing the path just driven (at most {limit:.2f} rad of wheel travel)"
                   if not why_not else f"; NOT moving ({why_not}): operator, move the rover "
                   "to flatter ground")
        a = self.alarm = dict(
            state="retreat" if not why_not else "alarm", parked=True, t=0.0, travel=0.0,
            limit=limit, t_ground=0.0, t_quiet=0.0, joints=hot, reason=reason,
            dirs=dict(seg["dirs"]) if seg else {}, steer=dict(seg["steer"]) if seg else {})
        self.alarm_events.append(("parked_hot", reason))
        for j in hot:
            g.clear(j, "parked supervisor took over")
        return a

    def _track_driven(self, setpoints, velocities, drives, dt):
        """Net wheel travel (rad, mean over the drive wheels) along the current drive
        command, reset whenever the command is ~0: the ground the rover has just crossed,
        so the only ground a retreat may back over without perception. Rolling back
        under the command counts negative (that ground is behind the rover already)."""
        g = self.guard
        n, acc, moving = 0, 0.0, False
        for j in drives:
            c = setpoints.get(j, 0.0)
            if abs(c) >= g.config(j).move_min:
                moving = True
            if j in velocities and c != 0.0:
                acc += math.copysign(1.0, c) * velocities[j]
                n += 1
        self.driven = self.driven + acc / n * dt if (moving and n) else 0.0
        if moving:
            big = max(abs(setpoints.get(j, 0.0)) for j in drives)
            self.seg = dict(driven=self.driven,
                            dirs={j: setpoints.get(j, 0.0) / big for j in drives},
                            steer={j: v for j, v in setpoints.items() if j.endswith("_steer")})

    def _overload_response(self, setpoints, velocities, dt):
        """Drive overload -> alarm, then (if configured) retreat and hold. -> setpoints."""
        g, rc = self.guard, self.retreat
        drives = [f"{w}_drive" for w in self.wheels]
        steers = [f"{w}_steer" for w in self.wheels]
        over = [j for j in g.overloaded() if j in drives]
        a = self.alarm
        if a is None:
            self._track_driven(setpoints, velocities, drives, dt)
            if not over:
                hot = [j for j in getattr(g, "hot_holds", lambda: [])() if j in drives]
                if hot:
                    a = self._parked_alarm(hot, drives)
        if a is None and over:
            limit = rc.max_travel if rc is not None else 0.0
            if rc is not None and rc.cap_to_driven:
                limit = min(limit, max(0.0, self.driven))
            a = self.alarm = dict(
                state="retreat" if rc is not None else "alarm", t=0.0, travel=0.0,
                limit=limit,
                t_ground=0.0, t_quiet=0.0, joints=over,
                reason=f"drive overload on {', '.join(over)}: the motors cannot climb here "
                       "(stopped at their limit and pushed back); this position will "
                       "overheat them",
                # each wheel backs off in proportion to what it was doing (arcs too)
                dirs={j: setpoints.get(j, 0.0) / max(1e-9, max(
                    abs(setpoints.get(k, 0.0)) for k in drives)) for j in drives},
                steer={j: setpoints[j] for j in steers if j in setpoints})
            self.alarm_events.append(("overload", a["reason"] + (
                f"; backing down the way it came, at most {limit:.2f} rad of wheel travel "
                "(the ground just driven over)" if rc is not None else "")))
            if rc is not None:
                for j in over:
                    g.clear(j, "retreat started")
        if a is None:
            return setpoints
        a["t"] += dt
        sp = dict(setpoints)
        if a.get("parked"):
            moving_cmd = any(abs(setpoints.get(j, 0.0)) >= g.config(j).move_min
                             for j in drives)
            if moving_cmd:
                # a drive command arrived (also mid-retrace): the operator / planner has
                # taken over
                self.alarm_events.append(("clear", "parked-hold alarm acknowledged by a "
                                                   "drive command; control handed back"))
                self.alarm = None
                return setpoints
            if a["state"] == "alarm":        # cannot retrace: hold as the PID does
                return sp
        if a["state"] == "alarm":            # no retreat configured: alarm until stopped
            quiet = all(abs(setpoints.get(j, 0.0)) < g.config(j).move_min for j in drives)
            a["t_quiet"] = a["t_quiet"] + dt if quiet else 0.0
            if a["t_quiet"] >= 0.5:
                self.alarm_events.append(("clear", "drive overload alarm cleared (stopped)"))
                self.alarm = None
            return sp
        if a.get("parked"):
            rc = self.park_retrace
        sp.update(a["steer"])                 # steering held where it was
        if a["state"] == "retreat":
            for j in drives:
                sp[j] = -a["dirs"].get(j, 0) * rc.speed
            vs = [abs(velocities.get(j, 0.0)) for j in drives]
            a["travel"] += sum(vs) / len(vs) * dt
            cur = [abs(g.j[j].current) for j in drives if j in g.j]
            light = cur and max(cur) < rc.on_ground * min(g.config(j).i_cont for j in drives)
            moving = sum(vs) / len(vs) >= 0.5 * rc.speed
            a["t_ground"] = a["t_ground"] + dt if (light and moving) else 0.0
            why = None
            if a["t_ground"] >= rc.t_ground:
                why = "load back under the continuous rating: gentler ground"
            elif a["travel"] >= a["limit"]:
                why = (f"retreat distance limit ({a['limit']:.2f} rad of wheel travel: "
                       + ("the ground just driven over)" if a["limit"] < rc.max_travel
                          else "max_travel)"))
            elif a["t"] >= rc.max_time:
                why = f"retreat time limit ({rc.max_time:g} s)"
            elif any(g.j[j].state in ("blocked", "overload") for j in drives if j in g.j):
                why = "a wheel stalled while backing down"
            if why:
                a["state"], a["t_quiet"] = "hold", 0.0
                if a.get("parked") and self.seg is not None:
                    # that ground is used up: a second alarm must not retrace it again
                    self.seg["driven"] = max(0.0, self.seg["driven"] - a["travel"])
                self.alarm_events.append(("hold", f"retreat ended ({why}); holding until "
                                                  + ("a drive command takes over (operator)"
                                                     if a.get("parked") else
                                                     "the drive command is stopped")))
        if a["state"] == "hold":
            for j in drives:
                sp[j] = 0.0
            if a.get("parked"):
                return sp                    # cleared only by a drive command (above)
            quiet = all(abs(setpoints.get(j, 0.0)) < g.config(j).move_min for j in drives)
            a["t_quiet"] = a["t_quiet"] + dt if quiet else 0.0
            if a["t_quiet"] >= rc.release_time:
                self.alarm_events.append(("clear", "drive overload alarm cleared: "
                                                   "commands stopped, control handed back"))
                self.alarm = None
                return setpoints
        return sp

    def config(self):
        """The fully resolved per-joint gains as a plain dict (JSON-able), for a remote
        executor of the same loops (Unity's MobilityPid.cs). hold_i_limit None -> -1."""
        joints = []
        for j, p in self.pids.items():
            if not isinstance(p.g, PIDGains):
                g = {k: (float(v) if not isinstance(v, bool) else v) for k, v in vars(p.g).items()}
                g["name"], g["controller"] = j, type(p).__name__
                joints.append(g)
                continue
            g = dict(vars(p.g))
            g["hold_i_limit"] = -1.0 if g["hold_i_limit"] is None else float(g["hold_i_limit"])
            g = {k: (bool(v) if k == "angular" else float(v)) for k, v in g.items()}
            g["name"] = j
            joints.append(g)
        return {"cos_scaling": bool(self.cos_scaling),
                "steer_release": float(self.steer_release), "joints": joints}

    def set_gains(self, joint, gains: PIDGains):
        """Replace one joint's gains while running (bumpless, see PID.set_gains)."""
        if not hasattr(self.pids[joint], "set_gains"):
            raise ValueError(f"{joint} does not run a PID")
        self.pids[joint].set_gains(gains)

    def gains(self, joint) -> PIDGains:
        return self.pids[joint].g

    def status(self):
        """{joint: (error, output, saturated)} for diagnostics."""
        return {j: (p.error, p.output, p.saturated) for j, p in self.pids.items()}
