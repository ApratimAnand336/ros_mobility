"""Stall guard: keep motors out of long stalls, and find out whether more push helps.

Why (docs/DYNAMIC_PID.md section 11). A DC motor's current is set by the voltage left over
after its back-EMF:

    i = (u * V_bus - ke * G * w) / R          (A; u duty, w joint speed rad/s, G gear ratio)

A turning motor makes back-EMF that limits its own current. A STALLED motor (w = 0) has
none, so i = u * V_bus / R: with the placeholder motor (24 V, 0.5 ohm) full duty is 48 A,
and the winding heat i^2 R is 1.2 kW. The PID makes this worse: on a blocked wheel its
error stays large, P and I grow, and the duty runs to the clamp. Nothing else limits it.

What this does, per joint, every control step:

1. Estimates the motor current from the duty applied last step and the measured speed
   (the formula above), and a heat state h, first order:

       dh/dt = ((i / i_cont)^2 - h) / tau_th

   h is the winding's temperature rise as a fraction of the rise at the continuous current
   rating: h = 1 is the steady state at exactly i_cont. It is an I^2 t budget with memory.

2. Turns that into a current limit, and the current limit into a duty window for the PID
   (inside its own clamp, so its anti-windup sees it):

       i_lim = i_peak while h <= heat_warn, falling linearly to i_cont at h = 1 (and i_cont
       above): a cold motor may pull its peak for a while; a hot one only its continuous
       rating, which by definition it can carry for ever.
       u in [(-i_lim R + e) / V, (i_lim R + e) / V],  e = ke G w   (always containing 0)

3. Watches for a stall and asks "does more push help?" (the state machine below):

   ok       -> stall?   duty |u| >= u_stall, speed |w| < w_stall, and the joint is asked
                        to move (drive: |setpoint| >= move_min; steer: |error| >= err_min)
   stall?   -> probe    after t_detect s of that
   probe    the normal (heat) limit, i.e. the PID may push up to i_peak, for t_probe s
            -> ok       the joint travelled >= progress rad: the push helped (stiction, a
                        small edge); carry on
            -> blocked  no progress in t_probe: more push does not help
   blocked  current limited to i_blocked (a gentle push, below i_cont) so the motor cools
            and the PID cannot wind up against the limit; flagged for the planner
            -> ok       the joint moves on its own, or it is no longer asked to move
                        (stopped / reversed: the operator or planner reacted)
            -> probe    again after t_cool s if h < heat_retry, at most max_retries times

   A parked joint (not asked to move) holding a load (e.g. on a slope) is a deliberate
   stall. hold_policy "warn" (default) flags "hold_hot" when its current is above i_cont
   but does NOT limit it: releasing a hold on a slope rolls the rover, which is worse
   than a hot motor; that trade-off is a decision for the team (OPEN_QUESTIONS Q26).
   hold_policy "limit" applies the heat limit to holds too.

4. Never limits BRAKING (2026-12-04, after a slope simulation showed the first version let
   the rover roll back down a hill): when the wheel turns (|w| >= w_stall), the side of the
   duty window that opposes the motion is not limited. A wheel back-driven by gravity
   carries current whatever we do (the driver brakes at zero duty), so cutting the duty
   there does not cool the motor; it only lets the rover run away.

5. Overload ("cannot climb", e.g. stopped half way up a slope the motors cannot climb, or
   whose current the heat limit no longer allows): the joint is asked to move, had come
   to a stop while pushing that way, is pushing AT ITS LIMIT (saturated: the window or
   out_limit), and is then pushed BACKWARDS by more than progress_back rad of net travel.
   All four together, so these are not overloads: a normal reversal (it never stops while
   pushing the old way), a hill start that settles back a few cm (not saturated, or under
   progress_back), braking downhill (moving the commanded way), a wall (does not push
   back), wheel ripple (net travel ~0). Overload lifts every limit on that joint (hold the
   rover first) and is raised as an alarm; WheelController then backs the rover down the
   way it came (see its retreat settings).

Slip (wheel turning, rover not moving) is NOT a stall: the wheel turns, so there is
back-EMF and the current is moderate. More push only digs in. That case belongs to the
slip detector (slip.py); this guard only reports it if a slip flag is passed in.

Assumptions (all to be checked, OPEN_QUESTIONS Q26):
- the driver's average current follows the DC-motor formula (continuous conduction, no
  current limit of its own, the PWM duty scales the bus voltage linearly);
- V_bus is the configured value (no measurement yet), so the estimate is off by the
  battery's deviation from it;
- R, ke, G are the motor-model placeholders unless set (drive_motor.*, steer_motor.*);
- one lumped first-order thermal model per motor; ambient and the driver's own heating
  are not modelled; the motor's real time constant is unknown (placeholder 60 s);
- zero duty is always allowed; braking (the side opposing the motion) is never limited.
"""
import math
from dataclasses import dataclass, field

OK, DETECT, PROBE, BLOCKED, HOLD_HOT = "ok", "stall?", "probe", "blocked", "hold_hot"
OVERLOAD = "overload"


@dataclass
class MotorElec:
    """Electrical numbers of one motor (joint side), as mobility_core.MotorParams."""
    v_bus: float = 24.0        # V
    resistance: float = 0.5    # ohm
    ke: float = 0.03           # V s/rad at the motor shaft
    gear_ratio: float = 50.0

    @classmethod
    def from_motor_params(cls, m):
        return cls(v_bus=m.v_bus, resistance=m.resistance, ke=m.ke, gear_ratio=m.gear_ratio)

    def current(self, u, w):
        """Estimated motor current (A, signed) at duty u and joint speed w."""
        return (u * self.v_bus - self.ke * self.gear_ratio * w) / self.resistance

    def duty_window(self, i_lim, w):
        """(lo, hi) duty that keeps |current| <= i_lim at speed w, always containing 0."""
        e = self.ke * self.gear_ratio * w
        lo = (-i_lim * self.resistance + e) / self.v_bus
        hi = (i_lim * self.resistance + e) / self.v_bus
        return min(lo, 0.0), max(hi, 0.0)


@dataclass
class StallConfig:
    # [OPEN Q26] motor / driver ratings: placeholders until the datasheets are known.
    i_cont: float = 10.0        # A, continuous rating
    i_peak: float = 30.0        # A, short-term limit (motor or driver, whichever is lower)
    tau_th: float = 60.0        # s, winding thermal time constant
    heat_warn: float = 0.8      # h above this: the limit falls from i_peak to i_cont
    # stall detection
    u_stall: float = 0.2        # |duty| at or above which "not turning" counts as a stall
    w_stall: float = 0.3        # rad/s joint speed below which the joint is "not turning"
    move_min: float = 0.2       # drive: |setpoint| rad/s that counts as "asked to move"
    err_min: float = 0.05       # steer: |error| rad that counts as "asked to move"
    w_filter: float = 0.2       # s, low-pass on the speed used for "not turning" (encoder
                                # ripple / jitter around 0 must not read as turning; Unity's
                                # faceted wheels ripple +/-0.4 rad/s)
    t_detect: float = 0.3       # s of stall before probing
    t_hold_hot: float = 1.0     # s stopped and above i_cont before a parked hold is flagged
                                # (braking from speed draws a brief current: not a hold)
    # probe: does more push help?
    t_probe: float = 1.0        # s of the full (heat-limited) push
    progress: float = 0.3       # rad of NET joint travel during the probe = it helped
    # blocked
    i_blocked: float = 5.0      # A while blocked (must be < i_cont: the motor cools)
    t_cool: float = 3.0         # s blocked before another probe
    heat_retry: float = 0.5     # ... and only if h is below this
    max_retries: int = 3        # probes per blocked episode, then stay blocked
    hold_policy: str = "warn"   # "warn" | "limit" (see the module docstring)
    # overload: stopped, pushing at the limit, and pushed back this far (net, rad)
    progress_back: float = 0.5  # rad (drive: 7.5 cm at r 0.15; a hill start settles less)
    sat_tol: float = 0.02       # duty: within this of the clamp counts as at the limit
    at_limit_frac: float = 0.9  # current >= this x the allowed (heat-limited) current
    t_overheat: float = 2.0     # s stuck at its limit above i_cont with the heat budget
                                # spent (heat >= 1) and no progress -> overload too
    heat_overload: float = 1.3  # rule (b) needs heat >= this: the current is ESTIMATED from
                                # the duty with the nominal V_bus and R; heat goes as i^2, so
                                # 1.3 covers a +/-15 % current error (battery sag, warm
                                # winding). Until V_bus or a current is measured (Q26).
    progress_frac: float = 0.25 # net progress (averaged over t_progress) below this x the
    t_progress: float = 3.0     # commanded speed = "not really climbing" (a limit cycle
                                # that creeps at a few cm/s while cooking does not count)
    acc_recover: float = 1.0    # rad/s^2: moving against the command but decelerating
                                # toward it faster than this = being recovered (a normal
                                # reversal), not pushed back


@dataclass
class JointGuard:
    state: str = OK
    heat: float = 0.0
    current: float = 0.0
    t_state: float = 0.0        # s in this state
    travel: float = 0.0         # rad travelled since the probe started
    t_hot: float = 0.0          # s a parked hold has been above i_cont
    w_f: float = 0.0            # low-passed speed
    a_f: float = 0.0            # low-passed acceleration of w_f
    t_stuck_hot: float = 0.0    # s stuck at the limit, hot, without progress
    brake: int = 0              # braking side open: +1 (moving +), -1 (moving -), 0
    prog_f: float = 0.0         # net progress rate along the command, averaged (rad/s)
    i_f: float = 0.0            # |current| averaged over ~1 s
    armed: bool = False         # came to a stop while pushing the commanded way
    back: float = 0.0           # net travel against the command since then (<= 0), rad
    lo: float = -1.0            # last duty window
    hi: float = 1.0
    retries: int = 0
    events: list = field(default_factory=list)


class StallGuard:
    """One guard for a set of joints. Pure Python; no ROS.

    update(dt, u_last, speeds, wants_move) once per control step, before the PIDs ->
    {joint: (lo, hi)} duty windows to pass to PID.update(u_lim=...)."""

    def __init__(self, motors, cfg: StallConfig = None, cfgs=None):
        """motors: {joint: MotorElec}. cfg: shared StallConfig; cfgs: optional per-joint."""
        self.motors = dict(motors)
        self.cfg = cfg or StallConfig()
        self.cfgs = dict(cfgs or {})
        self.j = {n: JointGuard() for n in self.motors}
        self.t = 0.0

    def config(self, joint):
        return self.cfgs.get(joint, self.cfg)

    def reset(self):
        for g in self.j.values():
            heat = g.heat                   # heat is physical: it survives a reset
            g.__init__()
            g.heat = heat

    def _go(self, g, joint, state, why):
        g.events.append((round(self.t, 3), joint, g.state, state, why))
        del g.events[:-20]
        g.state, g.t_state = state, 0.0

    def _heat_limit(self, c, h):
        if h <= c.heat_warn:
            return c.i_peak
        if h >= 1.0:
            return c.i_cont
        f = (h - c.heat_warn) / (1.0 - c.heat_warn)
        return c.i_peak + f * (c.i_cont - c.i_peak)

    def update(self, dt, u_last, speeds, wants_move, slipping=None, direction=None,
               targets=None):
        """u_last: {joint: duty applied last step}; speeds: {joint: measured rad/s};
        wants_move: {joint: bool} (asked to move); slipping: optional {joint: bool};
        direction: optional {joint: +1/-1/0}, the way it is asked to move (default: the
        sign of the duty); targets: optional {joint: |commanded speed|} (drive), for the
        progress test. -> {joint: (lo, hi)} duty windows."""
        self.t += dt
        out = {}
        slipping = slipping or {}
        direction = direction or {}
        targets = targets or {}
        for name, m in self.motors.items():
            c, g = self.config(name), self.j[name]
            w = speeds.get(name)
            if w is None or not math.isfinite(w):
                continue
            u = u_last.get(name, 0.0)
            g.current = m.current(u, w)
            if c.tau_th > 0.0:
                g.heat += dt / c.tau_th * ((g.current / c.i_cont) ** 2 - g.heat)
            g.t_state += dt
            w_prev = g.w_f
            if c.w_filter > 0.0:
                g.w_f += dt / (c.w_filter + dt) * (w - g.w_f)
                g.a_f += dt / (c.w_filter + dt) * ((g.w_f - w_prev) / dt - g.a_f)
            else:
                g.w_f = w
            move = bool(wants_move.get(name, False))
            stalled = abs(u) >= c.u_stall and abs(g.w_f) < c.w_stall and move \
                and not slipping.get(name, False)
            # -- overload: stopped while pushing the commanded way, at the limit, pushed back
            sd = direction.get(name, (1 if u > 0 else -1 if u < 0 else 0)) if move else 0
            # pushing the commanded way at all (in `blocked` the guard's own gentle push is
            # below u_stall; it still counts, together with at_limit below)
            pushing = sd != 0 and u * sd > 0.0
            # "at its limit": drawing (nearly) all the current the heat budget allows, or
            # duty at the clamp. Judged on CURRENT, not on the duty window: the window's
            # braking side is deliberately unlimited, so a duty test would miss a wheel
            # that holds against gravity at too high a current while creeping back.
            i_allow = self._state_limit(c, g, move)
            at_limit = abs(g.current) >= c.at_limit_frac * i_allow or abs(u) >= 1.0 - c.sat_tol
            against = sd != 0 and g.w_f * sd <= -c.w_stall
            recovering = against and g.a_f * sd > c.acc_recover
            if not move or sd == 0 or recovering:
                # not asked, or moving against the command but clearly being brought
                # back (a reversal, a braked overshoot): not an overload
                g.armed, g.back = False, 0.0
            elif g.back == 0.0 and g.w_f * sd >= c.w_stall:
                g.armed = False                    # moving the commanded way: all is well
            elif pushing and at_limit and (abs(g.w_f) < c.w_stall or against):
                g.armed = True                     # stopped, or pushed back, at its limit
            if g.armed:
                # NET travel, both ways: gating it on "pushing at the limit" would count
                # only the backward half of an oscillation (a ratchet), and a loop that
                # oscillates would read as being pushed back.
                g.back = min(0.0, g.back + w * sd * dt)
            if g.back <= -c.progress_back and against and g.state != OVERLOAD:
                self._go(g, name, OVERLOAD, f"pushed back {-g.back:.2f} rad while pushing at "
                         f"its limit ({abs(g.current):.0f} A): cannot climb / overloaded")
            # Second rule, the "stopped at exact equal" case: held in place, asked to move,
            # above the continuous current with the heat budget spent, making no progress.
            # A wall does not trigger it (blocked: the guard keeps the current at i_blocked,
            # under i_cont, and the motor cools); a climb that progresses does not either.
            g.prog_f += dt / (c.t_progress + dt) * ((w * sd if sd else 0.0) - g.prog_f)
            g.i_f += dt / (1.0 + dt) * (abs(g.current) - g.i_f)
            stuck_hot = (move and sd != 0 and g.heat >= c.heat_overload
                         and g.i_f >= c.at_limit_frac * c.i_cont
                         and g.prog_f < min(0.6, c.progress_frac + 0.35 * (g.heat - c.heat_overload))
                         * max(targets.get(name, 0.0), c.move_min))
            # (the further over its heat budget, the more real progress it must make: at
            # heat 2 it must reach 60 % of the commanded speed to be left alone)
            # leaky: one sample under the line (the current flickers at the limit) must not
            # restart the count
            g.t_stuck_hot = g.t_stuck_hot + dt if stuck_hot else max(0.0, g.t_stuck_hot - dt)
            if g.t_stuck_hot >= c.t_overheat and g.state != OVERLOAD:
                self._go(g, name, OVERLOAD, f"stuck at its limit for {c.t_overheat:g} s at "
                         f"{abs(g.current):.0f} A with the heat budget spent "
                         f"(heat {g.heat:.2f}) and no progress: cannot climb / overloaded")
            if g.state in (OK, HOLD_HOT):
                if stalled:
                    self._go(g, name, DETECT, "duty high, joint not turning")
                elif not move and abs(g.w_f) < c.w_stall and abs(g.current) > c.i_cont:
                    g.t_hot += dt
                    if g.state != HOLD_HOT and g.t_hot >= c.t_hold_hot:
                        self._go(g, name, HOLD_HOT,
                                 f"parked hold at {abs(g.current):.0f} A > i_cont")
                else:
                    g.t_hot = 0.0
                    if g.state == HOLD_HOT:
                        self._go(g, name, OK, "hold current back under i_cont")
            elif g.state == DETECT:
                if not stalled:
                    self._go(g, name, OK, "turning again")
                elif g.t_state >= c.t_detect:
                    g.travel, g.retries = 0.0, g.retries + 1
                    self._go(g, name, PROBE, "stalled: probing whether more push helps")
            elif g.state == PROBE:
                g.travel += w * dt * (1.0 if u >= 0.0 else -1.0)   # net, along the push
                if not move:
                    g.retries = 0
                    self._go(g, name, OK, "no longer asked to move")
                elif g.travel >= c.progress:      # moved the way it was pushed
                    g.retries = 0
                    self._go(g, name, OK, f"freed: moved {g.travel:.2f} rad with more push")
                elif g.t_state >= c.t_probe:
                    self._go(g, name, BLOCKED, f"blocked: {g.travel:.2f} rad in "
                             f"{c.t_probe:g} s of full push")
            elif g.state == OVERLOAD:
                if not move:
                    g.retries, g.armed, g.back, g.t_stuck_hot = 0, False, 0.0, 0.0
                    self._go(g, name, OK, "no longer asked to move")
                elif sd and g.w_f * sd >= c.w_stall and g.t_state >= 1.0:
                    # moving the commanded way again: limits back on (the controller's
                    # alarm stays up until the command stops)
                    g.retries, g.armed, g.back = 0, False, 0.0
                    self._go(g, name, OK, "moving the commanded way again")
            elif g.state == BLOCKED:
                if not move:
                    g.retries = 0
                    self._go(g, name, OK, "no longer asked to move")
                elif abs(g.w_f) >= 2.0 * c.w_stall:
                    g.retries = 0
                    self._go(g, name, OK, "turning again")
                elif g.t_state >= c.t_cool and g.heat < c.heat_retry \
                        and g.retries < c.max_retries:
                    g.travel, g.retries = 0.0, g.retries + 1
                    self._go(g, name, PROBE, f"retry {g.retries}/{c.max_retries}")
            i_lim = self._state_limit(c, g, move)
            if g.state == OVERLOAD:
                lo, hi = -1.0, 1.0                 # hold the rover first; heat is secondary
            else:
                lo, hi = m.duty_window(i_lim, w)
                # never limit braking (see 4. above); on the filtered speed, or the switch
                # itself chatters (full push on/off every few steps around w_stall)
                # with hysteresis: opens at w_stall, closes under half of it
                if g.w_f >= c.w_stall:
                    g.brake = 1
                elif g.w_f <= -c.w_stall:
                    g.brake = -1
                elif abs(g.w_f) < 0.5 * c.w_stall:
                    g.brake = 0
                if g.brake > 0:
                    lo = -1.0
                elif g.brake < 0:
                    hi = 1.0
            g.lo, g.hi = lo, hi
            out[name] = (lo, hi)
        return out

    def _state_limit(self, c, g, move):
        """The current limit in force for this joint's state (A)."""
        i_lim = self._heat_limit(c, g.heat)
        if g.state == BLOCKED:
            return min(i_lim, c.i_blocked)
        if g.state == HOLD_HOT or (not move and c.hold_policy != "limit"):
            return c.i_peak if c.hold_policy != "limit" else i_lim
        return i_lim

    def overloaded(self):
        return sorted(n for n, g in self.j.items() if g.state == OVERLOAD)

    def hot_holds(self, heat_hold=0.9):
        """Parked drives flagged hold_hot AND with the heat budget nearly spent (a hold
        above i_cont alone is normal on a slope for a while): the parked supervisor's cue."""
        return sorted(n for n, g in self.j.items()
                      if g.state == HOLD_HOT and g.heat >= heat_hold)

    def clear(self, joint, why):
        """Back to ok (the controller took over, e.g. a retreat started)."""
        g = self.j[joint]
        g.armed, g.back, g.retries, g.t_stuck_hot = False, 0.0, 0, 0.0
        if g.state != OK:
            self._go(g, joint, OK, why)

    def status(self):
        """Per joint: state, estimated current (A), heat (1 = continuous rating)."""
        return {n: dict(state=g.state, current=round(g.current, 2), heat=round(g.heat, 3),
                        retries=g.retries, back=round(g.back, 3)) for n, g in self.j.items()}

    def blocked(self):
        return sorted(n for n, g in self.j.items() if g.state == BLOCKED)

    def pop_events(self):
        ev = [e for g in self.j.values() for e in g.events]
        for g in self.j.values():
            g.events = []
        return sorted(ev)
