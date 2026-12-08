"""Safety filter from control barrier functions (CBF): a generic replacement for the stall
guard's modes (branch cbf-filter, docs/DYNAMIC_PID.md section 10). PROTOTYPE, opt-in.

Idea. The PID (plus feedforward) proposes a duty u_nom. Each safety rule is written as a
barrier B(x) >= 0, and the duty must keep  dB/dt >= -alpha * B  (B may only shrink as fast
as alpha allows as it nears 0). The filter applies the duty closest to u_nom that satisfies
every rule:

    min (u - u_nom)^2 + rho * s^2   s.t.  hard rules,  soft rules relaxed by slack s

With one duty per joint and rules affine in u this is a clamp: no solver.

Rules, per joint:

1. HEAT (soft). B = 1 - h with the stall guard's thermal model dh/dt = ((i/i_cont)^2 - h)/tau
   gives  i^2 <= i_cont^2 * (h + alpha_h tau (1 - h)).  With alpha_h tau = (i_peak/i_cont)^2
   the allowed current is i_peak cold, i_cont at h = 1, smoothly (it replaces the guard's
   hand-made "i_peak until heat_warn, then linear to i_cont"), and below i_cont when over
   budget, so a motor held hot cools down. As a duty window (i = (u V - ke G w) / R) it
   always contains 0 and goes to the PID as u_lim (its anti-windup sees it).

2. ROLL-AWAY (hard, drive joints asked to move). B = s w + w_back (s = the commanded
   direction; the wheel may run backwards against the command at most w_back). With the
   speed model  dw/dt = b0 u - a w + d  (b0 = K/tau and a = 1/tau from the autotuner's fit,
   d the load, estimated by an extended state observer):

       s (b0 u - a w_hat + d_hat) >= -alpha_r (s w_hat + w_back)

   i.e. a minimum push in the commanded direction. In a normal reversal the PID already
   decelerates harder than this asks, so the rule is not active. It replaces "never limit
   braking": the heat rule gives way only by as much as roll-away needs, and only then.

3. TRACTION (drive joints asked to move, when a ground speed is given: set_ground()). Slip
   speed along the command  sigma = s (w_hat - w_g)  (w_g = the ground's speed under the
   wheel, rad/s, from the slip detector's reference). B = sigma_max - sigma with
   sigma_max = max(lambda_max |w_g|, dw_min) (a slip ratio at speed, a speed margin near
   standstill, where a ratio is undefined). With the same speed model:

       s u <= ( alpha_t B + s dw_g/dt + s (a w_hat - d_hat) ) / b0

   i.e. a MAXIMUM push: far from the limit it is far above anything the PID asks; near it
   the wheel may only speed up as fast as the ground does; past it the push is cut (never
   below 0: the rule does not drive the wheel backwards). It is part of the duty window
   (so the PID's anti-windup holds its integral) and roll-away wins over it in post(): a
   wheel that must push to keep the rover from rolling back keeps pushing, reported as
   "slipping, cannot hold". docs/DYNAMIC_PID.md section 11.

Measured current (set_measured(): the boards' current sensors, A). When a fresh reading
exists the heat rule uses it (low-passed over meas_tau, which removes most of the ~1 A
sensor noise before squaring) instead of the model estimate; the model stays as fallback
(stale or missing reading) and as a cross-check: measured and estimated disagreeing by more
than max(xcheck_abs, xcheck_rel * estimate) for xcheck_time is reported (a sensor fault or
a wrong motor model). The ratio measured/estimated (k, slow, clamped 0.5-2) corrects the
model when the allowed current is turned into a duty window.

What is left of the stall guard's modes is ONE report, for the planner:

    "cannot progress" = asked to move, the filter is holding the PID back (heat window
    binding, actuator at its clamp, or a hard/soft conflict needing slack), and averaged
    progress below progress_frac of the command, for t_report s (leaky timer).

  cause "overload": a conflict (roll-away needed more than the heat budget, or more than
  full duty); cause "limited": heat or the clamp binds but the rover is held (a wall, a
  slope it can hold but not climb). The controller does NOT retreat, probe or retry: those
  are decisions for the planner (it knows what is behind the rover).

Parked joints (not asked to move) are not limited: releasing a hold on a slope rolls the
rover. Instead a drive that holds above i_cont with its heat budget nearly spent (heat >=
heat_hold for t_hold s) is flagged HOLD_HOT (hot_holds()); WheelController's parked
supervisor then alarms the operator and, if it can, retraces the path just driven.
"""
import math
from dataclasses import dataclass, field

from .stall import MotorElec

OK, LIMITED, OVERLOAD, HOLD_HOT = "ok", "limited", "overload", "hold_hot"


@dataclass
class CbfConfig:
    # [OPEN Q26] ratings: same placeholders as StallConfig
    i_cont: float = 10.0        # A
    i_peak: float = 30.0        # A
    tau_th: float = 60.0        # s
    # roll-away rule (drive joints)
    rollaway: bool = True
    b0: float = 80.0            # rad/s^2 per unit duty (autotuner K/tau)
    a: float = 5.0              # 1/s (autotuner 1/tau)
    alpha_r: float = 3.0        # 1/s
    w_back: float = 0.4         # rad/s allowed backwards against the command (6 cm/s)
    wo: float = 15.0            # rad/s observer bandwidth
    # report
    move_min: float = 0.2       # drive |setpoint| rad/s that counts as "asked to move"
    err_min: float = 0.05       # steer |error| rad
    bind_tol: float = 0.02      # duty: within this of a window edge = binding
    progress_frac: float = 0.25
    t_progress: float = 3.0     # s average of progress
    t_report: float = 2.0       # s of "cannot progress" before reporting
    t_conflict: float = 0.3     # s of conflict before reporting "overload" (harness: 0 false
                                # alarms in 1200 normal drives at 0.3; conflict = physically
                                # impossible within the limits, so waiting longer only rolls)
    # measured current (the boards' sensors)
    use_measured: bool = True
    meas_tau: float = 0.2       # s low-pass on |measured| before it heats the model
    meas_timeout: float = 0.3   # s: an older reading falls back to the estimate
    k_tau: float = 5.0          # s, measured/estimated ratio filter
    k_min_current: float = 1.0  # A: below this estimate the ratio is not learned
    xcheck_abs: float = 2.0     # A
    xcheck_rel: float = 0.5
    xcheck_time: float = 3.0    # s
    # traction rule (drive joints, needs a ground speed)
    traction: bool = True
    lambda_max: float = 0.3     # slip ratio allowed at speed
    dw_min: float = 1.5         # rad/s allowed over the ground near standstill
    alpha_t: float = 15.0       # 1/s (headroom over the steady push: alpha_t B / b0)
    ground_timeout: float = 0.3 # s
    t_slip_report: float = 1.0  # s of sliding back against the command (ground speed) or of
                                # roll-away overriding traction -> "slipping, cannot hold"
    # parked hold on a slope (drive joints, not asked to move)
    w_stall: float = 0.3        # rad/s: "not turning"
    heat_hold: float = 0.9      # heat at which a parked hold above i_cont is flagged
    t_hold: float = 1.0         # s of that


@dataclass
class CbfJoint:
    state: str = OK
    heat: float = 0.0
    current: float = 0.0
    w_hat: float = 0.0
    d_hat: float = 0.0
    init: bool = False
    s: int = 0                  # commanded direction (0 = not asked to move)
    lo: float = -1.0            # heat window given to the PID
    hi: float = 1.0
    u_r: float = None           # roll-away minimum push (signed bound), or None
    slack: float = 0.0          # A over the heat limit that roll-away needed (last step)
    binding: bool = False
    prog_f: float = 0.0
    tgt: float = 0.0            # |commanded speed| (drive), for the progress test
    t_bad: float = 0.0
    t_conf: float = 0.0
    t_hot: float = 0.0
    # measured current
    i_meas_f: float = None      # low-passed |measured| (A), None until a reading
    i_est: float = 0.0          # model estimate (A, signed)
    src: str = "model"          # which one heated the model last step
    k: float = 1.0              # measured / estimated
    t_mis: float = 0.0
    mismatch: bool = False
    # traction
    u_t: float = None           # traction maximum push (signed bound), or None
    trac_bind: bool = False
    t_slipc: float = 0.0
    w_g_prev: float = None
    dw_g: float = 0.0
    slip_hold: bool = False     # roll-away overrode traction for t_slip_report
    events: list = field(default_factory=list)


class CbfFilter:
    """Same interface as StallGuard (update -> duty windows, overloaded, clear, status),
    plus post(joint, u): the hard rule applied after the PID."""

    def __init__(self, motors, cfg: CbfConfig = None, cfgs=None):
        self.motors = dict(motors)
        self.cfg = cfg or CbfConfig()
        self.cfgs = dict(cfgs or {})
        self.j = {n: CbfJoint() for n in self.motors}
        self.t = 0.0
        self.dt = 0.01
        self.meas = {}              # joint -> (A, t of reading)
        self.ground = {}            # drive joint -> (rad/s, t)

    def set_measured(self, currents, t=None):
        """Current sensor readings {joint: A} (signed or not). t: their time on this filter's
        clock (default now)."""
        t = self.t if t is None else t
        for j, a in currents.items():
            if a is not None and math.isfinite(a):
                self.meas[j] = (float(a), t)

    def set_ground(self, rates, t=None):
        """Ground speed under each drive wheel along its rolling direction {joint: rad/s}
        (slip detector reference / wheel radius). Without it the traction rule is off."""
        t = self.t if t is None else t
        for j, w in rates.items():
            if w is not None and math.isfinite(w):
                self.ground[j] = (float(w), t)

    def config(self, joint):
        return self.cfgs.get(joint, self.cfg)

    @staticmethod
    def heat_limit(c, h):
        """Allowed |current| (A) from the heat barrier."""
        k = (c.i_peak / c.i_cont) ** 2          # alpha_h * tau
        return c.i_cont * math.sqrt(max(0.0, h + k * (1.0 - h)))

    def update(self, dt, u_last, speeds, wants_move, slipping=None, direction=None,
               targets=None):
        self.t += dt
        self.dt = dt
        direction = direction or {}
        targets = targets or {}
        out = {}
        for name, m in self.motors.items():
            c, g = self.config(name), self.j[name]
            w = speeds.get(name)
            if w is None or not math.isfinite(w):
                continue
            u = u_last.get(name, 0.0)
            drive = name.endswith("_drive")
            # observer on the speed model (drive): w_hat, d_hat
            if drive:
                if not g.init:
                    g.w_hat, g.init = w, True
                e = w - g.w_hat
                g.w_hat += dt * (c.b0 * u - c.a * g.w_hat + g.d_hat + 2 * c.wo * e)
                g.d_hat += dt * (c.wo ** 2 * e)
            ws = g.w_hat if drive else w
            g.i_est = m.current(u, ws)
            i_heat = self._heat_current(name, c, g, dt)
            g.current = math.copysign(i_heat, g.i_est) if g.i_est else i_heat
            if c.tau_th > 0.0:
                g.heat += dt / c.tau_th * ((i_heat / c.i_cont) ** 2 - g.heat)
            move = bool(wants_move.get(name, False))
            g.s = direction.get(name, 0) if move else 0
            g.tgt = targets.get(name, 0.0)
            if not move and g.state in (LIMITED, OVERLOAD):
                self.clear(name, "command stopped")
            if move and g.state == HOLD_HOT:
                g.t_hot = 0.0
                self._go(g, name, OK, "moving again")
            if not move:
                g.lo, g.hi, g.u_r = -1.0, 1.0, None
            else:
                g.lo, g.hi = m.duty_window(self.heat_limit(c, g.heat) / g.k, ws)
                g.u_r = None
                if drive and c.rollaway and g.s != 0:
                    need = (-c.alpha_r * (g.s * g.w_hat + c.w_back)
                            - g.s * (g.d_hat - c.a * g.w_hat)) / c.b0
                    g.u_r = g.s * need          # signed: u*s >= need
                self._traction(name, c, g, dt)
            if not (drive and move):
                g.u_t, g.trac_bind = None, False
            if drive and not move:
                self._hold_check(name, c, g, dt)
            # report bookkeeping (progress along the command)
            g.prog_f += dt / (c.t_progress + dt) * ((w * g.s if g.s else 0.0) - g.prog_f)
            out[name] = (g.lo, g.hi)
        return out

    def _heat_current(self, name, c, g, dt):
        """|current| (A) that heats the thermal model: the sensor when fresh, else the model.
        Also learns k = measured/estimated and cross-checks the two."""
        est = abs(g.i_est)
        r = self.meas.get(name)
        if not c.use_measured or r is None or self.t - r[1] > c.meas_timeout:
            g.src = "model"
            return est
        a = dt / (c.meas_tau + dt)
        g.i_meas_f = abs(r[0]) if g.i_meas_f is None else g.i_meas_f + a * (abs(r[0]) - g.i_meas_f)
        g.src = "sensor"
        if est >= c.k_min_current:
            ratio = min(2.0, max(0.5, g.i_meas_f / est))
            g.k += dt / (c.k_tau + dt) * (ratio - g.k)
        off = abs(g.i_meas_f - est) > max(c.xcheck_abs, c.xcheck_rel * est)
        g.t_mis = g.t_mis + dt if off else max(0.0, g.t_mis - dt)
        if g.t_mis >= c.xcheck_time and not g.mismatch:
            g.mismatch = True
            g.events.append((round(self.t, 3), name, g.state, g.state,
                             f"current sensor {g.i_meas_f:.1f} A vs model {est:.1f} A for "
                             f"{c.xcheck_time:g} s: sensor fault or wrong motor model"))
        elif g.t_mis == 0.0 and g.mismatch:
            g.mismatch = False
            g.events.append((round(self.t, 3), name, g.state, g.state,
                             "current sensor and model agree again"))
        return g.i_meas_f

    def _traction(self, name, c, g, dt):
        """Maximum push from the slip barrier (sets g.u_t and narrows the duty window)."""
        g.u_t = None
        r = self.ground.get(name)
        if not (c.traction and g.s != 0 and name.endswith("_drive")) or r is None \
                or self.t - r[1] > c.ground_timeout:
            g.trac_bind, g.w_g_prev = False, None
            return
        wg = r[0]
        if g.w_g_prev is not None:
            g.dw_g += dt / (0.1 + dt) * ((wg - g.w_g_prev) / dt - g.dw_g)
        g.w_g_prev = wg
        s = g.s
        sigma = s * (g.w_hat - wg)
        b = max(c.lambda_max * abs(wg), c.dw_min) - sigma
        cap = (c.alpha_t * b + s * g.dw_g + s * (c.a * g.w_hat - g.d_hat)) / c.b0
        cap = max(cap, 0.0)                      # never drives the wheel backwards
        g.u_t = s * cap
        edge = g.hi if s > 0 else g.lo
        if s * g.u_t < s * edge:                 # tighter than heat: it is the window edge
            if s > 0:
                g.hi = max(g.u_t, g.lo)
            else:
                g.lo = min(g.u_t, g.hi)

    def post(self, name, u):
        """After the PID (clamped to the heat window): enforce the hard roll-away rule,
        letting the heat window give way (slack) if it must. -> final duty."""
        g = self.j.get(name)
        if g is None:
            return u
        c, m = self.config(name), self.motors[name]
        conflict = False
        g.slack = 0.0
        g.trac_bind = g.u_t is not None and g.s != 0 and u * g.s >= g.u_t * g.s - c.bind_tol
        over = False
        gr = self.ground.get(name)
        if g.s != 0 and gr is not None and self.t - gr[1] <= c.ground_timeout and \
                g.s * gr[0] < -c.w_back:
            over = True                         # the rover slides back under the wheel
        if g.u_r is not None:
            s = g.s
            if g.u_t is not None and g.u_r * s > g.u_t * s + 1e-9 and u * s < g.u_r * s:
                over = True                     # roll-away beats traction
            if u * s < g.u_r * s:               # PID pushes less than roll-away needs
                edge = g.hi if s > 0 else g.lo
                if g.u_r * s > edge * s + 1e-9:  # beyond the heat window: soft gives way
                    conflict = True
                    g.slack = abs(m.current(g.u_r, g.w_hat)) - self.heat_limit(c, g.heat)
                u = g.u_r
            if abs(u) > 1.0:                    # beyond the actuator: cannot be met
                conflict = True
                u = math.copysign(1.0, u)
        g.binding = g.s != 0 and (conflict or abs(u) >= 1.0 - c.bind_tol
                                  or (u >= g.hi - c.bind_tol and g.hi < 1.0 and g.s > 0)
                                  or (u <= g.lo + c.bind_tol and g.lo > -1.0 and g.s < 0))
        g.t_slipc = g.t_slipc + self.dt if over else max(0.0, g.t_slipc - self.dt)
        if g.t_slipc >= c.t_slip_report and not g.slip_hold:
            g.slip_hold = True
            g.events.append((round(self.t, 3), name, g.state, g.state,
                             "slipping, cannot hold: the rover slides back against the "
                             "command (or roll-away needs more push than traction allows)"))
        elif g.t_slipc == 0.0 and g.slip_hold:
            g.slip_hold = False
        self._report(name, c, g, conflict)
        return u

    def _report(self, name, c, g, conflict):
        dt = self.dt
        slow = g.prog_f < c.progress_frac * max(g.tgt, c.move_min)
        bad = g.s != 0 and g.binding and slow
        g.t_bad = g.t_bad + dt if bad else max(0.0, g.t_bad - dt)
        g.t_conf = g.t_conf + dt if (conflict and g.s != 0) else max(0.0, g.t_conf - dt)
        if g.state == OK:
            if g.t_conf >= c.t_conflict:
                self._go(g, name, OVERLOAD, f"roll-away needs more than the heat budget / "
                         f"full duty for {c.t_conflict:g} s (heat {g.heat:.2f}): cannot "
                         "hold or climb here")
            elif g.t_bad >= c.t_report:
                self._go(g, name, LIMITED, f"{'traction' if g.trac_bind else 'heat/clamp'} "
                         f"limit binds and no progress for "
                         f"{c.t_report:g} s (heat {g.heat:.2f}): cannot progress")

    def _go(self, g, joint, state, why):
        g.events.append((round(self.t, 3), joint, g.state, state, why))
        del g.events[:-20]
        g.state = state

    def _hold_check(self, name, c, g, dt):
        """Parked: holding above i_cont with the heat budget nearly spent -> HOLD_HOT."""
        hot = abs(g.w_hat) < c.w_stall and abs(g.current) > c.i_cont and g.heat >= c.heat_hold
        if hot:
            g.t_hot += dt
            if g.state == OK and g.t_hot >= c.t_hold:
                self._go(g, name, HOLD_HOT, f"parked hold at {abs(g.current):.0f} A (over the "
                         f"{c.i_cont:g} A rating), heat {g.heat:.2f}: it will overheat here")
        else:
            g.t_hot = 0.0
            if g.state == HOLD_HOT and abs(g.current) <= c.i_cont:
                self._go(g, name, OK, "hold back under the continuous rating")

    def hot_holds(self):
        """Parked drives whose hold is overheating: the parked supervisor's cue."""
        return sorted(n for n, g in self.j.items() if g.state == HOLD_HOT)

    def traction_limited(self):
        """Drive joints whose push the traction rule is holding back right now."""
        return sorted(n for n, g in self.j.items() if g.trac_bind)

    def sensor_mismatch(self):
        return sorted(n for n, g in self.j.items() if g.mismatch)

    def overloaded(self):
        """Joints reporting "cannot progress" (either cause): the planner's cue."""
        return sorted(n for n, g in self.j.items() if g.state in (LIMITED, OVERLOAD))

    def clear(self, joint, why):
        g = self.j[joint]
        g.t_bad = g.t_conf = g.t_hot = 0.0
        if g.state != OK:
            self._go(g, joint, OK, why)

    def reset(self):
        for g in self.j.values():
            heat = g.heat
            g.__init__()
            g.heat = heat

    def status(self):
        return {n: dict(state=g.state, current=round(g.current, 2), heat=round(g.heat, 3),
                        slack=round(g.slack, 2), d_hat=round(g.d_hat, 2),
                        i_est=round(g.i_est, 2), src=g.src, k=round(g.k, 3),
                        lo=round(g.lo, 3), hi=round(g.hi, 3),
                        u_t=None if g.u_t is None else round(g.u_t, 3),
                        u_r=None if g.u_r is None else round(g.u_r, 3),
                        traction=g.trac_bind, slip_hold=g.slip_hold, mismatch=g.mismatch)
                for n, g in self.j.items()}

    def blocked(self):
        return []

    def pop_events(self):
        ev = [e for g in self.j.values() for e in g.events]
        for g in self.j.values():
            g.events = []
        return sorted(ev)
