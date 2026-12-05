"""PID with feedforward, for the 8 wheel loops. Pure Python, no ROS.

Output is a normalised effort u in [-out_limit, out_limit] (out_limit <= 1): PWM duty
on the real rover, converted to torque by a motor model in sim. Same code everywhere;
only the gains (in YAML) differ per domain.

    u = ff + kp*e + I + D
    ff = kv*sp + ks*sign(sp) + kr*d(sp)/dt   (drive: kv, ks; steer: kr on the setpoint rate)
    D  = -kd * d(measurement)/dt      (derivative on measurement, low-pass filtered)
    I  += ki*e*dt, only while that does not push a saturated output further
         (conditional anti-windup), and clamped to +/- i_limit.

hold_i_limit: when the setpoint is (near) zero, the integrator stays live but is
clamped to this smaller bound, so a parked wheel brakes against a slope with a
bounded effort instead of rolling away (ported from the Rover_control fix).

Two-degree-of-freedom error (opt-in: ref_delay > 0 or ref_tau > 0; both 0 = off, and the
arithmetic is then exactly the classic PID above):
    r  = setpoint delayed by ref_delay, then through a first-order lag ref_tau
    e  = r - measurement          (P and I act on this; feedforward still uses setpoint)
r is what the feedforward alone is expected to achieve, so the feedback only corrects
deviations from it. Without this, the integrator winds up on the unavoidable lag during
every setpoint ramp and overshoots; with it, a fast (disturbance-rejecting) integral can
be used. The autotuner sets ref_delay and ref_tau from the identified delay and lag.
Lag update: r += a * (d - r), a = dt / (ref_tau + dt)  (angular: on the wrapped difference).

Friction feedforward (opt-in: kf > 0; 0 = off, exactly the classic arithmetic):
    F = kf * sign(e)  while |e| > kf_band,  else 0        (e after the deadzone)
A push in the direction the joint has to move, sized below the joint's Coulomb friction
(the autotuner uses ~70 % of the identified friction). Because kf < friction, F alone can
never move the joint, so it cannot start a limit cycle; it only lowers how much P and I
must add before a stuck joint breaks free, so a soft (delay-tolerant) loop still reaches
its target. Inside kf_band it is 0, so it adds no small-signal gain (stability margins are
those of the PID alone). Meant for steer position loops; drive uses ks.

Smith predictor (opt-in: sp_K > 0; 0 = off, exactly the classic arithmetic), for velocity
loops with a known loop delay (drive behind a slow link):
    y0[k+1] = a y0[k] + (1 - a) sp_K u[k],   a = exp(-dt / sp_tau)   (model, no delay)
    y_fb    = measurement + y0[k] - y0[k - n],  n = round(sp_delay / dt)
P, I and D act on y_fb: the measurement plus what the model says has happened since the
measured sample. If the model is right, the PID sees the plant without the delay and can
be tuned as if it had none. The model state starts at the first measurement (no jump).
Not for integrating loops (steer): a plain Smith predictor does not reject constant loads
there.
"""
import math
from dataclasses import dataclass

from .slew import clamp, wrap_angle


@dataclass
class PIDGains:
    kp: float = 0.0
    ki: float = 0.0
    kd: float = 0.0
    kv: float = 0.0              # feedforward per unit setpoint
    ks: float = 0.0              # static-friction feedforward, * sign(setpoint)
    kr: float = 0.0              # feedforward per unit setpoint *rate* (steer: duty per rad/s)
    out_limit: float = 1.0       # |u| max
    i_limit: float = 1.0         # |I| max
    hold_i_limit: float = None   # |I| max at zero setpoint (None = same as i_limit)
    d_filter_tau: float = 0.02   # s, first-order low-pass on the D term (0 = off)
    slew_rate: float = 0.0       # |du/dt| max in 1/s (0 = off)
    deadzone: float = 0.0        # |error| below this counts as 0 (steer chatter)
    zero_setpoint_eps: float = 1e-3
    ref_delay: float = 0.0       # s, 2-DOF reference delay (0 and ref_tau 0 = off)
    ref_tau: float = 0.0         # s, 2-DOF reference lag
    kf: float = 0.0              # duty, friction feedforward * sign(error) (0 = off)
    kf_band: float = 0.005       # |error| at or below this: no friction push
    sp_K: float = 0.0            # Smith predictor model gain, rad/s per duty (0 = off)
    sp_tau: float = 0.0          # s, model lag
    sp_delay: float = 0.0        # s, loop delay the predictor compensates
    angular: bool = False        # wrap the error to [-pi, pi] (steer loops)


class PID:
    def __init__(self, gains: PIDGains):
        self.g = gains
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.prev_meas = None
        self.d_state = 0.0
        self.output = 0.0
        self.saturated = False
        self.error = 0.0
        self.last_sp = 0.0           # for set_gains (bumpless transfer)
        self.last_sp_rate = 0.0
        self.ref_buf = None          # 2-DOF: delayed setpoints (None = start at setpoint)
        self.ref = 0.0
        self.sp_y0 = None            # Smith predictor: model output (None = start at meas)
        self.sp_buf = None
        self.sp_corr = 0.0           # last y_fb - measurement

    def update(self, setpoint, measurement, dt, measured_rate=None, setpoint_rate=0.0,
               u_add=0.0, u_lim=None):
        """u_add: an extra duty added before the output clamp (disturbance feedforward from
        outside, e.g. the slope term in mobility_core.dynamic). It counts for saturation and
        anti-windup like the PID's own terms. 0 (the default) = the classic arithmetic.
        u_lim: optional (lo, hi) duty window, intersected with +/-out_limit, e.g. a motor
        current limit (mobility_core.dynamic.stall). The clamp, the saturated flag and the
        anti-windup all use it, so the integrator does not wind up against it. None (the
        default) = the classic arithmetic."""
        g = self.g
        lo, hi = -g.out_limit, g.out_limit
        if u_lim is not None:
            lo = max(lo, min(0.0, float(u_lim[0])))
            hi = min(hi, max(0.0, float(u_lim[1])))
        if not math.isfinite(u_add):
            u_add = 0.0
        if dt <= 0.0 or not (math.isfinite(setpoint) and math.isfinite(measurement)):
            return self.output
        ref = setpoint
        if g.ref_delay > 0.0 or g.ref_tau > 0.0:
            ref = self._reference(setpoint, dt)
        if g.sp_K > 0.0:
            if self.sp_y0 is None:
                n = int(round(g.sp_delay / dt))
                self.sp_y0 = measurement
                self.sp_buf = [measurement] * (n + 1)
            self.sp_corr = self.sp_y0 - self.sp_buf[0]
            measurement = measurement + self.sp_corr
        e = ref - measurement
        if g.angular:
            e = wrap_angle(e)
        if abs(e) < g.deadzone:
            e = 0.0
        self.error = e
        self.last_sp, self.last_sp_rate = setpoint, setpoint_rate

        # Derivative on measurement (no kick on setpoint steps), filtered.
        if measured_rate is None:
            measured_rate = 0.0 if self.prev_meas is None else (
                (wrap_angle(measurement - self.prev_meas) if g.angular
                 else measurement - self.prev_meas) / dt)
        self.prev_meas = measurement
        d_raw = -g.kd * measured_rate
        if g.d_filter_tau > 0.0:
            a = dt / (g.d_filter_tau + dt)
            self.d_state += a * (d_raw - self.d_state)
        else:
            self.d_state = d_raw

        sign = 0.0 if abs(setpoint) < g.zero_setpoint_eps else math.copysign(1.0, setpoint)
        ff = g.kv * setpoint + g.ks * sign + g.kr * setpoint_rate + u_add
        if g.kf > 0.0:
            ff += self._fc(g, e)
        p = g.kp * e

        # Conditional integration: skip if it would push a saturated output further.
        i_lim = g.i_limit
        if sign == 0.0 and g.hold_i_limit is not None:
            i_lim = g.hold_i_limit
        candidate = clamp(self.integral + g.ki * e * dt, -g.i_limit, g.i_limit)
        u_try = ff + p + candidate + self.d_state
        if lo < u_try < hi or u_try * e < 0.0:
            self.integral = candidate
        self.integral = clamp(self.integral, -i_lim, i_lim)

        u_raw = ff + p + self.integral + self.d_state
        u = clamp(u_raw, lo, hi)
        self.saturated = u_raw >= hi or u_raw <= lo
        if g.slew_rate > 0.0:
            step = g.slew_rate * dt
            u = clamp(u, self.output - step, self.output + step)
        self.output = u
        if g.sp_K > 0.0:
            # Advance the delay-free model with the duty just computed.
            a = math.exp(-dt / g.sp_tau) if g.sp_tau > 0.0 else 0.0
            self.sp_y0 = a * self.sp_y0 + (1.0 - a) * g.sp_K * u
            self.sp_buf.append(self.sp_y0)
            n = int(round(g.sp_delay / dt))
            while len(self.sp_buf) > n + 1:
                self.sp_buf.pop(0)
        return u

    def _reference(self, setpoint, dt):
        """2-DOF reference: setpoint delayed ref_delay, then lagged ref_tau."""
        g = self.g
        n = int(round(g.ref_delay / dt))
        if self.ref_buf is None:
            self.ref_buf = [setpoint] * (n + 1)
            self.ref = setpoint
        self.ref_buf.append(setpoint)
        while len(self.ref_buf) > n + 1:
            self.ref_buf.pop(0)
        delayed = self.ref_buf[0]
        if g.ref_tau > 0.0:
            a = dt / (g.ref_tau + dt)
            diff = wrap_angle(delayed - self.ref) if g.angular else delayed - self.ref
            self.ref += a * diff
        else:
            self.ref = delayed
        return self.ref

    @staticmethod
    def _fc(g, e):
        """Friction feedforward for error e (see the module docstring)."""
        if g.kf <= 0.0 or abs(e) <= g.kf_band:
            return 0.0
        return math.copysign(g.kf, e)

    def _ff(self, g, setpoint, setpoint_rate):
        sign = 0.0 if abs(setpoint) < g.zero_setpoint_eps else math.copysign(1.0, setpoint)
        return g.kv * setpoint + g.ks * sign + g.kr * setpoint_rate

    def set_gains(self, gains: PIDGains):
        """Swap gains while running without a jump in u (bumpless transfer).

        The changes in the P, feedforward and D contributions at the current error and
        setpoint are absorbed into the integrator, so the next output equals the last one
        (exactly, unless the integrator clamp or the new out_limit gets in the way).
        """
        old, new = self.g, gains
        new.angular = old.angular
        d_new = self.d_state * (new.kd / old.kd) if old.kd != 0.0 else 0.0
        jump = ((new.kp - old.kp) * self.error
                + self._ff(new, self.last_sp, self.last_sp_rate)
                - self._ff(old, self.last_sp, self.last_sp_rate)
                + self._fc(new, self.error) - self._fc(old, self.error)
                + (d_new - self.d_state))
        on_old = old.ref_delay > 0.0 or old.ref_tau > 0.0
        on_new = new.ref_delay > 0.0 or new.ref_tau > 0.0
        if on_old and not on_new:
            # The error switches from (r - y) to (setpoint - y): absorb that P change too.
            jump += new.kp * (self.last_sp - self.ref)
        if not on_new or new.ref_delay != old.ref_delay:
            self.ref_buf = None      # (re)start the reference at the current setpoint
            if on_old and on_new:
                jump += new.kp * (self.last_sp - self.ref)
        sp_old = (old.sp_K, old.sp_tau, old.sp_delay)
        sp_new = (new.sp_K, new.sp_tau, new.sp_delay)
        if sp_new != sp_old:
            # Restart the predictor at the current measurement: the correction goes to 0, so
            # the error rises by the last correction; absorb that P change too.
            if old.sp_K > 0.0:
                jump += new.kp * self.sp_corr
            self.sp_y0, self.sp_buf, self.sp_corr = None, None, 0.0
        self.integral = clamp(self.integral - jump, -new.i_limit, new.i_limit)
        self.d_state = d_new
        self.g = new
