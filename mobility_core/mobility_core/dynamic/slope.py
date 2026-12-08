"""Slope feedforward: estimate where gravity points in the rover frame, then give each drive
wheel the extra duty that cancels the gravity component along its rolling direction.

Why not just the IMU's tilt: an accelerometer measures specific force f = a - g. At rest
f = -g, so its direction gives the tilt. But while the rover speeds up or brakes, a != 0,
and "tilted" and "accelerating" look the same: braking on flat ground reads as nose-down.
Feeding that into the drive would push the wrong way during every hard stop.

SlopeEstimator (complementary filter, rover frame x fwd, y left, z up):
  predict  g_hat <- g_hat - (w x g_hat) dt      gyro: fast, but drifts
  correct  g_meas = a_own - f                    a_own = d v_body/dt + w x v_body
           g_hat  <- g_hat + k (G * g_meas/|g_meas| - g_hat),  k = trust * dt / (tau + dt)
  v_body comes from the wheels (body_twist_from_wheels), so the rover's own acceleration
  is removed before the accelerometer is trusted. f and v_body go through the SAME low-pass
  filter so a transient cannot appear in one and not the other (a mismatch would read as
  a fake slope). trust = 0 (gyro only) while slipping (wheel speed then lies about a_own),
  when |g_meas| is far from G (something unmodelled: bumps, impacts), or when the own
  acceleration is above max_accel.
  It never uses the IMU's own orientation output: on the rover that may be a fusion that
  has exactly this problem, and in Unity it is ground truth (too good to test with).

SlopeFeedforward: per drive wheel at steer angle d (rolling direction (cos d, sin d)):
  s_i   = -(g_hat . dir_i) / G           sin of the slope along the wheel (+ = uphill)
  u_i   = k_slope * share_i * soft_deadband(s_i), clamped to max_duty, rate-limited
  k_slope = duty per unit sin: the duty whose stall torque carries a quarter of the rover's
  weight on a vertical wall. Calibrate it on a known ramp (extra duty / sin(ramp)); the
  motor-model value (k_slope_from_motor) is only for sim.
  share_i: load share from the static weight transfer with the CG at cg_height above the
  contact plane (0 = equal shares, the default until the CG height is known):
      N_i / N_mean = 1 + 4 h (g_x x_i / sum x^2 + g_y y_i / sum y^2) / (-g_z)
  This is a traction-aware split of the same total; the total gravity load is unchanged.

Everything is opt-in (k_slope = 0 -> no output).
"""
import math
from dataclasses import dataclass

G = 9.80665


def k_slope_from_motor(mass, wheel_radius, motor, n_drive=4):
    """Sim only: duty per unit sin(slope) for the motor model (tau = G kt V u / R at
    standstill; back-EMF is the velocity feedforward's job, so this is exact on top of kv).
    """
    torque_per_duty = motor.gear_ratio * motor.kt * motor.v_bus / motor.resistance \
        * motor.efficiency
    return mass * G * wheel_radius / n_drive / torque_per_duty


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _norm(a):
    return math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])


@dataclass
class SlopeEstimatorConfig:
    tau: float = 1.0                # s, how slowly the accelerometer corrects the gyro
    # Standing still, the accelerometer reads gravity even when the slip detector objects
    # (it judges slip against THIS estimate: a bad start, e.g. a knock at power-on, would
    # otherwise flag slip forever and never be corrected). Trust while slipping but still.
    still_speed: float = 0.03       # m/s, wheel-derived body speed counted as standing
    still_trust: float = 0.5
    still_mag_tol: float = 0.03     # ... and only if |f| (filtered over still_tau) is
                                    # within 3 % of G for still_time: a body accelerating
                                    # while its wheels are still (a slide) changes |f|
    still_tau: float = 1.0          # s, filter for that test (rides out vibration)
    still_time: float = 1.0         # s
    still_jump: float = 0.5         # m/s^2, and no sample while the fast-filtered f is
                                    # this far from the slow one (a change under way)
    filter_tau: float = 0.1         # s, low-pass on f and on v_body (the same filter)
    compensate_accel: bool = True   # remove the rover's own acceleration (wheel speed)
    max_mismatch: float = 0.15      # skip the correction if ||g_meas| - G| / G is above this
    max_accel: float = 3.0          # m/s^2, skip the correction above this own acceleration
    use_gyro: bool = True


class SlopeEstimator:
    def __init__(self, cfg: SlopeEstimatorConfig = None):
        self.cfg = cfg or SlopeEstimatorConfig()
        self.reset()

    def reset(self):
        self.g = None                # gravity in the rover frame, m/s^2 (None = not started)
        self.f_lp = None
        self.v_lp = None
        self.v_lp_prev = None
        self.trust = 0.0
        self.a_own = (0.0, 0.0, 0.0)
        self.f_still = None
        self.t_still = 0.0

    @property
    def ready(self):
        return self.g is not None

    def update(self, dt, gyro, accel, v_body=None, slipping=False):
        """One IMU sample. gyro (rad/s) and accel (specific force, m/s^2) in the rover
        frame; v_body = (vx, vy) m/s from the wheels (None: no compensation)."""
        c = self.cfg
        if dt <= 0.0 or not all(math.isfinite(x) for x in (*gyro, *accel)):
            return
        if self.g is None:
            # Start only while standing still: at rest f = -g exactly. Started on the move,
            # the first estimate would carry the rover's acceleration as a fake tilt.
            if v_body is not None and math.hypot(v_body[0], v_body[1]) > 0.05:
                return
            n = _norm(accel) or G
            self.g = tuple(-x / n * G for x in accel)     # assume at rest at start
            self.f_lp = tuple(accel)
            v = (v_body[0], v_body[1], 0.0) if v_body is not None else (0.0, 0.0, 0.0)
            self.v_lp = self.v_lp_prev = v
            return
        a = dt / (c.filter_tau + dt) if c.filter_tau > 0.0 else 1.0
        self.f_lp = tuple(fp + a * (f - fp) for fp, f in zip(self.f_lp, accel))
        v = (v_body[0], v_body[1], 0.0) if v_body is not None else self.v_lp
        self.v_lp_prev = self.v_lp
        self.v_lp = tuple(vp + a * (x - vp) for vp, x in zip(self.v_lp, v))

        if c.use_gyro:
            wxg = _cross(gyro, self.g)
            g = tuple(gi - wi * dt for gi, wi in zip(self.g, wxg))
            n = _norm(g)
            self.g = tuple(x / n * G for x in g)

        if c.compensate_accel and v_body is not None:
            dv = tuple((x - p) / dt for x, p in zip(self.v_lp, self.v_lp_prev))
            wxv = _cross(gyro, self.v_lp)
            self.a_own = tuple(d + w for d, w in zip(dv, wxv))
        else:
            self.a_own = (0.0, 0.0, 0.0)
        g_meas = tuple(ao - f for ao, f in zip(self.a_own, self.f_lp))
        n = _norm(g_meas)
        trust = 1.0
        still = v_body is not None and math.hypot(v_body[0], v_body[1]) < c.still_speed
        b = dt / (c.still_tau + dt)
        self.f_still = tuple(accel) if self.f_still is None else \
            tuple(fs + b * (f - fs) for fs, f in zip(self.f_still, accel))
        if still and abs(_norm(self.f_still) - G) / G < c.still_mag_tol:
            self.t_still += dt
        else:
            self.t_still = 0.0
        if n < 1e-6 or abs(n - G) / G > c.max_mismatch or _norm(self.a_own) > c.max_accel:
            trust = 0.0
        elif slipping:
            settled = _norm(tuple(a_ - b_ for a_, b_ in zip(self.f_lp, self.f_still))) < c.still_jump
            trust = c.still_trust if self.t_still >= c.still_time and settled else 0.0
        self.trust = trust
        if trust > 0.0:
            k = trust * dt / (c.tau + dt)
            self.g = tuple(gi + k * (x / n * G - gi) for gi, x in zip(self.g, g_meas))

    def pitch_roll(self):
        """(pitch, roll) in rad, ROS convention (pitch > 0 = nose down). For logging."""
        gx, gy, gz = self.g
        return math.atan2(gx, math.hypot(gy, gz)), math.atan2(-gy, -gz)


@dataclass
class SlopeFFConfig:
    k_slope: float = 0.0       # duty per unit sin(slope); 0 = off
    cg_height: float = 0.0     # m above the contact plane, for load shares; 0 = equal
    max_duty: float = 0.3      # |slope duty| per wheel at most
    deadband: float = 0.02     # |sin| below this gives 0 (soft: the band is subtracted)
    rate_limit: float = 1.0    # duty/s per wheel; 0 = off
    min_share: float = 0.25    # load share floor (a nearly unloaded wheel still gets some)


class SlopeFeedforward:
    def __init__(self, stations, cfg: SlopeFFConfig = None):
        """stations: geometry WheelStation list (name, x, y)."""
        self.st = list(stations)
        self.cfg = cfg or SlopeFFConfig()
        self.out = {s.name: 0.0 for s in self.st}
        self.sx2 = sum(s.x * s.x for s in self.st) or 1.0
        self.sy2 = sum(s.y * s.y for s in self.st) or 1.0

    def reset(self):
        self.out = {s.name: 0.0 for s in self.st}

    def shares(self, g):
        c = self.cfg
        gx, gy, gz = g
        if c.cg_height <= 0.0 or gz >= -1e-6:
            return {s.name: 1.0 for s in self.st}
        n = len(self.st)
        return {s.name: max(c.min_share, 1.0 + n * c.cg_height *
                            (gx * s.x / self.sx2 + gy * s.y / self.sy2) / (-gz))
                for s in self.st}

    def compute(self, g, steer_angles, dt):
        """g: gravity in the rover frame (SlopeEstimator.g) or None; steer_angles:
        {wheel name: rad}. -> {wheel name: duty} (keyed by wheel, not joint)."""
        c = self.cfg
        target = {s.name: 0.0 for s in self.st}
        if c.k_slope > 0.0 and g is not None:
            sh = self.shares(g)
            for s in self.st:
                d = steer_angles.get(s.name)
                if d is None or not math.isfinite(d):
                    continue
                sin_along = -(g[0] * math.cos(d) + g[1] * math.sin(d)) / G
                mag = max(0.0, abs(sin_along) - c.deadband)
                u = math.copysign(c.k_slope * sh[s.name] * mag, sin_along)
                target[s.name] = max(-c.max_duty, min(c.max_duty, u))
        for name, u in target.items():
            if c.rate_limit > 0.0 and dt > 0.0:
                step = c.rate_limit * dt
                u = max(self.out[name] - step, min(self.out[name] + step, u))
            self.out[name] = u
        return dict(self.out)


def k_slope_from_fit(K, tau, wheel_radius, Ts=0.0):
    """Rough k_slope from the autotuner's COMMON-MODE drive fit (duty -> wheel speed, on the
    ground): a slope of angle phi decelerates the rover like an acceleration of g sin(phi),
    and the fit's initial acceleration per duty is b = K / tau (rad/s^2 per duty), so

        k_slope = g / (r * b)        (mass, torque constant and gear ratio cancel)

    Only valid if the fit was made with the wheels on the ground carrying the rover (not on
    the bench with the wheels in the air: b would be far too large). tau spans only a few
    samples, so this is rough: in Unity, 10 earlier fits gave 0.37-0.76 for a true 0.55.
    Use it as the starting value; SlopeCalibrator refines it.
    -> (k_slope or None, reason)."""
    if not (K > 0.0 and tau > 0.0 and wheel_radius > 0.0):
        return None, "no usable fit (K, tau > 0 needed)"
    if Ts > 0.0 and tau < 2.0 * Ts:
        return None, f"tau {tau:.3f} s is under 2 samples: acceleration gain not resolved"
    return G * tau / (wheel_radius * K), "rough (+/- 40 %): refine with the parked calibration"


@dataclass
class SlopeCalibConfig:
    min_slope_deg: float = 8.0     # below this, static friction holds too much of the load
    still_speed: float = 0.01      # m/s, body speed (from the wheels) counted as still
    settle_s: float = 1.5          # parked and still this long before sampling
    sample_s: float = 2.0          # average the duty over this long
    max_steer_dev: float = 0.15    # rad, wheels must point within this of straight / reversed
    alpha: float = 0.5             # weight of a new measurement in the running estimate
    k_bounds: tuple = (0.5, 2.0)   # a new k must lie within these x the current one
    learn_cg: bool = False         # also learn cg_height from the front/rear duty split.
                                   # Off: on a rigid 4-wheel chassis the split of a parked
                                   # hold between wheels is statically indeterminate (it
                                   # depends on integrator history); Unity gave 0.61 vs 0.25.


class SlopeCalibrator:
    """Learns k_slope (and cg_height) while the rover is parked still on a slope.

    Parked and still, each wheel's PID settles at exactly the duty that holds the rover
    (feedforward + integrator together), so whatever k_slope is in use:
        sum_i u_i = n * k_slope * sin(slope)          -> k_slope
        share_i = 1 + h * (g_x x_i / sum x^2 * n) / (-g_z)  (static weight transfer)
                                                       -> h (cg_height) from the
                                                          front/rear difference
    Gated: slope above min_slope_deg (static friction carries a share of small loads),
    still for settle_s, wheels straight (forward slope), not slipping. Each accepted park
    moves the estimate by alpha, within k_bounds of the current value. Checked against
    Unity: the parked duty matched the motor-model value to 1-3 % at 15 and 25 deg, and a
    live run measured k 0.564 (true 0.548). cg_height learning is off by default (see
    SlopeCalibConfig.learn_cg): the per-wheel split did not give a usable value.
    """

    def __init__(self, stations, k0=0.0, h0=0.0, cfg: SlopeCalibConfig = None):
        self.st = list(stations)
        self.cfg = cfg or SlopeCalibConfig()
        self.k, self.h = k0, h0
        self.n_updates = 0
        self.last = None              # last measurement dict (for diagnostics)
        self._t_still = 0.0
        self._acc = []

    def update(self, dt, parked, body_speed, g, steer, duty, slipping=False):
        """parked: all drive setpoints 0; body_speed m/s; g: gravity in the rover frame;
        steer {wheel: rad}; duty {wheel: total drive duty}. -> True when an estimate was
        updated."""
        c = self.cfg
        ok = (parked and not slipping and g is not None and abs(body_speed) < c.still_speed
              and all(w.name in duty and w.name in steer for w in self.st)
              and all(abs(math.remainder(steer[w.name], math.pi)) < c.max_steer_dev
                      for w in self.st))
        sin_fwd = -g[0] / G if g is not None else 0.0
        if ok and abs(sin_fwd) < math.sin(math.radians(c.min_slope_deg)):
            ok = False
        if not ok:
            self._t_still, self._acc = 0.0, []
            return False
        self._t_still += dt
        if self._t_still < c.settle_s:
            return False
        # duty along the rover's +x: a wheel reversed (steer ~ pi) pushes with -duty
        along = {w.name: duty[w.name] * (1.0 if math.cos(steer[w.name]) > 0 else -1.0)
                 for w in self.st}
        self._acc.append((along, g))
        if self._t_still < c.settle_s + c.sample_s:
            return False
        n = len(self.st)
        mean = {w.name: sum(a[w.name] for a, _ in self._acc) / len(self._acc) for w in self.st}
        gx = sum(gg[0] for _, gg in self._acc) / len(self._acc)
        gz = sum(gg[2] for _, gg in self._acc) / len(self._acc)
        s = -gx / G
        self._t_still, self._acc = 0.0, []
        total = sum(mean.values())
        k_new = total / (n * s)
        # load shares from the duty split; regress share-1 on x_i: slope = 4 h gx / (sum x^2 (-gz))
        sx2 = sum(w.x * w.x for w in self.st)
        shares = {w.name: mean[w.name] / (total / n) for w in self.st} if total != 0 else None
        h_new = None
        if shares and abs(gx) > 1e-6 and gz < 0:
            beta = sum((shares[w.name] - 1.0) * w.x for w in self.st) / sx2
            h_new = beta * sx2 * (-gz) / (n * gx)
        self.last = dict(k=k_new, h=h_new, sin=s, duty=mean)
        if k_new <= 0.0:
            return False
        if self.k > 0.0:
            lo, hi = self.cfg.k_bounds
            k_new = min(max(k_new, lo * self.k), hi * self.k)
            self.k += c.alpha * (k_new - self.k)
        else:
            self.k = k_new
        if c.learn_cg and h_new is not None and h_new >= 0.0:
            self.h = h_new if self.n_updates == 0 else self.h + c.alpha * (h_new - self.h)
        self.n_updates += 1
        return True
