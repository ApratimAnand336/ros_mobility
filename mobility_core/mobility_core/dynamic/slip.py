"""Slip detection: are the wheels telling the truth about how the rover moves?

Wheel speed is only body speed if the tyres grip. When a wheel spins (sand, a slippery
patch) or skids, everything that trusts wheel speed is fooled: the slope estimator's
"own acceleration", the parked calibration, odometry, and the speed loops themselves.
Three independent checks, each catching what the others miss:

1. Rigid-body consistency (one wheel slipping). Each wheel's ground velocity
   v_i = w_i r (cos d_i, sin d_i) must fit ONE rigid-body motion (vx, vy, wz) of the
   chassis. A wheel whose velocity is far from the least-squares fit is slipping.
   Blind when all four wheels slip together.
2. Acceleration consistency (all wheels, onset). The body acceleration implied by the
   wheels (d v/dt + w x v) must match what the IMU measures (specific force + gravity).
   A spin-up or a skid makes them disagree immediately. Blind once the slip is steady.
3. Speed consistency (all wheels, steady). A reference speed v_ref integrates the IMU
   acceleration and is pulled to the wheel speed only while no slip is flagged. During a
   steady spin the wheels report speed the IMU never saw. The IMU integration drifts (a
   1 deg gravity error is 0.17 m/s^2), so this check is limited to max_latch seconds,
   after which v_ref is re-synchronised and the slip state is "unknown -> trust wheels".

Each flag needs on_time to rise and off_time to clear (debounce). Outputs: per-wheel
flags, a vehicle flag, v_ref, a per-wheel slip ratio and a "stuck" flag (wheels driven but
the IMU-based speed near zero). Needs the gravity estimate from SlopeEstimator for checks
2 and 3; without it only check 1 runs.
"""
import math
from dataclasses import dataclass

import numpy as np


@dataclass
class SlipConfig:
    resid_abs: float = 0.12       # m/s, check 1: a wheel this far from the rigid fit ...
    resid_rel: float = 0.25       # ... or this fraction of the body speed, whichever larger
    accel_thresh: float = 1.2     # m/s^2, check 2
    speed_abs: float = 0.12       # m/s, check 3: |v_wheels - v_ref| above this ...
    speed_rel: float = 0.25       # ... or this fraction of |v_ref|
    filter_tau: float = 0.1       # s, same low-pass on IMU and wheel-derived acceleration
    ref_tau: float = 0.3          # s, how fast v_ref follows the wheels when no slip
    on_time: float = 0.1          # s, a condition must hold this long to raise a flag
    off_time: float = 0.4         # s, and be clear this long to drop it
    max_latch: float = 3.0        # s, check 3 is trusted at most this long
    stuck_cmd: float = 0.08       # m/s, wheels driven at least this fast ...
    stuck_progress: float = 0.2   # ... while the IMU-based speed along the wheels' direction
                                  # is below this fraction of the wheel speed (stalled, or
                                  # sliding back while the wheels spin forward) ...
    stuck_time: float = 0.8       # s, ... this long, during a vehicle slip -> stuck.
                                  # Latched until the wheels stop: the IMU reference drifts
                                  # within seconds (Unity: to 1 m/s while really stuck), so
                                  # stuck is decided at the slip onset, not re-measured.


class _Debounce:
    def __init__(self):
        self.on, self.t_true, self.t_false = False, 0.0, 0.0

    def __call__(self, cond, dt, on_time, off_time):
        if cond:
            self.t_true += dt
            self.t_false = 0.0
            if self.t_true >= on_time:
                self.on = True
        else:
            self.t_false += dt
            self.t_true = 0.0
            if self.t_false >= off_time:
                self.on = False
        return self.on


class SlipDetector:
    def __init__(self, stations, wheel_radius, cfg: SlipConfig = None):
        self.st = list(stations)
        self.r = wheel_radius
        self.cfg = cfg or SlipConfig()
        rows = []
        for s in self.st:
            rows += [[1.0, 0.0, -s.y], [0.0, 1.0, s.x]]
        self.M = np.asarray(rows)
        self.Mp = np.linalg.pinv(self.M)
        self.reset()

    def reset(self):
        self.wheel = {s.name: _Debounce() for s in self.st}
        self.vehicle_acc = _Debounce()
        self.vehicle_spd = _Debounce()
        self.stuck_t = 0.0
        self.stuck = False
        self.v_ref = None
        self.v_lp = self.v_lp_prev = None
        self.a_imu_lp = None
        self.latch_t = 0.0
        self.out = dict(wheel={s.name: False for s in self.st}, vehicle=False, any=False,
                        stuck=False, v_ref=(0.0, 0.0), v_wheels=(0.0, 0.0), resid={},
                        accel_mismatch=0.0, ratio={}, ground={})

    def update(self, dt, wheel_speed, steer, gyro=None, accel=None, g=None, v_cmd=None):
        """wheel_speed {name: rad/s}, steer {name: rad}; gyro, accel (specific force) and g
        (gravity estimate) in the rover frame or None; v_cmd: commanded body speed (m/s)
        for the stuck check. -> dict (also kept as .out)."""
        c = self.cfg
        if dt <= 0.0 or any(s.name not in wheel_speed or s.name not in steer for s in self.st):
            return self.out
        vw = []
        for s in self.st:
            v = wheel_speed[s.name] * self.r
            vw += [v * math.cos(steer[s.name]), v * math.sin(steer[s.name])]
        vw = np.asarray(vw)
        sol = self.Mp @ vw
        resid = (vw - self.M @ sol).reshape(-1, 2)
        vx, vy, wz = (float(x) for x in sol)
        speed = math.hypot(vx, vy)
        # 1. rigid-body consistency
        flags, res_out = {}, {}
        for i, s in enumerate(self.st):
            r = float(np.hypot(*resid[i]))
            res_out[s.name] = r
            flags[s.name] = self.wheel[s.name](r > max(c.resid_abs, c.resid_rel * speed), dt,
                                               c.on_time, c.off_time)
        # 2./3. need the IMU and a gravity estimate
        veh, mismatch = False, 0.0
        a = dt / (c.filter_tau + dt)
        v_now = np.array([vx, vy])
        if self.v_lp is None:
            self.v_lp = self.v_lp_prev = v_now.copy()
        self.v_lp_prev = self.v_lp.copy()
        self.v_lp = self.v_lp + a * (v_now - self.v_lp)
        if self.v_ref is None:
            self.v_ref = v_now.copy()
        if accel is not None and g is not None and gyro is not None:
            a_imu = np.array([accel[0] + g[0], accel[1] + g[1]])   # body acceleration
            if self.a_imu_lp is None:
                self.a_imu_lp = a_imu.copy()
            self.a_imu_lp = self.a_imu_lp + a * (a_imu - self.a_imu_lp)
            dv = (self.v_lp - self.v_lp_prev) / dt
            wxv = np.array([-gyro[2] * self.v_lp[1], gyro[2] * self.v_lp[0]])
            a_wheels = dv + wxv
            mismatch = float(np.hypot(*(a_wheels - self.a_imu_lp)))
            raw_acc = mismatch > c.accel_thresh
            acc_flag = self.vehicle_acc(raw_acc, dt, c.on_time, c.off_time)
            # reference speed: IMU-propagated (rotate with yaw rate), wheel-corrected if grip
            rot = np.array([self.v_ref[1] * gyro[2], -self.v_ref[0] * gyro[2]])
            self.v_ref = self.v_ref + (a_imu + rot) * dt
            dspd = float(np.hypot(*(v_now - self.v_ref)))
            raw_spd = dspd > max(c.speed_abs, c.speed_rel * float(np.hypot(*self.v_ref)))
            spd_flag = self.vehicle_spd(raw_spd, dt, c.on_time, c.off_time)
            veh = acc_flag or spd_flag
            self.latch_t = self.latch_t + dt if veh else 0.0
            if self.latch_t > c.max_latch:
                # Integration no longer trustworthy: re-sync and start over.
                self.v_ref = v_now.copy()
                self.vehicle_acc.on = self.vehicle_spd.on = False
                self.latch_t, veh = 0.0, False
            # Pull v_ref to the wheels only while nothing (not even a not-yet-debounced
            # condition) says they slip, or the reference would follow the slip.
            if not (veh or raw_acc or raw_spd or any(flags.values())):
                k = dt / (c.ref_tau + dt)
                self.v_ref = self.v_ref + k * (v_now - self.v_ref)
        else:
            self.v_ref = v_now.copy()
        # slip ratio per wheel along its rolling direction, vs the reference speed
        ratio, ground = {}, {}
        vr = float(np.hypot(*self.v_ref))
        for s in self.st:
            d = np.array([math.cos(steer[s.name]), math.sin(steer[s.name])])
            # rigid-body ground speed at this wheel from v_ref (wz from the wheel fit)
            ground_v = self.v_ref + wz * np.array([-s.y, s.x])
            ground[s.name] = float(ground_v @ d)       # m/s along the rolling direction
            ratio[s.name] = (wheel_speed[s.name] * self.r - ground[s.name]) / max(vr, 0.1)
        # stuck: driven, but the body does not progress along the wheels' direction
        driven = (abs(v_cmd) if v_cmd is not None else speed) > c.stuck_cmd and \
            speed > c.stuck_cmd
        if not driven:
            self.stuck_t, self.stuck = 0.0, False
        else:
            progress = float(self.v_ref @ (v_now / speed)) / speed
            self.stuck_t = self.stuck_t + dt if (veh and progress < c.stuck_progress) else 0.0
            if self.stuck_t > c.stuck_time:
                self.stuck = True
        self.out = dict(wheel=flags, vehicle=veh, any=veh or any(flags.values()) or self.stuck,
                        stuck=self.stuck, v_ref=tuple(self.v_ref),
                        v_wheels=(vx, vy), resid=res_out, accel_mismatch=mismatch,
                        ratio=ratio, ground=ground)
        return self.out
