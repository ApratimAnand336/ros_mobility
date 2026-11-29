"""Link emulator: puts a rover-like feedback/command link between a lockstep simulator
and the controller, on the simulator's own clock (ROS-free, deterministic for a seed).

Why: Unity in lockstep (MobilityBridge lockstep, unity_adapter lockstep:=true) has a
*zero* link: the controller sees every physics state at once and its command applies at
once. The rover does not: its encoders are sampled at some rate, the samples reach the
PC late and unevenly, and the PC's command reaches the motor driver late. This class adds
exactly that, with every number set in yaml, so a test on Unity sees the rover's link
and not Unity's frame timing.

Timeline of one sample and one command (all times on the simulator clock, s):

    t_s  sample taken (first sim state at or after the sample schedule, every 1/fb_rate)
    t_r = t_s + fb_delay + jitter     feedback released to the controller ("arrives")
          controller computes u at t_r (sync_to_feedback) -> command issued at t_r
    t_a = t_r + cmd_delay + jitter    u applied by the motor driver, held until the next

Randomness is keyed to the simulator time of each sample/command (not drawn from one
running stream), so a run is repeatable even if the controller sends a different number
of idle messages from run to run.

Releases and applications never reorder (a late one holds back the ones behind it, like
a FIFO link). Drops lose a sample/command (the previous u stays applied: ZOH).

Measurement models (optional, rover-like encoders):
  steer_quant     steer angle rounded to this step, rad (12 bit / rev = 0.00153)
  drive_vel_mode  'instant' = the simulator's joint velocity; 'diff' = wheel angle change
                  over the sample interval (what an encoder count difference gives; it
                  also averages out the sim's collision-hull ripple between samples)
  vel_noise       white noise on every velocity, rad/s (std)
"""
import dataclasses
import heapq
import math
import random


@dataclasses.dataclass
class LinkConfig:
    fb_rate: float = 100.0       # Hz, encoder sample rate (0 = every sim state)
    fb_delay: float = 0.0        # s, sample -> controller
    fb_jitter: float = 0.0       # s, extra uniform [0, fb_jitter] per sample
    fb_drop: float = 0.0         # probability a sample never arrives
    cmd_delay: float = 0.0       # s, controller -> motor driver
    cmd_jitter: float = 0.0      # s, extra uniform [0, cmd_jitter] per command
    cmd_drop: float = 0.0        # probability a command never arrives
    steer_quant: float = 0.0     # rad, 0 = off
    drive_vel_mode: str = "instant"
    vel_noise: float = 0.0       # rad/s std
    seed: int = 1

    @classmethod
    def from_dict(cls, d):
        fields = {f.name for f in dataclasses.fields(cls)}
        bad = set(d) - fields
        if bad:
            raise ValueError(f"unknown link parameters: {sorted(bad)}")
        cfg = cls(**{k: v for k, v in d.items()})
        cfg.validate()
        return cfg

    def validate(self):
        for k in ("fb_rate", "fb_delay", "fb_jitter", "cmd_delay", "cmd_jitter",
                  "steer_quant", "vel_noise"):
            v = float(getattr(self, k))
            if not math.isfinite(v) or v < 0.0:
                raise ValueError(f"link.{k} = {v}: must be finite and >= 0")
        for k in ("fb_drop", "cmd_drop"):
            if not 0.0 <= float(getattr(self, k)) < 1.0:
                raise ValueError(f"link.{k} must be in [0, 1)")
        if self.drive_vel_mode not in ("instant", "diff"):
            raise ValueError("link.drive_vel_mode must be 'instant' or 'diff'")

    def is_zero(self):
        return (self.fb_delay == self.fb_jitter == self.cmd_delay == self.cmd_jitter == 0.0
                and self.fb_drop == self.cmd_drop == 0.0)


@dataclasses.dataclass
class Sample:
    t_sample: float
    t_release: float
    pos: dict            # steer joints -> rad (as measured)
    vel: dict            # all joints -> rad/s (as measured)


class LinkEmulator:
    EPS = 1e-9

    def __init__(self, cfg: LinkConfig, steer_joints, drive_joints, tol=1e-9):
        """tol: an event this close counts as now. Use half the simulator's physics step
        (its float step never lands exactly on the schedule: Unity's 0.004999993 s)."""
        cfg.validate()
        self.EPS = float(tol)
        self.cfg = cfg
        self.steer, self.drive = list(steer_joints), list(drive_joints)
        self.next_sample = None          # scheduled time of the next sample
        self.in_flight = []              # heap of (t_release, n, Sample)
        self.cmds = []                   # heap of (t_apply, n, u)
        self.u = {j: 0.0 for j in self.steer + self.drive}
        self.last_release = -math.inf
        self.last_apply = -math.inf
        self._n = 0
        self._prev_drive = None          # (t, {joint: wheel angle}) for 'diff'
        self.stats = dict(samples=0, dropped_fb=0, commands=0, dropped_cmd=0)

    # -- feedback ---------------------------------------------------------------------
    def on_state(self, t, pos, vel, drive_pos=None):
        """A simulator state at time t. Takes a sample if one is due. pos: steer angles,
        vel: joint rates, drive_pos: wheel angles (needed for drive_vel_mode 'diff')."""
        c = self.cfg
        if self.next_sample is None:
            self.next_sample = t
        if c.fb_rate > 0.0 and t + self.EPS < self.next_sample:
            return False
        if c.fb_rate > 0.0:
            period = 1.0 / c.fb_rate
            self.next_sample += period
            if self.next_sample <= t + self.EPS:          # fell behind: keep the phase
                self.next_sample += period * math.ceil((t + self.EPS - self.next_sample) / period)
        rng = self._rng("fb", t)
        m_pos, m_vel = {}, {}
        for j in self.steer:
            if j in pos:
                m_pos[j] = self._quant(pos[j])
            if j in vel:
                m_vel[j] = self._noisy(rng, vel[j])
        diff = c.drive_vel_mode == "diff" and drive_pos is not None
        for j in self.drive:
            if diff:
                if self._prev_drive is not None and j in drive_pos and \
                        j in self._prev_drive[1] and t > self._prev_drive[0]:
                    m_vel[j] = self._noisy(rng, (drive_pos[j] - self._prev_drive[1][j])
                                           / (t - self._prev_drive[0]))
                elif j in vel:
                    m_vel[j] = self._noisy(rng, vel[j])
            elif j in vel:
                m_vel[j] = self._noisy(rng, vel[j])
        if diff:
            self._prev_drive = (t, dict(drive_pos))
        self.stats["samples"] += 1
        if c.fb_drop > 0.0 and rng.random() < c.fb_drop:
            self.stats["dropped_fb"] += 1
            return True
        t_r = t + c.fb_delay + (rng.uniform(0.0, c.fb_jitter) if c.fb_jitter else 0.0)
        t_r = max(t_r, self.last_release)                  # FIFO: never overtake
        self.last_release = t_r
        self._n += 1
        heapq.heappush(self.in_flight, (t_r, self._n, Sample(t, t_r, m_pos, m_vel)))
        return True

    def due_feedback(self, t):
        """Samples that have arrived by time t, oldest first."""
        out = []
        while self.in_flight and self.in_flight[0][0] <= t + self.EPS:
            out.append(heapq.heappop(self.in_flight)[2])
        return out

    # -- commands ---------------------------------------------------------------------
    def on_command(self, t, u):
        """The controller issued u at time t."""
        c = self.cfg
        self.stats["commands"] += 1
        rng = self._rng("cmd", t)
        if c.cmd_drop > 0.0 and rng.random() < c.cmd_drop:
            self.stats["dropped_cmd"] += 1
            return
        t_a = t + c.cmd_delay + (rng.uniform(0.0, c.cmd_jitter) if c.cmd_jitter else 0.0)
        t_a = max(t_a, self.last_apply)
        self.last_apply = t_a
        self._n += 1
        heapq.heappush(self.cmds, (t_a, self._n, dict(u)))

    def applied(self, t):
        """The u the motor driver applies from time t on (latest command arrived by t)."""
        while self.cmds and self.cmds[0][0] <= t + self.EPS:
            self.u.update(heapq.heappop(self.cmds)[2])
        return dict(self.u)

    # -- scheduling -------------------------------------------------------------------
    def next_event(self, t):
        """Earliest time after t at which something changes: a sample is due, a sample
        arrives or a command is applied. inf if nothing is scheduled."""
        cands = [math.inf]
        if self.cfg.fb_rate > 0.0 and self.next_sample is not None:
            cands.append(self.next_sample)
        if self.in_flight:
            cands.append(self.in_flight[0][0])
        if self.cmds:
            cands.append(self.cmds[0][0])
        later = [x for x in cands if x > t + self.EPS]
        return min(later) if later else math.inf

    def reset_commands(self):
        self.cmds.clear()
        self.last_apply = -math.inf
        self.u = {j: 0.0 for j in self.u}

    # -- measurement models -----------------------------------------------------------
    def _quant(self, x):
        q = self.cfg.steer_quant
        return round(x / q) * q if q > 0.0 else x

    def _noisy(self, rng, x):
        s = self.cfg.vel_noise
        return x + rng.gauss(0.0, s) if s > 0.0 else x

    def _rng(self, kind, t):
        return random.Random(f"{self.cfg.seed}:{kind}:{round(t * 1e6)}")
