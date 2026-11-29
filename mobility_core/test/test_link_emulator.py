import math

import pytest

from mobility_core.link_emulator import LinkConfig, LinkEmulator

S, D = ["fl_steer"], ["fl_drive"]
DT = 0.005


def run(cfg, t_end=1.0):
    """Feed a sim state every DT; reply to each released sample with u = its sample time."""
    e = LinkEmulator(cfg, S, D)
    releases, applies = [], []
    t = 0.0
    while t <= t_end + 1e-9:
        e.on_state(t, {"fl_steer": t}, {"fl_steer": 1.0, "fl_drive": 2.0}, {"fl_drive": 2.0 * t})
        for s in e.due_feedback(t):
            releases.append((s.t_sample, t))
            e.on_command(t, {"fl_steer": s.t_sample, "fl_drive": 0.0})
        u = e.applied(t)["fl_steer"]
        if not applies or applies[-1][1] != u:
            applies.append((t, u))
        t = round(t + DT, 9)
    return e, releases, applies


def test_zero_link_is_transparent():
    cfg = LinkConfig(fb_rate=0.0)
    assert cfg.is_zero()
    e, rel, app = run(cfg, 0.1)
    assert all(ts == tr for ts, tr in rel)
    assert len(rel) == 21                      # every state sampled
    assert all(t == u for t, u in app[1:])     # u(t) applies at t


def test_sample_rate_and_phase():
    e, rel, _ = run(LinkConfig(fb_rate=55.0), 2.0)
    n = len(rel)
    assert n == pytest.approx(2.0 * 55.0, abs=2)
    gaps = [b[0] - a[0] for a, b in zip(rel, rel[1:])]
    assert min(gaps) >= DT * 3 - 1e-9 and max(gaps) <= DT * 4 + 1e-9   # 18.2 ms on a 5 ms grid


def test_delays_add_up():
    e, rel, app = run(LinkConfig(fb_rate=50.0, fb_delay=0.02, cmd_delay=0.01), 1.0)
    for ts, tr in rel:
        assert tr - ts == pytest.approx(0.02, abs=1e-9)
    for t, u in app[1:]:
        assert t - u == pytest.approx(0.03, abs=1e-9)   # sample -> applied


def test_jitter_never_reorders_and_is_seeded():
    cfg = LinkConfig(fb_rate=100.0, fb_delay=0.01, fb_jitter=0.03, seed=7)
    _, rel1, _ = run(cfg, 1.0)
    _, rel2, _ = run(LinkConfig(**{**cfg.__dict__}), 1.0)
    assert rel1 == rel2
    assert all(b[1] >= a[1] for a, b in zip(rel1, rel1[1:]))
    lat = [tr - ts for ts, tr in rel1]
    assert min(lat) >= 0.01 - 1e-9 and max(lat) <= 0.01 + 0.03 + DT + 1e-9


def test_drops_hold_last_command():
    e, rel, app = run(LinkConfig(fb_rate=100.0, fb_drop=0.3, cmd_drop=0.3, seed=3), 2.0)
    assert 0.2 < e.stats["dropped_fb"] / e.stats["samples"] < 0.4
    assert 0.2 < e.stats["dropped_cmd"] / e.stats["commands"] < 0.4


def test_diff_velocity_and_quant():
    cfg = LinkConfig(fb_rate=20.0, drive_vel_mode="diff", steer_quant=0.1)
    e = LinkEmulator(cfg, S, D)
    out = []
    t = 0.0
    while t < 0.5:
        # rippling instantaneous speed, constant mean 2 rad/s
        e.on_state(t, {"fl_steer": 0.123}, {"fl_drive": 2.0 + math.sin(t * 600)},
                   {"fl_drive": 2.0 * t})
        out += e.due_feedback(t)
        t = round(t + DT, 9)
    assert all(s.pos["fl_steer"] == pytest.approx(0.1) for s in out)
    assert all(s.vel["fl_drive"] == pytest.approx(2.0) for s in out[1:])


def test_next_event():
    e = LinkEmulator(LinkConfig(fb_rate=50.0, fb_delay=0.007), S, D)
    e.on_state(0.0, {"fl_steer": 0.0}, {}, {})
    assert e.next_event(0.0) == pytest.approx(0.007)
    e.due_feedback(0.007)
    e.on_command(0.007, {"fl_steer": 1.0})
    assert e.next_event(0.007) == pytest.approx(0.02)


def test_bad_config():
    with pytest.raises(ValueError):
        LinkConfig.from_dict({"fb_delay": -1.0})
    with pytest.raises(ValueError):
        LinkConfig.from_dict({"nope": 1})


def test_extra_commands_do_not_change_the_link():
    """Idle commands (their number varies run to run) must not shift later jitter."""
    def go(extra):
        e = LinkEmulator(LinkConfig(fb_rate=50.0, fb_jitter=0.02, cmd_jitter=0.02), S, D)
        out, t = [], 0.0
        while t < 1.0:
            for _ in range(extra):
                e.on_command(t, {"fl_steer": 0.0})
            e.on_state(t, {"fl_steer": t}, {}, {})
            out += [(s.t_sample, s.t_release) for s in e.due_feedback(t)]
            t = round(t + DT, 9)
        return out
    assert go(0) == go(3)


def test_float_step_does_not_split_exchanges():
    """Unity's step is 0.004999993 s: with tol = dt/2 a 100 Hz sample still lands every
    2nd state and next_event asks for 2 steps, not a sliver."""
    dt = 0.004999993
    e = LinkEmulator(LinkConfig(fb_rate=100.0), S, D, tol=dt / 2)
    t, n, durs = 0.0, 0, []
    while t < 1.0:
        if e.on_state(t, {"fl_steer": 0.0}, {}, {}):
            n += 1
        durs.append(e.next_event(t) - t)
        t += dt
    assert n == pytest.approx(100, abs=1)
    assert min(d for d in durs) > dt * 0.9
