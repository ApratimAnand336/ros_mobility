# Dynamic PID: keeping the wheel loops good on changing terrain

Branch `dynamic-pid-v1` (from `pid_auto`). Status 2026-12-03: scorecard, slope
feedforward, automatic k_slope + parked calibration, slip detection and a standalone ESO
are built and tested offline and in Unity (flat, 15/25 deg ramps, crab, side slope,
slippery patch). **Nothing here is enabled on the
rover.** See "Known discrepancies" before turning anything on.

## 1. The idea

Terrain mostly changes the **load** on the wheels (slope, sand drag, steer scrub), not the
motor's own dynamics, and the delay comes from the link, not the ground. So instead of
retuning kp/ki on the move (time-varying loop, needs re-verification every change), we:

- keep the PID gains **fixed and verified** (autotuner + gate; later a robust set over a
  family of plants);
- **cancel the load** with terms that do not change the loop's stability, or that form a
  slow, fixed loop that can be verified once;
- **measure** everything with a scorecard, and compare against the baseline on the same
  scenario (Unity lockstep makes paired A/B runs repeatable).

The background (feedforward vs feedback, ESO vs ULM, the literature list) is in the
2026-11-28/12-02 discussion. The short version: setpoint feedforward (kv, ks, kr) and
*measured-disturbance* feedforward (slope from the IMU, battery voltage) are outside the
loop. An ESO estimates the load from the measurement, so it is a loop, but a fixed one.
Caveat (review, 2026-12-04): the slope term is *mostly* outside. The estimator subtracts the
rover's own acceleration, computed from wheel speeds, which the loop controls: a weak path
back into the loop. It is low-passed (filter_tau), rate-limited and gated (max_accel,
mismatch, slip), so it is very unlikely to matter, but "it cannot make the loop oscillate"
is a claim we have only tested, not proven.

## 2. Plan

| Step | What | Loop? | Status |
|---|---|---|---|
| 1 | Scorecard (`mobility_core/dynamic/scorecard.py`) | n/a | **built**, unit-tested |
| 2 | Slope feedforward from gyro + accel + wheel speed (`dynamic/slope.py`) | outside (the estimator is not driven by the PID) | **built**; harness + Unity flat and ramps; k_slope automatic (sec. 5) |
| 2b | Battery-voltage scaling `u * V_nom / V_bus` | outside | waiting for V_bus (elec) |
| 3 | Slow adaptation of kv / ks / kf (RLS, excitation-gated) | very slow loop | only if the add-on ESO leaves a gap |
| 4 | ESO (disturbance observer) | fixed loop | standalone (7): fragile. Add-on (7b, 7c): **steering: recommended**; drive: not better than the slope term in Unity |
| 5 | Slip detection / traction limit; freeze adaptation while slipping | n/a | **built** (sec. 6): slip detected 100 %; stuck detection not working |
| 6 | Gain switching between pre-verified sets (only if the scorecard shows a need) | switched | later |

## 3. Scorecard (step 1)

`trace_metrics(t, sp, y, u, ...)` on one loop (a run, or a rolling ~2 s window online):

| Tier | Metric | Meaning | Default limit |
|---|---|---|---|
| A | `osc_flips_per_s` | error sign changes through +/- band while the setpoint is steady | 4 /s |
| A | `sat_frac` | share of samples with \|u\| >= 0.95 out_limit | 0.20 |
| A | `chatter` (vs baseline) | RMS of the per-sample duty change | 2x baseline |
| A | `i_near_limit_frac` | integrator at >= 90 % of its limit | 0.5 |
| A | `e_p95` | 95th percentile \|error\| | per loop (steer 5 deg, drive 25 %) |
| B | `iae_n`, `lag`, `e_max`, `energy` | tracking, delay (Pearson cross-correlation), effort | compared to baseline |
| veh | `stuck_events(t, v_cmd, v_body)` | commanded > 0.1 m/s but body speed < 20 % of it for > 1 s | 0 |

`compare(baseline, candidate)`: J = weighted mean of the IAE / lag / chatter ratios
(1 / 0.5 / 0.2) + (sat_c - sat_b). J = 1 is "same as baseline". **Accept only if no Tier A
limit is broken and J <= 0.9** (the 10 % margin covers run-to-run noise). Tier C
(adaptation health: switch rate, false adaptations on flat ground, detection latency) is
reported by the adaptive layers themselves when they exist.

## 4. Slope feedforward (step 2)

### 4.1 What it does

Each drive wheel gets extra duty `k_slope * share_i * sin(slope along that wheel)`, added
**inside** its PID (`PID.update(u_add=...)`), so saturation and anti-windup see it. With
`u_add = 0` the PID is bit-identical to before (unit test), so `MobilityPid.cs` parity is
unaffected. The direction uses the measured steer angle, so crab/sideways wheels get the
sideways component and a folded wheel (steer ~ pi) gets the opposite sign.

### 4.2 The review points and how they are handled

| Point raised | Agree? | How it is handled | Remaining risk |
|---|---|---|---|
| 1. Accelerometer tilt is fooled by acceleration (braking on flat = downhill) | Yes, the biggest risk | Never use accel tilt or the IMU's orientation. Complementary filter: gyro predicts; accel corrects only after removing the rover's own acceleration `dv/dt + w x v` from **wheel speed**; f and v go through the **same** low-pass so transients line up; correction skipped when \|g_meas\| is far from G, when own acceleration > 3 m/s^2, or when flagged slipping; starts only while standing still. Harness `stopgo` (1.5 and 3 m/s^2 ramps): naive tilt reads sin 0.08-0.09 on flat ground; ours 0.010 (= noise, same as truth). | Relies on wheel speed being true: **wheel spin** breaks the compensation. Abrupt spin is rejected by the gates (harness `slip`); a slowly growing slip is not (no slip detector yet, step 5). Wheel feedback is delayed and 20 Hz on the rover vs 100 Hz IMU: the time alignment is untested. |
| 2. Torque-to-duty needs constants we may not have; /4 assumes equal load | Yes | `k_slope` is a parameter in duty per unit sin(slope), meant to be **calibrated on a known ramp** (extra duty / sin). `k_slope_from_motor()` only for sim. Load shares from roll/pitch via static weight transfer with `cg_height` (default 0 = equal). Harness: k_slope x0.5 still gives J 0.72, x1.5 J 0.64, x2 J 0.94 (no harm, little gain). | Real k_slope, mass and CG height unknown (Q25). The load split is a traction choice and is unvalidated. |
| 3. ESO and the I term would cancel the same load and fight; feed the ESO the total applied duty | Yes | Recorded for step 4: lower ki when the ESO goes in (ki then only trims b mismatch), and feed the ESO the duty actually applied (after clamp, including all feedforward). The `u_add` hook already makes the total visible inside the PID. | Not built yet. |
| 4. "Checked once" is exact only for the linear ESO; clamp + saturation are nonlinear | Yes | For step 4 the gate must simulate the nonlinear closed loop (saturation, F-hat clamp, deadzone, delay), not only Ms. `validate.simulate_closed_loop` already models saturation; it will get the ESO. | Not built yet. |
| 5. Slow RLS still drifts while cruising; freeze on low excitation | Yes | Step 3 will gate updates on excitation (regressor information over a window), e.g. directional forgetting as in Goel & Bernstein. | Not built yet. |

### 4.3 Results, offline harness (`tools/dynamic_slope_sim.py`)

Longitudinal rigid model, Unity's motor model and drive gains, 107.5 kg (Unity URDF),
30 ms feedback delay, IMU noise/bias as RoverImu plus 0.3 m/s^2 vibration, 3 seeds.
`base` = today's PID, `truth` = feedforward from the true slope, `naive` = accelerometer
tilt, `comp` = the estimator as built. J vs base (lower is better), dip = worst speed
error while the setpoint is steady.

| scenario | base dip m/s | comp J | comp dip m/s | naive: fake sin on flat | comp: fake sin on flat |
|---|---|---|---|---|---|
| hill 15 deg | 0.061 | **0.43** (truth 0.38) | 0.011 | 0.049 | 0.021 (= truth, filter lag at ramp exit) |
| hill 25 deg | 0.102 | **0.37** (truth 0.31) | 0.011 | 0.049 | 0.032 |
| hillstop 15 deg (stop and hold on the ramp) | 0.049 | **0.82** | 0.009 | 0.036 | 0.018 |
| stopgo flat, 1.5 m/s^2 | 0.002 | **1.00** (no harm) | 0.002 | 0.082 (J 1.10: naive hurts) | 0.010 |
| slip (wheels spin 2 s on the ramp) | 0.511 | 0.90 | 0.514 | 0.049 | 0.022 |

No Tier A violations in any run. The slip row's large dip is the speed loop chasing a
lying wheel speed: a traction problem (step 5), not a slope-feedforward one.

### 4.4 Results, Unity lockstep A/B on flat ground (headless, `link:=rover`, 10 fps, demo)

3 runs each, `log/dynamic_tests/run_ab.sh` (results in `log/dynamic_tests/work/`):

| run | RESULT | explicit_aim steer p95 (limit 3 deg) | forward drive %tol |
|---|---|---|---|
| base / base2 / base3 | FAIL / FAIL / FAIL | 3.03 / 3.01 / 3.02 | 14.6 / 12.5 / 13.6 |
| slope / slope2 / slope3 | PASS / FAIL / FAIL | 2.75 / 3.28 / 3.37 | 6.7 / 10.7 / 15.9 |

- Every FAIL is `explicit_aim`, which sits on its 3 deg limit with or without the slope
  term (known borderline case). PASS/FAIL here is noise, not an effect.
- On flat ground the slope term stayed at ~0, as it should: estimated pitch -0.9..+0.1 deg,
  roll +0.4..+1.2 deg, both inside the 0.02 (1.15 deg) deadband; slope duty max 0.0017 in
  one sample, 0 otherwise; trust 1.0; own acceleration up to 1.3 m/s^2 removed.
- Open: the slope runs vary more on explicit_aim (2.75-3.37 vs 3.01-3.03) although the
  term is ~0. Possibly executor timing (the IMU callbacks share the controller's
  single-threaded executor in lockstep), possibly chance with n = 3. Not yet explained;
  see Known discrepancies.
- The ~0.7 deg roll on "flat" ground was not checked against Unity's ground truth (/odom).
  (Later ramp runs record ground truth: pitch error p50 0.07 deg there, see 4.5.)
  It is inside the deadband here, but on the rover a mounting misalignment of that size
  would be read as a permanent slope: the IMU needs a level calibration at rest.

### 4.5 Results, Unity lockstep A/B on a test ramp (headless, `link:=rover`, 10 fps)

**Test setup (ROS_unity untouched).** `SLOPE_TEST=1 tools/run_lockstep_test.sh` copies
`tools/unity_slope/BridgeBoot.cs` (the flat scene plus a `SlopeRamp`) and
`tools/unity_slope/SlopeRamp.cs` into the throwaway project only. SlopeRamp builds, at Play,
a mesh road straight ahead of the rover with the harness's "hill" profile: up from 3 m,
plateau, down from 11 m, flat after ~16.6 m, `SLOPE_DEG` (default 15). The
`scripted_drive` sequence `slope` climbs, parks 8 s on the up-slope, climbs on, crosses
and descends at 0.5 m/s. `tools/dynamic_record.py` records setpoints, joint states,
duty, `/mobility/slope_ff` and Unity's ground truth (`/odom`), and `--analyse` prints the
scorecard plus ramp events (3 s windows; wheel-mean speed error in cm/s). Runner:
`log/dynamic_tests/run_ramp.sh` (`TAGS="rbaseN rslopeN"`).

Runs: 15 deg x2 each, 25 deg x3 each, crab on the 15 deg ramp x1 each (`slope_crab`), side
slope 15 deg x1 each (`slope_side`, ramp to the rover's right, climbed crabbing). Errors are
the 4-wheel mean speed error in cm/s over 3 s after each event (rover at 0.5 m/s = 50 cm/s).

| | 15 deg base | 15 deg slope_ff | 25 deg base | 25 deg slope_ff |
|---|---|---|---|---|
| demo RESULT | PASS x2 | PASS x2 | **FAIL x3** (hold_on_slope 130-141 % of tol) | **PASS x3** (39-47 %) |
| enter_up: mean error | +0.95, +0.97 | -0.13, -0.15 | +1.54..+1.58 | -0.22..-0.27 |
| enter_down: mean error | -0.87, -0.86 | +0.16, +0.14 | -1.88..-1.92 | +0.11..+0.14 |
| enter_down: max error | 5.2, 4.9 | 5.7, 4.9 | 6.1..6.5 | **12.7, 14.4, 4.6** |
| stop on slope: rms | 1.00, 1.03 | 1.09, 1.11 | 2.41..2.49 | 1.00..1.05 |
| parked (scripted_drive drive %tol) | 20.5, 26.6 | 2.2, 1.0 | 130-141 | 39-47 |
| parked body drift (ground truth, 6.4 s) | 0.0 cm | 0.0 cm | 0.0 cm | **0.2-0.3 cm downhill** |
| hill-start rollback | 0 | 0 | 0 | 0 |
| whole-run J per wheel | | 0.97-1.03 | | 0.82-1.07 (6 of 12 wheel-runs accepted) |
| Tier A violations | | none | | none |
| pitch/roll estimate error | | p50 0.07, p95 0.8 deg | | p50 0.08-0.11, p95 1.3 deg |

| | crab base | crab slope_ff | side slope base | side slope slope_ff |
|---|---|---|---|---|
| RESULT | FAIL (steer back-and-forth 1.41 deg parked crabbed) | PASS (0.00 deg) | FAIL (steer 2.29 deg parked on the side slope) | FAIL (steer 1.05 deg) |
| enter_up mean error | +0.91 | -0.08 | +0.93 | -0.03 |
| enter_down mean error | | | -1.08 | +0.03 |
| hill-start rollback | | | **2.9 cm** (sideways) | 0 |
| parked drift | 0.07 cm | 0.02 cm | 0.0 cm | 0.03 cm |
| estimate error (p95) | | 0.6 deg | | 0.8 deg (roll) |

What this says:
- The estimator works on simulated slopes in pitch and in roll (side slope), while
  climbing, stopping, starting, crabbing and descending: p95 within 0.6-1.3 deg of ground
  truth; no fake slope on flat ground.
- Ramp edges: the slope term removes 85-100 % of the mean speed error at every ramp edge,
  at 15 and 25 deg, straight, crabbing and sideways.
- **25 deg parking is where it matters:** the baseline FAILs all 3 runs; the slope term
  PASSes all 3. Why the baseline fails: parked, the rear wheels carry about twice the
  front's load (mean duty rear 0.29, front 0.15) and their integrator sits at the parked
  limit `hold_i_limit` 0.3, so they cannot hold steadily.
- **But the equal split is wrong at 25 deg.** With slope_ff each wheel gets 0.22; the
  front integrators then go to about -0.18 and the rear to +0.22 to redistribute it
  (total duty fl 0.04, rear 0.45), and the body creeps 2-3 mm downhill in 6 s. This is the
  reviewer's point 2 in action: set `cg_height` (static weight transfer) so the split
  matches the load. Not done yet.
- **New issue: at the crest (entering the descent) at 25 deg**, 2 of 3 slope runs had a
  larger peak speed error (12.7 and 14.4 cm/s vs ~6) although the mean error is better.
  Likely the estimator/feedforward timing at the crest, where the slope reverses within
  ~0.6 m. Not explained yet.
- The side-slope baseline rolled back 2.9 cm sideways on the restart; with slope_ff 0 cm
  (n = 1). Both side-slope runs FAIL the parked-steer jitter check (2.29 and 1.05 deg):
  the parked steer loops hunt on a side slope; that is a steer problem, outside the slope
  term, which only acts on drive.
- Whole-run scores stay near 1 (Unity wheel-hull speed ripple dominates the totals); no
  Tier A violation in any run.

### 4.6 How to use

```yaml
wheel_controller:
  ros__parameters:
    slope_ff.enabled: true
    slope_ff.k_slope: 0.548     # Unity value; rover: calibrate on a ramp first
    # optional: slope_ff.imu_topic (/imu/data), max_duty 0.3, deadband 0.02 (sin),
    # rate_limit 1.0 duty/s, cg_height 0, tau 1.0, filter_tau 0.1, max_accel 3.0,
    # max_mismatch 0.15, imu_timeout 0.2, compensate_accel true
```
Diagnostics: `/mobility/slope_ff` (JSON: pitch, roll, trust, per-wheel duty). Without fresh
IMU data the term ramps to 0 at `rate_limit`.

## 5. Automatic k_slope and the parked calibration (step 1, 2026-12-03)

**From the autotuner.** A slope of angle phi pulls the rover back like a braking acceleration
g sin(phi). The common-mode drive fit measures how fast the wheels accelerate per unit
duty, b = K / tau, so `k_slope = g / (r * b)`: mass, torque constant and gear ratio cancel.
`autotune_node` now reports it (log, JSON `k_slope_from_fit`, and a commented
`slope_ff.k_slope` line in the output YAML). Valid only if the wheels carried the rover
during the test (never on the bench with the wheels in the air). Checked against 10 earlier
Unity fits: **0.37-0.76 for a true 0.548**, because tau spans only a few samples. So it is a
rough start (+/- 40 %), not a final value.

**Parked calibration (`SlopeCalibrator`, `slope_ff.learn`).** Parked and still on a slope,
the PIDs settle at exactly the duty that holds the rover, whatever k_slope is in use:
sum of the 4 duties = 4 k_slope sin(slope). Gated: slope > 8 deg (static friction carries
small loads), still 1.5 s, wheels straight, not slipping; averaged over 2 s; a new value
moves the estimate halfway, within 0.5x-2x. A learned value is applied only once the rover
moves again (applying it while parked made the integrators re-settle and the rover creep
0.9 cm).

| Unity, 25 deg ramp | k_slope start | measured k | result |
|---|---|---|---|
| rlearn25a | 0.300 | 0.564 (true 0.548, +3 %) | applied while parked: creep 0.9 cm |
| rlearn25b (apply on move) | 0.300 | 0.524 (-4 %) | PASS, applied on the next move |

**cg_height cannot be learned this way.** The split of a parked hold between 4 wheels on a
rigid chassis is statically indeterminate (any split with the right total holds; the actual
one depends on integrator history): the learner read 0.61 and 0.80 m. `learn_cg` is off by
default. But setting `cg_height` 0.25 by hand (from the baseline's front/rear split):

| 25 deg | today | slope_ff equal split | slope_ff cg_height 0.25 (3 runs) |
|---|---|---|---|
| parked, wheel error (% of tol) | 130-141 FAIL | 39-47 | **1.9-3.6** |
| parked body creep in 6.4 s | 0 | 0.2-0.3 cm | **0.00 cm** |
| crest (enter descent) peak error | ~6 cm/s | 4.6-14.4 | 4.7, 11.5, 16.9: **still there** |

So cg_height must come from the CAD or by weighing the axles (Q25). The crest peak is
unrelated to the split and is still unexplained.

## 6. Slip detection (step 2, 2026-12-03)

`mobility_core/dynamic/slip.py`, `slip.enabled` (needs `slope_ff.enabled` for the IMU and
gravity estimate). Three checks:
1. **Rigid-body fit**: the 4 wheel ground velocities must fit one chassis motion; a wheel far
   from the fit (> 0.12 m/s or 25 % of speed) is slipping. Catches one wheel; blind to all.
2. **Acceleration**: wheel-derived body acceleration vs IMU (specific force + gravity
   estimate); mismatch > 1.2 m/s^2 means a spin-up or skid starting.
3. **Speed**: a reference speed integrates the IMU and follows the wheels only while no slip
   is suspected; during a steady spin the wheels report speed the IMU never saw. Trusted
   at most 3 s (integration drift), then re-synchronised.
Each flag has 0.1 s on / 0.4 s off debounce. While slipping it freezes the slope
estimator's accelerometer correction and the parked calibration. Diagnostics:
`/mobility/slip`.

**Unity test:** 15 deg ramp with a slippery patch (friction 0.08, s 4.5-6.5 m;
`SLIP_PATCH=4.5,6.5,0.08`, built only in the throwaway test project). The rover reaches
the patch, the wheels spin, it slides back and stays there.

| | run 1 | run 2 |
|---|---|---|
| true slip (wheels vs ground truth, > 0.1 m/s sustained 0.3 s) | 28.1 s | 28.0 s |
| detected during true slip | 28.1 s (100 %) | 28.0 s (100 %) |
| false alarms | 1.5 s | 3.6 s |
| first detection vs slip onset | at onset | at onset |
| "stuck" flagged | **never** | **never** |
| parked drift on the patch, slip on / off | 1.5 / 5.1 cm (run 1 vs a slip-off run) | 0.7 cm |

**Stuck detection does not work yet.** With only wheels and IMU, the IMU-based reference
speed bounces during a spin (accelerometer noise of a sliding, juddering rover) and drifts
to ~1 m/s within seconds while the rover is really still, so "driven but not progressing"
is never established. It needs an independent speed source (team EKF with
visual/GPS input, or a different signal). Both slip runs also FAIL the parked check
because the steering rocks ~10 deg on the slippery patch (steer loops, not slip detection).

## 7. Standalone ESO / ADRC: how unstable is it? (2026-12-03)

**What was built** (`mobility_core/dynamic/eso.py`, `adrc.loops: drive|steer|all`): an
ADRC that REPLACES the PID of the selected loops: no PID, no kv/ks/kr, no autotuner, no
slope term, no slip detector. Model: `speed' = b0 u + f` (drive) or `angle'' = b0 u + f`
(steer); f (everything unknown) is estimated by an extended state observer with all poles
at observer bandwidth wo; control `u = (wc (r - est) - f_hat) / b0` (PD on steer). The
observer is fed the duty actually applied. b0 from the plant (drive ~110, steer ~450-500
rad/s^2 per duty).

**Offline sweep** (`tools/eso_sim.py`, results `log/dynamic_tests/eso_sim.txt`): one drive and
one steer loop with Unity's motor model, Coulomb friction / steering scrub, noise,
sample-and-hold and delay; wc x wo x b0 error x link; X = unstable.
- Drive, 0 ms delay: stable almost everywhere; load-step rejection 2-6x better than the PID
  (IAE 0.15-0.5 of the PID's) once wc >= 10; setpoint tracking worse at low wc (no kv).
- Drive, 30 ms delay: unstable when wo >= 40 with b0 underestimated (0.5x), or wc 20 with
  wo >= 80. 80 ms + 20 Hz feedback: only wc 5 with wo <= 20 (or b0 overestimated) survives.
  Pattern: **underestimating b0 is dangerous, overestimating is safe-but-slow; the observer
  must stay slower than ~1/delay.**
- Steer: with scrub friction it rarely settles within 3 deg: f_hat winds up to break the
  stiction, the wheel jumps past the target, sticks again (slow hunting, e.g. to 0.88 rad
  for a 0.4 target). Only wc 16 settles. On slow feedback (20 Hz) it beats today's steer
  PID, which is itself unstable there with kp 5.5.

**Unity lockstep demo** (one run each; `PID` = today's gains):

| loops | link | b0 / wc / wo | result | drive tracking |
|---|---|---|---|---|
| PID | rover_now (20 Hz, 22 ms jitter) | | FAIL only explicit_aim 3.89 deg (steer, known borderline) | IAE_n 0.045 |
| drive ADRC | none | 110 / 10 / 40 | **PASS** | IAE_n 0.071 |
| drive ADRC | rover (55 Hz) | 110 / 10 / 40 | drive OK (FAIL only explicit_aim, steer PID) | 0.085 |
| drive ADRC | rover | 110 / 10 / **80** | **violently unstable**: drive error 4-18x tolerance, saturated 32 % | 0.53 |
| drive ADRC | rover | 110 / **20** / 80 | violently unstable, saturated 51 % | 0.65 |
| drive ADRC | rover | **55** (b0 x0.5) / 10 / 40 | violently unstable, saturated 61 % | 0.93 |
| drive ADRC | rover | 110 / 5 / 20 | stable but sluggish: fails "stop" (180 % of tol) | 0.125 |
| drive ADRC | **rover_now** | 110 / 10 / 40 | **violently unstable** (7-16x tolerance) | 0.55 |
| drive ADRC | rover_now | 110 / 5 / 20 | stable but sluggish: fails "stop" (289 %) | 0.13 |
| steer ADRC | none | 450 / 16 / 64 | FAIL explicit_zero 6.7 deg (hunting) | |
| steer ADRC | none | 450 / 8 / 32 | FAIL everywhere, steer errors 6-29 deg | |
| drive ADRC on the 25 deg ramp | rover | 110 / 10 / 40 | parked better than PID (15 % vs 130 % of tol) but chatter 3-12x, exit-ramp peak 64 cm/s, IAE 1.4-4x; FAIL final_stop | |

**Verdict.** On its own the ESO is a strong load rejecter when the feedback is fast, and it
holds a 25 deg slope better than today's PID without any slope sensor. But on our links it
is fragile: the stable window shrinks to wc ~ 5, wo ~ 20 on the current rover link, where
it is too sluggish to pass the demo; doubling wo, doubling wc or halving b0 turns it from
working to violently unstable, with nothing in between. On steering, scrub friction makes
it hunt. It is not a drop-in replacement; if used, it belongs as a slow disturbance
estimator added to the PID (with ki lowered and its own gate), not instead of it.

## 7b. The ESO as an add-on beside the PID (2026-12-03)

**What changed vs section 7.** Today's PID and its kv/ks/kr feedforward stay. A
`DisturbanceObserver` (`eso.loops: drive|steer|all`) estimates only the load that the
identified model does not explain, and adds `-f_hat / b0` inside the PID before its clamp:
- **Model-assisted**: the observer's model includes the identified lag tau
  (`speed' = -speed/tau + b0 u + f`), so the back-EMF that kv already covers is not
  "discovered" as a disturbance and cancelled twice. (A plain ESO would double kv.)
- **ki x 0.25** on those loops (`eso.ki_scale`), so the integrator and the ESO do not both
  cancel the same load (reviewer point 3). Re-applied on runtime gain changes.
- Fed the **duty actually applied** (after the clamp, all terms included).
- **Drive in common mode**: one observer on the mean speed and mean duty of the 4 wheels,
  the same correction for all (the chassis couples them). Steer per joint.
- f_hat clamped to 0.5 duty, its output rate-limited to 2 duty/s.
No slope term and no slip detector in any of these runs.

**Offline sweep** (`tools/eso_sim.py --addon`, `log/dynamic_tests/eso_addon_sim.txt`):
- Drive, correct model, delay <= 30 ms: slope-step error 0.35-0.65 of the PID's and whole
  run 0.7-0.9 for wo 20-40; stable for all wo 5-80.
- Drive, 20 Hz feedback + 30 ms: only wo <= 10-20 stable, and the gain mostly vanishes.
  80 ms: only wo 5, no gain.
- Wrong b0 does not destabilise as quickly as standalone, but **tracks badly** (b0 x0.5
  with ki x0.25: whole-run error 3x).
- Steer: 0.44-0.6 of the PID's error on fast feedback; it cannot rescue the steer PID on
  20 Hz feedback in this model (the PID itself is unstable there).

**Unity lockstep** (b0 90, tau 0.13 from the earlier Unity drive fits; steer b0 450,
tau 0.016; wo 20 unless stated):

| loops | link | result | vs today's PID |
|---|---|---|---|
| drive | rover | PASS | drive IAE +12 % on flat (nothing to cancel there; ki lower) |
| drive, wo 40 / wo 80 | rover | FAIL only explicit_aim (steer PID, borderline) | stable; IAE +17-19 %, chatter +33-50 % |
| drive, b0 x0.5 | rover | FAIL reverse/stop (131-387 % of tol) | not oscillating (0.1-1 flips/s) but biased and slow: IAE 2.4x |
| drive | rover_now (20 Hz) | FAIL only explicit_aim | IAE +28 % |
| drive, wo 10 | rover_now | FAIL stop (108 %) + explicit_aim | IAE +24 % |
| drive, 25 deg ramp x2 | rover | 1 PASS, 1 FAIL (parked steer jitter 0.53 deg) | see below |
| **steer** | none | **PASS** | explicit_aim 2.86 -> **0.55 deg**, explicit_zero 1.37 -> 0.96 |
| **steer** x2 | rover | **PASS, PASS** | explicit_aim 2.80 -> **0.55, 0.64 deg**; other segments equal or better |
| **steer** | rover_now | **PASS** (PID alone FAILs) | explicit_aim 3.89 -> **1.90 deg**; arc_left 1.56 -> 2.97, explicit_roll 0.98 -> 1.84 (worse) |

25 deg ramp, drive add-on, no slope sensor (mean speed error over 3 s, cm/s):

| | PID | PID + ESO add-on (2 runs) | PID + slope term + cg 0.25 | standalone ESO |
|---|---|---|---|---|
| enter ramp | +1.55 | **+0.02, 0.00** | -0.23 | +0.84 |
| enter descent | -1.92 | **+0.01, +0.02** | +0.10 | -0.85 |
| stop on slope | +1.06 | -1.22, -1.20 | +0.16 | -0.85 |
| hill start | +0.68 | **+2.47, +2.47** (worse) | +0.59 | +3.11 |
| exit descent | +0.15 | **-2.09, -2.08** (worse) | -0.10 | -1.28 (peak 64) |
| parked: wheel error / body creep | 130 % FAIL / 0 cm | 65-72 % / **1.4-1.6 cm** | 2-4 % / 0 cm | 15 % / 0 cm |
| whole-run J (fl, br) | 1.00 | 1.26-1.33 | 0.90-0.99 | 3.65-4.61 |

**Verdict.**
- **Stability:** as an add-on the ESO is far more forgiving than standalone. No setting
  tried in Unity oscillated, including wo 80 and today's 20 Hz link, where the standalone
  ESO blew up.
- **Drive:** it removes steady load errors with no slope sensor (ramp edges as well as
  the slope term does), but it is worse at stops, restarts and parking on a slope (it
  lags the transients and lets the rover creep), and slightly worse on flat ground. Its
  value depends on b0 being right: half the true b0 makes tracking 2.4x worse. On the
  ramp the IMU slope term is better overall.
- **Steering is the surprise:** the add-on fixed the explicit_aim segment that has sat on
  its 3 deg limit for weeks (2.8 -> 0.55-0.64 deg on the rover link, 4 of 4 demo PASS,
  and PASS on the 20 Hz link where the PID alone fails), at the cost of two slower
  segments on the 20 Hz link. Only 4 runs; worth more testing.

## 7c. Slope term + ESO together (drive), and the steering ESO tested harder (2026-12-03)

**Two fixes to the add-on first.** (1) With the slope term on, the ESO would also "find"
gravity and cancel it a second time; it is now fed the applied duty MINUS the outside
feedforward (`WheelController` passes `u - extra` to the observers), so it estimates only
what the slope term misses. (2) The drive ESO freezes while parked (all drive setpoints 0):
f_hat and its output hold, the speed state follows the measurement. Unit-tested.

**Noise floor, measured:** two runs of today's PID on the same seeded demo score J 0.99-1.13
against each other (the lag term is coarse: 1.0 or 1.5). J differences under ~0.15 are noise.

### Drive: slope term + slow ESO (wo 10, ki x0.5), 25 deg ramp

| (mean error over 3 s, cm/s) | PID | slope term (3 runs) | slope + ESO (3 runs) | slope term, k 0.3 (wrong) | slope + ESO, k 0.3 |
|---|---|---|---|---|---|
| RESULT | FAIL | PASS x3 | PASS x3 | PASS | PASS |
| enter ramp | +1.55 | -0.21..-0.23 | -0.16..-0.21 | +0.57 | -0.17 |
| enter descent | -1.92 | +0.10..+0.13 | +0.19..+0.22 | -0.70 | +0.16 |
| stop on slope | +1.06 | +0.14..+0.22 | -0.11..+0.08 | +0.38 | -0.01 |
| hill start | +0.68 | +0.50..+0.59 | **+1.03..+1.20** | +0.30 | +1.10 |
| exit descent | +0.15 | -0.10..-0.57 | **-0.88..-0.97** | -0.38 | -1.18 |
| parked creep | 0 (fails) | 0 | **0** (freeze works) | 0 | 0 |
| whole-run J (4 wheels) | 1.00 | 0.83-1.07 | 0.97-1.17 | 0.87-0.98 | 1.05-1.16 |

Flat demo with slope + ESO: PASS except explicit_aim 3.09 deg (steer, the usual borderline);
drive IAE 0.97-1.07x the PID's.

- Freezing fixed the parked creep (1.5 cm -> 0).
- With a wrong k_slope the ESO does what it was meant to: the ramp-edge bias the slope term
  leaves (+0.57, -0.70) is removed (-0.17, +0.16).
- But hill starts and the descent exit stay worse with the ESO (it lags transients), and the
  whole-run score is never better than the slope term alone. **In Unity the drive ESO does
  not earn its place.** Caveat: Unity's ground is rigid, so the ESO's real niche (sand,
  rolling drag, soft soil) cannot be tested here yet.

### Steering ESO add-on (b0 450, tau 0.016, wo 20, ki x0.25)

explicit_aim steer p95 (limit 3 deg), the segment that sits on its limit with the PID:

| link | PID alone | PID + steer ESO |
|---|---|---|
| rover (55 Hz) | 2.80, 2.92 (PASS, at the limit) | **0.55, 0.64, 0.77, 0.82** (4/4 PASS) |
| rover, b0 x0.5 / x2 / wo 40 | | 1.08 / 0.54 / 0.70 (all PASS) |
| rover_now (20 Hz) | 3.89, 4.27 (**FAIL x2**) | **1.90, 1.96, 1.96 (PASS x3)** |
| no delay | 2.86 | 0.55 |

Other demo segments on the rover link: equal or better (arc_left 1.16-1.24 -> 0.76-0.85;
stop 0.44 -> 0.09-0.18; explicit_zero mixed 1.14-1.58 vs 1.05-1.41). On rover_now, single
segments were worse in some runs (arc_left 2.97 once, crab_45 2.82 once, explicit_roll 1.84
twice vs 0.98), all within limits.

Parked steering back-and-forth (limit 0.5 deg):

| case | PID | PID + steer ESO |
|---|---|---|
| crabbed on the 15 deg ramp | 1.41 FAIL | **0.18 PASS** |
| slippery patch on the ramp | 9.8, 10.7 FAIL | **0.70** (FAIL, 15x smaller) |
| side slope 15 deg | 2.29 FAIL (1.05 with the slope term) | 1.93 FAIL |

**Verdict: the steering ESO add-on is the best result of this work so far**: stable in all
13 runs, robust to b0 wrong by 2x either way, fixes the long-standing aim failure on both
links and the crabbed/slippery parking, not the side slope.

## 7d. Steering ESO on the real software path: gate, bench, hold band (2026-12-03)

Goal: the steering ESO add-on (section 7c) on the rover's own software path (`can_adapter`,
the elec EKF, 20 Hz encoder data, 8-bit steering encoder, 7-bit PWM), with its settings
from the autotuner's own fit and a gate that checks it before it is offered.

### 7d.1 The autotuner now suggests (never applies) the steering ESO
`mobility_core.tuning.pipeline.eso_gate(model, gains, cfg)`, run by `autotune_node` after the
steer fit (`eso_gate: true`, report only):
- **Settings from the fit:** b0 = K / tau, tau = the fitted lag, hold band = the PID's
  deadzone, hold cap = 0.5 x the identified friction; PID ki x0.25.
- **Checks on the identified model**, with the PID gate's own limits (overshoot, settles, no
  oscillation, saturation < 20 %):
  - nominal model, and the perturbed model (K x1.3, extra delay as the PID gate);
  - the observer's b0 wrong by x0.5 and x2;
  - parked hunting no worse than the limit (0.5 deg);
  - move IAE <= 1.3 x the PID alone's;
  - **it must help**: IAE after a 0.15-duty load step on a parked wheel <= 0.8 x the PID's.
- Observer bandwidth: 20, then 15, then 10 rad/s; the fastest that passes.
- Output: the JSON report (`eso_steer`) and commented-out lines in the gains yaml, only if
  every steer joint passes. Nothing is applied.

### 7d.2 What the true-plant harness found (`tools/autotune_batch.py --eso`)
100 random steer plants per chain (inertia x0.5-3, viscous and friction x0.3-3, backlash
0-2 deg), autotuned, gated, then judged on the TRUE plant through the full chain.

**First version: the ESO made parked wheels hunt on the bench chain (5 of 30, up to 5.6
deg) where the PID held still.** Cause: while moving, the ESO learns the steering friction
and pushes against it. Parked, that push (0.060 duty) is larger than the static friction
(0.054): the wheel creeps; the 8-bit encoder doesn't show it until a whole count passes;
then the loop corrects; repeat. The same relay-plus-delay effect that keeps the autotuner's
`kf` off on this path. Unity never showed it (unquantised sensor).

**Fix: the hold band** (`ESOAddConfig.hold_band`, `hold_cap`). While the setpoint is steady
and the error is inside the PID's deadzone, the observer holds and its push is eased (at
its rate limit) down to at most hold_cap, below the friction (the rule `kf` already uses:
a push smaller than the friction can never move a parked joint by itself). Leaving the
band is bumpless (the estimate is kept consistent with the output).

| hold cap | ideal chain (100) | bench chain (100) |
|---|---|---|
| none | – | 5/30 hunt |
| 0.7 x friction | safety PASS | 2 hunt (> 0.5 deg) |
| **0.5 x friction (default)** | **safety PASS** | **safety PASS** |

With 0.5 x friction, over 200 plants: **0 accepted-but-unstable** (PID gains x2, or b0 x0.5),
**0 accepted with a response outside the limits, 0 accepted that hunt.** The gate is
cautious: it offers the ESO on 33/100 bench plants and 18/97 ideal ones, the ones where it
clearly helps; most refusals are low-friction plants where it helps little (some are worse
on the true plant, so refusing is right). Where accepted (bench): load-step peak error 4.07
-> 2.72 deg (median), load IAE x0.59, moves unchanged (IAE x0.99).

b0 from the fit is ~0.12 x the motor's "true" b0 on the bench chain (0.74 on the ideal
chain): the fit sees the EKF lag as plant lag, so b0 = K/tau is an *effective* value. That is
the value the observer needs on this path; it is not a motor constant.

### 7d.3 ROS bench (`domain:=real fake_wheels:=true`, adapter deadband 0)
Autotune on the bench: steer fit K 6.1, tau 25 ms (R2 0.94), PID accepted; **ESO gate passed
on all 4 steer joints**: b0 242, tau 25 ms, wo 20, hold band 0.007, hold cap 0.0099. (With
the placeholder deadband 0.05 the steer fit fails, R2 0.75: Q22, as in PID_AUTOTUNING.md.)

Acceptance demo, 3 runs each, drive gains unchanged:

| steering | demo | explicit_zero p95 | explicit_aim p95 | explicit_roll |
|---|---|---|---|---|
| default PID | 3/3 PASS | 1.19-1.24 | 1.12-1.32 | 0.56-0.58 |
| default PID + ESO | 3/3 PASS | **0.00-0.01** | 1.08-1.40 | 0.56-0.63 |
| autotuned PID | 3/3 PASS | 0.00-0.04 | 1.21-1.32 | 0.63-0.64 |
| autotuned PID + ESO (gated) | 3/3 PASS | 0.00-0.01 | **0.85-1.23** | 0.64-0.77 |

No hunting, no instability; equal or slightly better. The bench plant has no external
load (no scrub, no slope), so the ESO's main benefit cannot show here: this run checks
that it is **safe** on the real software path, which it is.

### 7d.4 Unity again, with the hold band (hold band 0.002 = Unity's deadzone, cap 0.097 = 0.5 x Unity's steer friction 0.19)

| case | PID alone | ESO (7c) | **ESO + hold band** |
|---|---|---|---|
| explicit_aim, rover link | 2.80, 2.92 | 0.55-0.82 | 0.58, 0.56 |
| explicit_aim, rover_now (20 Hz) | 3.89, 4.27 FAIL | 1.90-1.96 | 1.96 PASS |
| parked crabbed on the 15 deg ramp | 1.41 FAIL | 0.18 | **0.00** |
| slippery patch (limit 0.5) | 9.8, 10.7 | 0.70 | 0.53, **0.00** (1/2 PASS) |
| **side slope 15 deg** (limit 0.5) | 2.29 FAIL | 1.93 FAIL | **0.35, 0.00, 0.18 (3/3 PASS)** |

The hold band does not weaken the ESO in Unity: it fixes the side slope (discrepancy 9),
because the ESO no longer keeps nudging a wheel that is already on target while gravity
pulls on it.

### 7d.5 Computation cost
Measured on the dev PC (i7-13620H), one 100 Hz controller tick, best of 7:

| piece | us per tick | share of one core at 100 Hz |
|---|---|---|
| 8 PIDs (today) | 8.8 | 0.09 % |
| + steering ESO (4 observers) | +11 | +0.11 % |
| + drive ESO (common mode) | +3.6 | +0.04 % |
| slope estimator + slope term | 4.9 | 0.05 % |
| slip detector | 30 | 0.3 % |

The observer step was rewritten in plain floats (numpy cost 8.5 us per observer for a 3x3;
now 2.3 us); bit-identical results (test). The whole recommended pipeline is ~55 us per tick,
~0.6 % of one core. On the ROS bench the `wheel_controller` process used 11-12 % of one
core with or without the ESO (ROS message handling dominates; the difference is inside the
run-to-run spread). A rover computer several times slower would still be at a few percent.
The slip detector is the largest piece (numpy on 2-vectors); the same rewrite would cut it
~4x if ever needed.

## 7e. Stall guard: motor current, heat, and "does more push help?" (2026-12-04)

Why: a stalled motor has no back-EMF, so its current is i = u V / R (placeholder motor: 48 A
at full duty, 1.2 kW in the winding). The PID makes it worse: on a blocked wheel the error
stays large and P + I + kv run the duty to the clamp. Nothing limited current before this.

`mobility_core/dynamic/stall.py` (StallGuard), `wheel_controller` `stall.*` (default off),
`/mobility/stall` (JSON: per-joint state, estimated current, heat; list of blocked joints).

**Per joint, every step:**
- current estimate `i = (u V - ke G w) / R` (duty applied last step, measured speed);
- heat `dh/dt = ((i/i_cont)^2 - h) / tau_th`; h = 1 is the steady temperature rise at the
  continuous rating (an I^2 t budget with memory);
- current limit `i_lim` = i_peak while h <= 0.8, falling to i_cont at h = 1; turned into a
  duty window `[(-i_lim R + e)/V, (i_lim R + e)/V]`, e = ke G w, always containing 0, and
  passed INTO the PID (`PID.update(u_lim=...)`), so the clamp and the anti-windup use it
  (bit-identical when unused; tested);
- stall state machine: `ok -> stall?` (|u| >= 0.2, |w| < 0.3 rad/s, asked to move: drive
  |setpoint| >= 0.2 rad/s, steer |error| >= 0.05 rad) `-> probe` after 0.3 s (1 s at the heat
  limit: "does more push help?") `-> ok` if the joint travelled >= 0.3 rad (freed), else
  `-> blocked` (5 A: a gentle push that keeps contact and lets the motor cool; flagged for
  the planner) `-> probe` again after 3 s if h < 0.5, at most 3 times; `-> ok` when the joint
  moves or is no longer asked to move.
- Slip is not a stall: a spinning wheel has back-EMF, moderate current, and more push only
  digs in; that is the slip detector's case.
- Parked hold (not asked to move) above i_cont: flagged `hold_hot`, **not cut** by default
  (`hold_policy: warn`): releasing a hold on a slope rolls the rover. `limit` applies the heat
  limit to holds too. Team decision (Q26).

Offline (motor model, one wheel blocked 13 s): PID alone 48 A for 13 s, heat 4.1 (four times
the continuous-rating rise: it would cook); guarded: 30 A peak during the 1 s probes, 5 A
blocked, heat 0.43, back to normal when the command stops. Unit tests: probe frees a wheel
that a sustained push can free (a curb), blocks one that it cannot (a wall), heat settles
at i_cont, parked hold flagged and not cut.

**Unity** (lockstep, rover link; test-only obstacle `WALL=s,h[,mu]` in tools/unity_slope;
sequence `block`: drive at 0.4 m/s into it for 14 s, stop, back off; analysis
log/dynamic_tests/stall_report.py; heat 1 = steady rise at the continuous rating):

| obstacle | guard | max current | > 30 A (worst wheel) | peak heat | outcome |
|---|---|---|---|---|---|
| 1 m wall, full grip | off | 41 A | 3.4 s | 0.89 | **the rover climbed the wall and flipped onto its back** |
| 1 m wall, low grip (mu 0) | off | 44 A | 8.9 s | **2.2** | rear wheels stalled, front wheels spun against the wall |
| 1 m wall, low grip | on (x2, filtered) | 30 A | 0.8 s | 0.52-0.78 | rear wheels stall -> probe -> blocked (5 A), retries, released on stop; fronts (spinning) left alone |
| 15 cm curb (wheel high) | off | 43 A | 7.0 s | **1.9** | not climbed |
| 15 cm curb | on | 30 A | 0.6 s | 0.85-0.95 | not climbed: probes did not help (right); wheels grind slowly, so the heat limit, not the stall detector, holds them |
| flat demo | on | 25 A | 0 | 0.09 | **PASS**; explicit_aim 2.82 (PID 2.80-2.92): no effect on normal driving |
| 25 deg slope (no slope term) | on | 26 A | 0 | 0.90 | hold FAIL as the PID alone always did; rear motors above i_cont for 21-24 s: real slopes may be a heat problem |

Bugs found and fixed on the way: (1) the guard's status logger used two severities at one
call site; rclpy raises on that, so the first warning **killed the controller node**
(runs batch 9 invalid). Fixed, and reporting is now wrapped so it can never stop the loop;
mock demo PASS with the guard on. (2) Braking from speed flagged "hot hold"; now it needs
the wheel stopped and over i_cont for 1 s. (3) Unity's wheel-speed ripple (+/-0.4 rad/s)
made "not turning" flicker, resetting the probe/retry cycle; now judged on a 0.2 s
low-passed speed, with probe progress as NET travel along the push.


## 7f. Slopes the motors cannot climb: overload alarm and retreat (2026-12-04)

**Question (yours):** the rover climbs a slope, runs out of torque half way and stops at
exact balance: what happens? Physics: stopped, no back-EMF, so the current is set by the
load, ~26 A x sin(slope) per wheel with the placeholder motor, for as long as it stays.

**What the first stall guard did (offline sim, one wheel carrying a quarter of the
rover, real WheelController):** load above the motor's stall torque: the PID alone holds
almost still at 48 A (cooking); the guard cut the current, the rover started rolling
back, the back-EMF of the backward-turning wheel closed the duty window to zero, and it
**ran away downhill at 2.2 m/s**. 30 deg (climbable, but 15 A > 10 A continuous): climbed
12 m until the heat limit cut the torque below gravity, then **rolled back 45 m**.

**Fixes (mobility_core/dynamic/stall.py, controller.py):**
1. **Never limit braking.** When the wheel turns (filtered speed above w_stall, with
   hysteresis), the side of the duty window opposing the motion is open. A wheel
   back-driven by gravity carries current whatever we do; cutting the duty only lets
   the rover go.
2. **Drive OVERLOAD alarm**, two rules, each built to exclude normal driving:
   - *pushed back*: asked to move, stopped (or pushed back) while drawing at least 90 %
     of its allowed current or at full duty, not being decelerated toward the command
     (which a reversal is), and then 0.5 rad (7.5 cm) of NET travel backwards (net, both
     ways, so an oscillating loop cannot ratchet it up), still moving backwards;
   - *held in place, hot*: asked to move, heat >= 1.3 (budget spent, with a margin for the
     current being estimated, not measured: heat ~ i^2, so 1.3 covers +/-15 %), averaged current
     >= 90 % of the continuous rating, and averaged progress (3 s) under 25 % of the
     commanded speed (rising to 60 % at heat 2) for 2 s (leaky timer). This is the
     "stopped at exact equal" case, and the slow cooking crawl.
   On overload the joint's limits are lifted (hold the rover first).
3. **Retreat** (RetreatConfig; node `stall.retreat.*`; **off by default since
   2026-12-05**, see §7g): the
   controller takes over the drive setpoints and backs the rover down the way it came
   (0.1 m/s, each wheel in proportion to what it was doing, steering held), until the
   load drops under 0.8 x i_cont for 1 s while moving (gentler ground), or 2 m / 20 s, or
   a wheel stalls; then holds (drive setpoints 0) until the incoming drive command has
   been ~0 for 0.5 s, then hands control back. `alarm-only` mode: `stall.retreat.enabled:
   false`.
4. **Reporting:** `/mobility/stall` gets `"overload": {state, reason, joints, t,
   retreat_travel_m}`; an ERROR log line telling the planner to flag the path; an ERROR
   diagnostic `mobility/drive_overload`. README: "Caution: slopes the motors cannot climb".

**False-positive testing (`tools/stall_fp_sim.py`, the real controller and guard; the
guard always uses the nominal motor numbers while the simulated motor differs: battery
20-26.5 V, winding resistance x0.75-1.3):**

| set | cases | result |
|---|---|---|
| normal driving: slopes 0-25 deg; climb, stop-go with hill starts, ramped and step reversals, downhill braking, full-speed starts and stops; slip patches; noise 0-0.05, ripple 0-0.4 rad/s, 20 Hz feedback, 0-50 ms delay (3 independent seed sets) | 1197 | **0 false alarms** |
| obstacles (walls, curbs), same variations | 603 | 8 alarms (on a slope, cannot get past under the limits: backs off) |
| overloads: load 1.05-1.4 x stall torque; 30-40 deg climbs | 596 | **98-99.5 % caught**; median ~3 s (max ~90 s: waits for the heat budget); rolled back before the alarm median 0.45 m, max 1.5 m |

A fresh seed set first found 1 false alarm in 400 (stop-go on 25 deg with a 21 V battery
and a winding 15 % above nominal: the guard over-read the current by ~30 %, its own heat
limit stalled the hill start, and rule (b) fired on that stall). Rule (b) now needs heat
>= 1.3. The misses are the mirror image: a real winding 8-24 % below nominal reads cooler
than it is. **With a +/-30 % current-estimate error, zero false alarms and 100 % detection
cannot both hold; false alarms were chosen to be zero.** A miss never rolls away (braking
is never limited) and the heat limit still caps the estimated current. Measuring V_bus or
the motor current removes the trade-off (Q26).

Getting there took six rounds, each found by this harness and fixed at the cause:
duty-based "at the limit" (blind with braking open), arming only from a full stop
(missed rollback from a ramped start), the blocked push under u_stall, a ratchet on an
oscillating loop, a one-sample timer reset, instantaneous progress in a creeping limit
cycle, and the harness's own position estimate. Unit tests: 6 new (both overload kinds,
retreat, no alarm on climbable slopes with hill starts and reversals, step reversals, a
wall, braking never limited). Mock demo with the guard on: PASS, no alarm.

**Unity** (lockstep, rover link; guard on with the placeholder ratings; `/mobility/stall`
recorded; 11 runs):

| run | demo | overload alarms | note |
|---|---|---|---|
| flat demo x2, rover link | PASS, FAIL (explicit_aim 3.08) | **0** | aim is the steering segment that sits on its 3 deg limit with the PID alone (2.80-2.92); steering touched the 30 A limit (duty ~0.64) on hard moves |
| flat demo, rover_now (20 Hz) | FAIL (explicit_aim 3.96) | **0** | same segment; the PID alone fails it there too (3.89-4.27) |
| 15 deg ramp | PASS | **0** | |
| 25 deg ramp, PID only | FAIL (hold 137 %) | **0** | as the PID alone always did (130-141 %) |
| 25 deg ramp, slope term + cg 0.25 + slip detector | FAIL (hill start 129 %) | **0** | the guard's HEAT limit: rear motors at heat 1.0 after climb + park, so their limit falls; without the guard the same run takes them to heat 1.2-1.5 (over budget). Doing its job, with placeholder ratings |
| crabbed, side slope | PASS, PASS | **0** | |
| slippery patch | FAIL (steer rocks 8.3 deg) | **0** | PID-only steering on the patch, as before (9.8-10.7) |
| low-grip wall | FAIL by design | **0** | rear wheels blocked, as intended |
| **deliberate overload**: 25 deg, ratings lowered (i_cont 6 A, i_peak 15 A, tau_th 8 s) | (FAIL: the sequence keeps commanding the climb) | **1** | stalls 4.0 m up at 13.0 s; **alarm at 15.4 s**; backs down under control to flat ground (pitch 0, x 2.1 m) by 35.4 s (ended on its 20 s limit); holds; heat 4.9 -> 0.84; control handed back when the command stopped |

**False alarms in Unity: 0 in 10 runs. The deliberate overload: caught, backed down to flat
ground, no rolling away.**

## 7g. Review of the stall guard (2026-12-05): retreat capped and off, hardware questions first

An outside review of §7e-7f. Checked against the code:

1. **The retreat reversed with no knowledge of what is behind the rover** (up to 2 m,
   whatever it had driven; it stopped early only when a wheel stalled, i.e. after hitting
   something). Fixed: `RetreatConfig.cap_to_driven` (default true) never backs further than
   the net ground driven forward under the current drive command (`WheelController.driven`,
   reset when the command is ~0; rolling back counts negative), so only over ground just
   crossed; if that is ~0 it holds at once. The node now keeps the retreat **off unless
   `stall.retreat.enabled: true`** (Unity tests): on the rover the planner or rear perception
   should own or approve reverse motion; the alarm-only mode holds the rover and reports.
   Tests: 2 new (cap = the ground driven; cap 0 on an immediate overload); 140 pass.
   `tools/stall_fp_sim.py` (400 normal + 200 overload): 0 false alarms, 98 % caught, as before.
2. **Braking current can exceed the stall current.** Rolling backwards while the duty
   pushes forward, back-EMF adds to the supply: i = (u V + ke G |w|) / R. With the
   placeholders (ke G = 1.5 V per wheel rad/s) at full duty: 48 A stalled, ~51 A at
   0.1 m/s rollback, ~58 A at 0.5 m/s. Accepted on purpose (the alternative is a
   roll-away); it lasts only while the rover is being stopped. The heat model already counts
   it (the current estimate is signed). Needs a heat check on the real motors (Q26a).
3. **The driver may defeat "never limit braking".** The roll-away rule assumes the SmartElex
   delivers whatever current the brake needs and brakes (not coasts) at zero duty. If it
   has its own current limit or thermal trip, a hold can fail in hardware whatever the
   code does, and only the motor windings have a heat model here. Q26 (b) and (c) are now
   marked **first priority**; a self-locking gearbox (c) would remove most of the parked-
   slope problem and is the cheapest question to answer.
4. Placeholders (10 A / 30 A / 60 s, 24 V fixed, no driver model): already in Q26.
5. Too many modes (stall, probe, blocked, retry, overload, retreat, hold): to be addressed
   on a new branch by splitting constraints (control barrier functions on heat, current,
   roll-away) from decisions (probe/retreat to the planner).

## 8. Known discrepancies (must be resolved before anything runs on the rover)

1. **IMU on the rover unknown** (Q25): type, mounting, axes, rate, stamps. The code assumes
   the IMU frame = rover frame and ignores the IMU's own orientation.
2. **Unity's IMU is better than the rover's will be.** Its gyro/accel come from exact rigid
   body motion with Gazebo-level noise; there is no vibration or mounting flex. The
   harness adds 0.3 m/s^2 vibration; real vibration on rocks is unmeasured.
3. **Wheel speed vs IMU timing.** The rover's wheel feedback is ~20 Hz, delayed and (today)
   unstamped (Q20/Q24); the compensation differentiates it. A timing mismatch makes a fake
   slope during speed changes. Untested; needs stamped feedback or a matching delay on the
   IMU path.
4. **No slip detector yet.** During wheel spin the wheel-derived acceleration is wrong;
   only abrupt spin is caught by the gates.
5. **k_slope, mass, CG height unknown** for the rover; the feature stays off until k_slope is
   calibrated on a ramp of known angle.
6. **Unity slope tests are few and on an ideal ramp:** 15 deg x2, 25 deg x3, crab x1, side
   x1 per variant; one smooth rigid ramp; no turns on slopes, no rough or soft ground.
7. **Equal load split is wrong on steep slopes** (25 deg: rear wheels need ~2x the
    front): with slope_ff the integrators redistribute and the body creeps 2-3 mm in 6 s
    while parked. Needs `cg_height` (and a check of the CG in Unity's URDF and on the rover).
8. **Larger peak error at the crest** entering a 25 deg descent (2 of 3 runs, 12.7 and
    14.4 vs ~6 cm/s). Unexplained.
9. **Parked steer hunting on side slopes** (1-2.3 deg back-and-forth), with and without
    slope_ff. **Fixed in Unity by the steering ESO with its hold band** (0.35 / 0.00 / 0.18
    deg, 3/3 PASS, section 7d.4); one 15 deg ramp only.
10. **hold_i_limit 0.3 limits parking on steep slopes** without the slope term (rear wheels
    at the limit at 25 deg in Unity). A config question for the rover too.
11. **The harness is a rigid, no-lateral-slip, single-axis model.** It shows the mechanism
   and the gating, not absolute numbers.
12. **Battery voltage** is not published (step 2b waits for it).
13. **IMU level offset.** Unity read ~0.7 deg roll on flat ground (unchecked against ground
   truth). A mounting offset reads as a constant slope; the deadband (1.15 deg) hides small
   ones. The rover needs a level calibration (average at rest on known-flat ground).
14. **Extra run-to-run spread with slope_ff on** in Unity lockstep (explicit_aim 2.75-3.37
    vs 3.01-3.03 deg, n = 3 each) although its output was ~0. Unexplained (executor timing
    with the added IMU subscription is the first suspect).
15. **k_slope from the autotuner fit is rough** (0.37-0.76 vs 0.548 in Unity): start value only.
16. **cg_height cannot be learned from parked duties** (statically indeterminate); needs CAD
    or axle weighing.
17. **Stuck detection does not work** with wheels + IMU only (Unity slippery patch: never
    flagged). Needs an independent speed source.
18. **Steering rocks ~10 deg when parked on a slippery patch** (steer loops). With the
    steering ESO + hold band: 0.53 / 0.00 deg (1 of 2 within the 0.5 limit).
19. **Standalone ESO is fragile** on the rover links (section 7); not for the rover as is.
20. **ESO add-on on drive lets the rover creep 1.4-1.6 cm while parked at 25 deg** and is worse
    at hill starts; needs a correct b0 (half of it: 2.4x worse tracking).
21. **Steering ESO add-on: tested in Unity (19 runs) and on the ROS bench (12 runs, real
    software path, fake motors), never on hardware.** The bench has no external load, so
    it shows safety, not benefit.
22. **Unity has no sand or rolling drag**: the drive ESO's intended use is untested.
23. **J noise floor ~0.15** between identical runs (coarse lag term).
24. **The steering ESO's hold cap needs a good friction estimate.** It is 0.5 x the friction
    the autotuner identifies; a friction estimate too high lets a parked wheel creep (the
    bench hunting of section 7d.2). On the rover the friction varies with load and terrain
    (scrub is larger on sand); the cap uses the value from the autotune run.
25. **The ESO gate is conservative** (offers it on 33 % of bench plants): a rover whose
    steering friction is low may simply not get it. That is by design (it must help).
26. **The gate's model hides the EKF lag and quantisation**; that is why the true-plant
    harness found the hunting the gate did not. The harness (`--eso`) is part of the
    check, not optional, after any change to the ESO or the gate.
27. **Bench needs the adapter deadband 0** for the steer fit (Q22): with the placeholder
    0.05, the steer fit fails (R2 0.75), so no ESO suggestion.
28. **Everything is in duty, and duty -> torque scales with the battery voltage** (k_slope,
    b0, kv, the ESO hold cap, the parked calibration). A k_slope calibrated on a full
    battery is ~20 % too small on a drained one. Needs V_bus (Q26d); until then calibrate
    and use at similar charge.
29. **Holding on a slope is a stalled motor carrying current**, continuously: at 25 deg in
    Unity the rear wheels hold 0.45 duty (~22 A and ~230 W in the winding with the
    placeholder motor model). Unity has no heat. Nothing in our code limits current or
    tracks heat. Depends on Q26 (ratings, back-drivable gearbox, driver brake).
30. **Driver current limiting is not modelled.** The slope term (push ~ sin slope) and the
    ESO (constant b0) assume duty -> torque is linear; if the driver clamps current, extra
    duty stops adding torque exactly at hill starts and steep holds. Unity cannot show it.
31. **Unity's effort mode does include back-EMF** (MobilityBridge: torque = G kt (u V - ke G
    w)/R, back-EMF as joint damping), so it is voltage-like, as on the rover; but its motor
    numbers are placeholders and it has no current limit.
32. **k_slope from a stand autotune is meaningless** (bare wheel inertia, not the rover's).
    The autotuner's yaml now writes it commented out, marked rough; use the parked
    calibration on a ramp.
33. **The slope term is not strictly outside the loop** (own acceleration comes from wheel
    speeds); see section 1. Filtered and gated, tested, not proven.
34. **Stall guard numbers are placeholders** (i_cont 10 A, i_peak 30 A, tau_th 60 s, 24 V,
    0.5 ohm): the current is only an estimate from the motor model, and only as good as R,
    ke and V. Needs the datasheets and, ideally, a measured current or temperature (Q26).
35. **The stall guard caps normal driving too** (at i_peak): with the placeholders that is
    0.625 duty at standstill, which a hard start from rest can hit briefly.
36. **Parked holds above the continuous rating are only flagged** (hold_policy warn): heat
    vs rolling back on a slope is a team decision.
37. **Heat is only integrated while the controller runs**; while disarmed the motor cools
    but the estimate does not (conservative).
38. **Unlimited push can tip the rover over an obstacle**: in Unity the PID alone drove it
    up a grippy 1 m wall and flipped it (the guard limits current, it does not stop a
    climb either). A pitch/roll limit from the IMU is not part of this work yet.
39. **A slowly grinding wheel is not a "stall"** (it turns a little): only the heat limit
    protects it (curb runs, heat 0.85-0.95).
40. **Fixed (section 7f): the stall guard used to let the rover roll back down a slope**
    (it cut the duty of a wheel being back-driven by gravity; in the offline case it ran
    away at 2.2 m/s). It now never limits braking, raises a drive OVERLOAD alarm when the
    motors cannot climb, and backs the rover down under control. Remaining physics: a
    load above what the motors can even hold (stall torque) backs down faster than
    commanded (up to 1.7 m/s in the harness) whatever the software does.
41. **The overload alarm depends on an ESTIMATED current** (+/-30 % with battery and winding
    variation): 0 false alarms in 1197 harness drives at the price of 0.5-2 % missed
    overloads (real winding well below nominal). Needs V_bus or a current reading (Q26).
    It also **waits for the heat budget** in the "held in place at its limit"
    case (up to ~75 s in the harness on a climbable-but-too-long slope): until the motor
    is over its continuous rating, trying is allowed. Placeholder ratings (Q26) set this.
42. **Obstacles on slopes**: a wall or curb the guard's current limit cannot get past, on
    a slope, also ends in the overload alarm and a back-off (9 of 204 harness cases). The
    message then says "cannot climb" although the cause is the obstacle.

## 9. Recommended pipeline (as of 2026-12-03, after section 7d) and next steps

| loop | recommended | why |
|---|---|---|
| steering | **PID + ESO add-on with the hold band**; all settings from the autotuner (b0 = K/tau, tau, wo from the gate, hold band = deadzone, hold cap = 0.5 x friction), PID ki x0.25; offered only if `eso_gate` passes on every steer joint | Unity: aim 2.8 -> 0.6 deg, passes the 20 Hz link, fixes crabbed and side-slope parking; true-plant harness: 0 unsafe of 200; ROS bench: 6/6 PASS, no hunting |
| drive | **PID + slope term** (k_slope from the parked calibration, cg_height from CAD), slip detector gating the learning | best on the ramp; no creep; no transient penalty |
| drive ESO add-on | off for now | in Unity it never beat the slope term; its niche (sand, drag) is untested |
| standalone ESO | dropped | fragile on our links |
| all motors | **stall guard** (estimated current + heat limit, stall probe) once Q26 gives real ratings | a blocked wheel otherwise sits at full stall current; see section 7e |

Battery voltage: every feedforward gain is in duty, and duty for a given torque is ~1/V_bus.
One calibration is enough if each feedforward duty is scaled by V_cal / V_bus(now) every
step; this needs V_bus published (Q26d). Until then: calibrate at the charge you run at.

Cost: the whole pipeline is ~55 us per 100 Hz tick (~0.6 % of one core, section 7d.5).

Next steps:
1. **Rover bring-up of the steering ESO (needs the rover; staged, each stage needs your go):**
   a. on the stand, wheels in the air: autotune identify-only (apply false) with the real
      deadband (Q22) and encoder settings (Q19); read the `eso_steer` part of the report;
   b. on the stand: demo with the suggested settings vs without (as section 7d.3);
   c. on flat ground: parked holds and explicit aim; then a side slope.
   The rover's steering friction (scrub) and encoder resolution decide whether the gate
   offers it at all.
2. A test-only drag/sand patch in the Unity ramp (a force opposing motion) to test the
   drive ESO in its real niche, honestly.
3. Crest peak at 25 deg with the slope term.
4. Stuck detection from an independent speed source.
5. Optional: the slip detector in plain floats (30 -> ~8 us per tick), only if the rover
   computer turns out slow.

## 10. CBF safety filter: one generic layer in place of the stall guard's modes (branch `cbf-filter`, 2026-12-05)

**Why.** The team wants something generic instead of scenario-specific modes (stall,
probe, blocked, retry, overload, retreat, hold). Split the job: the PID (+ feedforward)
proposes a duty; a **safety filter** applies the closest duty that satisfies every
safety rule; **decisions** (retreat, retry) go to the planner.

**Control barrier function (CBF).** Each rule is B(x) >= 0 and the duty must keep
dB/dt >= -alpha B. The filter solves min (u - u_nom)^2 + rho s^2 with hard rules exact and
soft rules relaxed by slack s. One duty per joint and rules affine in u: a clamp, no solver.
Code: `mobility_core/dynamic/cbf.py` (CbfFilter, same interface as StallGuard plus
`post(joint, u)`, called by WheelController after the drive PID). Node: `stall.method: cbf`
(default `guard`); retreat is always off with it.

- **Heat (soft, every joint):** B = 1 - h with dh/dt = ((i/i_cont)^2 - h)/tau_th gives
  |i| <= i_cont sqrt(h + k (1 - h)), k = (i_peak/i_cont)^2: i_peak cold, i_cont at h = 1,
  below i_cont over budget (it cools). One formula replaces "i_peak until heat_warn, then
  linear". As a duty window (always contains 0) it goes to the PID as u_lim.
- **Roll-away (hard, drives asked to move):** B = s w + w_back (s commanded direction,
  w_back 0.4 rad/s). With dw/dt = b0 u - a w + d (b0 = K/tau, a = 1/tau from the autotuner;
  d from a 2-state observer, wo 15): s(b0 u - a w_hat + d_hat) >= -alpha_r (s w_hat + w_back),
  alpha_r 3/s: a minimum push. Replaces "never limit braking": heat gives way only as far as
  roll-away needs.
- **One report** ("cannot progress", `/mobility/stall`): cause `overload` = the hard rule
  needed slack (more than the heat budget or full duty) for t_conflict 0.3 s; cause
  `limited` = a limit binds and averaged progress < 25 % of the command for 2 s. Cleared when
  the command stops. No probe, retry, blocked current or retreat.

**Harness** (`tools/stall_fp_sim.py --method cbf`, same seeds as the guard; 3 seed sets,
1200 normal drives, ~600 overloads; guard numbers with its retreat):

| | stall guard | CBF filter |
|---|---|---|
| false alarms, normal driving | 0 | **0** |
| overloads detected | 98-98.5 % | **100 %** |
| steep climbs 30-40 deg: heat at the alarm (median) | 1.43 (over budget) | **0.86-0.89** (max 0.99) |
| steep climbs: time to alarm (median) | 24-27 s | 18-21 s |
| steep climbs: rolled back before the alarm (max) | 0.09 m (0.20 m without retreat) | 0.07 m |
| load above stall torque: time to alarm / rolled back (median) | 1.15 s / 0.7 m | 1.33 s / 0.8 m |
| walls and curbs reported | 1-3 % | 25-30 % (by design: "cannot get past" goes to the planner) |

Above stall torque nothing holds the rover (any controller); the roll-back is mostly before
the command. t_conflict was 1.0 s at first (alarm 1 s late for a physically impossible
demand); 0.3 s keeps 0 false alarms. Unit tests: 4 new (144 pass).

**Unity** (lockstep, rover link, 10 fps):

| run | result |
|---|---|
| flat demo, default ratings | **PASS, 0 reports** |
| 25 deg ramp, ratings lowered (6/15 A, 8 s; as the guard's `tp_s25`) | overload reported on all four drives at heat 0.62-0.95; stop on slope mean -0.07 cm/s, **hold drift 0.9 cm** (guard + retreat: backed down, drift 34 cm); drive chatter 4x lower. Demo FAIL as expected (it cannot climb) |

**Wrong model (robustness sweep, `log/dynamic_tests/cbf_sweep/`):** b0 x0.5/0.7/1.4/2,
a (= 1/tau) x0.5/2, and b0 x0.5 with a x2 and b0 x2 with a x0.5; 2 seed sets each (16 runs,
6400 normal drives, ~3200 overloads): **0 false alarms and 100 % detection in every run.**
A too-high b0 makes the steep-climb alarm earlier (median 14-16 s vs 18-20 s, heat at the
alarm 0.75-0.79) and the roll-back 0; a too-low b0 or a too-high a leaves up to 0.09 m. The
observer absorbs the model error into d_hat, so the rule's sign stays right; the size of the
error only moves when it fires.

**Parked supervisor (2026-12-05, the user's call).** Nothing can limit a parked hold on a
slope without rolling the rover (and the elec team says the drive is PWM only, with no
current setting), so a hold that overheats is handed to a supervisor:
- Detection: a parked drive holding above i_cont with heat >= heat_hold (0.9) for 1 s
  (`hot_holds()`; CbfFilter state `hold_hot`; the guard's `hold_hot` with the same heat).
- **Alarm, always:** ERROR log "PARKED ON A SLOPE, MOTORS OVERHEATING", ERROR diagnostic
  `mobility/drive_overload`, `/mobility/stall` `overload.kind = parked_hot`.
- **Retrace** (`stall.park_retrace.enabled`, default true with the guard or the filter;
  `RetreatConfig` speed 0.1 m/s, 2 m, 20 s): only if the hold pushes the way the rover last
  drove (it came UP that way, so retracing goes down), never further than the ground just
  driven over (and that ground is used up, so a second alarm does not retrace it again),
  steering held as it was; stops when the load drops under 0.8 i_cont (gentler ground), at
  the limits, or if a wheel stalls; then holds. Otherwise it does not move and the alarm
  says why ("retracing would go uphill", "no path just driven").
- The alarm stays up until a drive command arrives (operator or planner acknowledges), also
  mid-retrace: a command always takes over.
- Tests (3 new, 147 pass): drove 2.5 m up 30 deg, parked: alarm at heat 0.9, retraced 2 m
  back to the flat (both CbfFilter and the guard); drove down and parked: alarm, no move
  ("uphill"); retrace off: alarm only. Harness unchanged (CBF 0 / 100 %, guard 0 / 98 %).
- Caveat: no perception behind the rover; it only re-crosses ground it has just crossed.

**Unity batch (2026-12-05, 19 runs; `log/dynamic_tests/cbf_batch.sh`, `side_batch.sh`, configs
`c_*.yaml`):**

| run | reports | result |
|---|---|---|
| flat demo x2 more, rover_now (20 Hz), b0 x0.5 (55), b0 x2 (220) | **0 in 5** | PASS 2; others FAIL only explicit_aim 3.03-3.96 deg (PID alone 2.80-4.27); drive heat <= 0.10 |
| crab on 25 deg ramp; 15 deg side slope | 0 | PASS, PASS |
| 25 deg ramp, ratings lowered (c_tp x1, c_park, b0 x0.5, b0 x2) | overload, all 4 drives | reported at heat 0.57-0.96; then parked hot -> parked supervisor alarmed and retraced downhill every time: ended on gentler ground (3) or at the 2 m cap (1); acknowledged by the next command |
| 25 deg side slope, CBF x2 | overload + parked_hot | FAIL crab_on / final_stop: crabbing across 25 deg takes the drives over the placeholder 10 A rating (heat 1.0-1.4); the filter limits them. PID alone (no limit) passes that crab and fails only hold_on_side rocking; guard FAILs crab_up (heat 2.1) |
| 1 m wall, full grip: CBF and guard | - | **both flip (pitch 89 deg)**, as with no protection; the earlier guard run blk_wall_on flipped too (not reported before). Needs the tipping rule |
| 1 m wall low grip; 15 cm curb | overload / limited | no flip, not climbed; heat <= 0.85 |

Measurement bug fixed: at the end of a run Unity resets the scene while sim time is frozen;
`stall_report.py` read those samples as a roll-over. It now drops the frozen tail (the side
slope runs peak at 30 deg roll, no roll-over).

**Open (before it could replace the guard):**
1. Parked holds are still not *limited* (they cannot be without rolling); the supervisor
   above alarms and retraces. A self-locking gearbox or a brake (Q26c) would remove this.
2. On a wall it keeps pushing at i_cont until the planner stops it (the guard dropped to
   5 A). Safe by definition of i_cont, but wasteful. A grippy wall still FLIPS the rover
   with either method: tipping rule needed.
2b. The CBF heat curve takes current away earlier than the guard's (at h 0.9: 13 A vs 20 A),
   so with the placeholder 10 A rating a 25 deg side-slope crab falls behind. Re-check with
   the real ratings before tuning the curve.
3. Roll-away depends on b0, tau and the observer: the x0.5-x2 sweep above passed; still to
   do in Unity with a perturbed b0.
4. The current is still estimated (+/-30 %): Q26.
5. Next rules to add: tipping (pitch/roll, couples the four wheels: a real 8-variable QP),
   traction (slip).


## 11. Measured current, traction rule, real steering, Unity test bed (2026-12-08)

- **Measured current** (boards' current sensors, WheelEncoders `steer_current` /
  `drive_current`): `mobility_hw` scales them (`joints.<j>.current_scale/offset`,
  `current.placement` motor|supply) into WheelFeedback; the CBF heat rule low-passes the
  sensor (0.2 s), falls back to the model when it is stale (0.3 s), reports a sensor/model
  mismatch (> max(2 A, 50 %) for 3 s) and learns k = measured / model (0.5-2) to scale
  the duty window.
- **Traction rule** (CBF, drive wheels): keeps each wheel within
  max(0.3 |w_ground|, 1.5 rad/s) of the ground speed under it (slip detector); a cap on
  the push, merged into the duty window. Roll-away beats it; "slipping, cannot hold" when
  the rover slides back against the command for 1 s. `tools/traction_sim.py`: on sand
  +7 % distance, 6x less time past the slip peak, 3x less sinkage; 1-2 % false limiting.
- **Real steering**: PG36M555-19.2K + 30:1 self-locking worm = 576:1 (to confirm), ~47 N m
  stall, ~2 rad/s no-load; in Unity it turns ~0.6 rad/s under tyre scrub. The sim's
  steering gains predate it: retune (autotuner) before trusting steering times.
- **Gravity estimate fix**: see TESTBED.md (a still rover re-levels while slip is flagged).
- **Test bed**: docs/TESTBED.md, `tools/testbed/run_testbed.sh`.
