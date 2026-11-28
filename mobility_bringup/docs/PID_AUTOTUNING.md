# PID autotuning for the swerve rover: options, intuition, and a test plan

Status: design notes (2026-11-25). Nothing here is implemented yet.

This document covers:

1. What we are tuning and why it is hard on this rover (§1)
2. The proposed "identify, then tune with limits" pipeline, explained intuitively and then technically, with a review of what the proposal gets right and wrong (§2)
3. The other families of methods: classical, data-driven, optimisation and ML/DL, adaptive control, and MPC (§3–§6)
4. A side-by-side comparison and a recommendation (§7)
5. How to test any of them in our sim domains (mock, Gazebo, Unity) before the real rover (§8)
6. A suggested implementation layout for this repo (§9)

---

## 1. What we are tuning

`wheel_controller` runs **8 loops** at 100 Hz on the PC (`mobility_core/pid.py`):

| Loop | Count | Setpoint, measurement | Output | Gains in `common.yaml` |
|---|---|---|---|---|
| Steer, position | 4 | steer angle θ (rad), EKF-fused | duty u ∈ [-1, 1] | kp 3.0, ki 1.0, kd 0.1, kr 0.125 |
| Drive, velocity | 4 | wheel speed ω (rad/s), EKF-fused | duty u ∈ [-1, 1] | kp 0.3, ki 1.0, kv 0.0625, ks 0.03 |

The controller law is `u = ff + kp·e + I + D`, where:

- `ff = kv·sp + ks·sign(sp) + kr·d(sp)/dt` is feedforward,
- D acts on the measurement and is low-pass filtered,
- I uses conditional anti-windup.

**An autotuner should tune the feedforward terms (kv, ks, kr) as well as kp, ki and kd.** On this rover the feedforward does most of the work, and it falls straight out of system identification (§2.3).

### 1.1 What the plants look like, from our own motor model

The motor model in `motor_model.py` is `τ = G·kt·(u·V − ke·G·ω)/R`. Plugging it into `J·ω̇ = τ − b·ω − coulomb` gives:

```
ω̇ = (G·kt·V / (R·J))·u − ((G²·kt·ke/R + b) / J)·ω − coulomb/J
```

Back-EMF dominates the damping, so each joint is a **first-order velocity response**.

- **Drive loop (u → ω):** first order plus dead time (FOPDT).
- **Steer loop (u → θ):** that same first-order response followed by an integrator (θ = ∫ω), i.e. integrating plus lag plus dead time.

Numbers with the placeholder parameters from `sim_motor.py` (J = 0.3, b = 0.5):

| Loop | Static gain K | Time constant τ | Notes |
|---|---|---|---|
| Steer (G = 100) | ≈ 7.8 rad/s per unit duty | ≈ 16 ms | Integrating, so gain is in rad/s per duty |
| Drive (G = 50) | ≈ 14.4 rad/s per unit duty | ≈ 60–120 ms | Depends on how much rover mass each wheel carries |

The electrical and mechanical time constants are tiny. **The dead time θ, mostly loop delay, decides how aggressive the gains can be.** Sources of that delay:

- Unity ROS-TCP: about 34 ms at 30 fps and about 103 ms at 10 fps (measured 2026-11-24/25)
- CAN round trip and MCU latency
- **EKF fusion lag on the feedback signal.** The EKF smooths, and smoothing adds delay.
- The 100 Hz sample-and-hold (about half a sample, 5 ms)

For an integrator-plus-delay plant, the gain at which the loop starts to oscillate is roughly:

```
Ku ≈ π / (2·K·θ_eff)        θ_eff = dead time + small lags
```

| Total effective delay | Ku (steer kp at which it oscillates) | SIMC kp with τc = θ |
|---|---|---|
| 26 ms (in-physics loop) | ≈ 7.7 | ≈ 2.4 |
| 50 ms (Unity at 30 fps, effort mode) | ≈ 4.0 | ≈ 1.3 |
| 119 ms (Unity at 10 fps, effort mode) | ≈ 1.7 | ≈ 0.5 |

This matches what we have already seen by hand:

- kp 5.5 oscillated in effort mode at 30 fps.
- kp 1.8 was stable at 30 fps but would not be stable at 10 fps.
- kp 5.5 worked once the loop moved inside the physics step.

The same physics also means **the real rover's gains depend on CAN and EKF latency**, and that latency is still unknown. This is the strongest argument for identifying the plant on the real rover rather than copying gains from sim.

### 1.2 Why tuning is hard here

- **8 loops that interact.** Steering a parked wheel scrubs the tyre (about 20 N·m in Unity), and drive-wheel slip corrupts the steer data and vice versa. `cos_scaling` couples drive effort to steer error.
- **Nonlinearities:** stiction and Coulomb friction, gearbox backlash, the duty saturation at ±1, and the steer deadzone.
- **Dynamics that change at runtime:** terrain (sand, gravel, slopes), payload, battery voltage (u is duty, so loop gain ∝ V_bus), and temperature.
- **Four domains** with different delays and friction: the goal is one tuning *procedure* that works in all of them, not one set of gains.

---

## 2. The proposed method: identify, then tune with limits

### 2.1 Intuition

Think of tuning a guitar string by ear versus measuring it.

- **Ziegler–Nichols "push to oscillation"** means tightening the string until it nearly snaps, then backing off by a rule of thumb. It works, but on a rover "nearly snaps" means the wheel oscillating violently on the ground.
- **The proposed method** plucks the string gently, measures its pitch, and computes exactly how far to turn the peg.

Applied to the rover:

1. **Poke each wheel gently** (small, bounded steps) and record what happens.
2. **Summarise the response with 2–3 numbers:** how strongly it responds (K), how sluggishly (τ), and how late (θ). That is the model.
3. **Turn those numbers into gains with a formula** that has one knob, "how fast do I want the closed loop to be?" (τc). A smaller τc is snappier and a larger τc is safer.
4. **Check the answer on the model before trusting it.** Simulate the step response, measure the robustness margin, and confirm the gains are not crazy compared with the defaults.
5. **Apply carefully** and keep the old gains for rollback.

Why it is safe: you never deliberately push the system towards instability. Every gain is checked mathematically before it touches a motor, and a failure at any step falls back to known-good defaults.

Why it works with little data: the model has only 2–3 parameters, and a few seconds of step response at 100 Hz is hundreds of samples per parameter.

### 2.2 Technical pipeline

```
 ┌─────────────┐  ┌──────────────────┐  ┌─────────────┐  ┌───────────┐  ┌──────────────┐
 │ 1 pre-check │→ │ 2 excite + log   │→ │ 3 fit model │→ │ 4 tune    │→ │ 5 validate   │
 │ noise, V,   │  │ steps/relay/PRBS │  │ K, τ, θ,    │  │ SIMC/IMC  │  │ sim on model,│
 │ tilt, fresh │  │ (u, y) @100 Hz   │  │ kv, ks, R²  │  │ + ff terms│  │ Ms, bounds   │
 └─────────────┘  └──────────────────┘  └─────────────┘  └───────────┘  └──────┬───────┘
                                                                              ↓ pass
                                    rollback ← fail ← 6 verify step ← apply (bumpless)
```

**Step 1: pre-checks.**

- All 8 joints must be fresh. The adapters already drop stale joints; reuse `feedback_timeout`.
- Check V_bus, tilt and e-stop.
- Hold still for about 2 s and measure the standard deviation σ_y of θ and ω. This sets:
  - the relay hysteresis (> 3σ),
  - the minimum excitation amplitude (signal-to-noise ratio > 10),
  - the D-filter cutoff.

**Step 2: excitation.** There are two ways to do this:

- **Open loop:** inject u directly. This is simple to fit but needs a raw-effort mode, and an integrating steer will drift.
- **Closed loop (recommended):** keep `wheel_controller` running on its conservative defaults, step the *setpoint*, and log both u (from `EFFORT_CMD`) and y. Then fit the u → y plant. This is safer because the loop stays closed, the steer cannot run away, and all existing safety logic stays active. It does need excitation with enough content; plain setpoint steps through a working loop are usually enough.

Excitation signals:

- **Drive:** a sequence of ±10–20 % max-speed steps, alternating forwards and backwards so the rover ends up where it started. Add 2–3 amplitudes so the fit can separate the linear term (kv) from friction (ks).
- **Steer:** with the rover stationary (swerve can steer in place), use a relay test (±5–10°, hysteresis > 3σ) or small position steps around 0.
- **Alternative:** a PRBS (pseudo-random binary sequence) at small amplitude. It excites a wide frequency band in a short time and is better than steps for identifying delay.

**Step 3: fit the model.** Use least squares on a discrete-time model and grid-search the delay:

```
Drive (FOPDT, discrete):   ω[k+1] = a·ω[k] + b·u[k−d] + c·sign(ω[k])
   → τ = −Ts/ln(a),  K = b/(1−a),  θ = d·Ts,  coulomb term c → ks
Steer (integrator + lag):   v[k] = (θ[k+1] − θ[k])/Ts  (or the EKF rate)
                            v[k+1] = a·v[k] + b·u[k−d] + c·sign(v[k])
```

Grid-search d over 0…15 samples (0–150 ms) and keep the d with the lowest residual. Then compute:

- the fit quality, R² on held-out data (fit on 70 %, score on 30 %);
- parameter uncertainty from the least-squares covariance.

A relay test gives Ku and Pu directly, through the describing-function approximation Ku = 4h / (π·a). This is a useful cross-check on θ.

**Step 4: compute the gains.** Use SIMC (Skogestad, 2003). It is IMC-derived, simple, and has the single knob τc:

| Plant | kp | Ti (so ki = kp/Ti) | Td |
|---|---|---|---|
| FOPDT K, τ, θ (drive) | τ / (K·(τc+θ)) | min(τ, 4(τc+θ)) | 0 |
| Integrating K, θ (steer) | 1 / (K·(τc+θ)) | 4(τc+θ) | 0 |
| Integrating plus lag τ₂ (steer, exact) | same as above | same as above | τ₂ (D on measurement, which we already have) |

Choose τc = θ for "tight but robust" or τc = 2–3θ for "gentle". Our steer lag τ₂ ≈ 16 ms can also be folded into θ using Skogestad's half rule; that is what §1.1 does.

The feedforward comes for free from the same fit:

- `kv = 1/K` for drive (duty per rad/s). The current 0.0625 = 1/16 is exactly this for the placeholder motor.
- `ks` is the Coulomb term divided by the input gain (the duty that just breaks away).
- `kr = 1/K` for steer (duty per rad/s of setpoint rate). The current 0.125 ≈ 1/8.

**With good feedforward, the PID only has to correct the residual**, so kp and ki can stay modest, and modest gains are robust gains.

**Step 5: validate.** Reject the result, or increase τc and retry, if any check fails:

- **Fit quality:** R² > 0.8 on held-out data, and the excitation was informative (the input amplitude was well above the noise; regressor matrix condition number < 10³).
- **Model step response** with the new gains. Simulate including saturation, deadzone and the fitted delay. Overshoot must be below 10 % and the settling time within limits.
- **Robustness: peak sensitivity Ms = max|1/(1+L(jω))| ≤ 1.4–1.6.** This guarantees:
  - Ms 1.4 → GM ≥ 3.5 (10.9 dB) and PM ≥ 41.8°
  - Ms 1.6 → GM ≥ 2.67 (8.5 dB) and PM ≥ 36.4°

  (General formulas: GM ≥ Ms/(Ms−1), PM ≥ 2·asin(1/(2Ms)).) Ms = 2.0 corresponds to the "6 dB" figure, which is a looser bound than the pasted text implies.
- **Robust to model error:** repeat the Ms check with θ × 1.5 and K × 1.3. Delay is what we know least well.
- **Hard bounds:** every gain must lie within 0.25× to 4× of the domain default.
- **Consistency:** the 4 drive (or 4 steer) wheels should identify within about ±30 % of each other. A clear outlier is a **hardware diagnostic**, such as a dragging brake, a loose encoder or a bad driver, not a reason to tune that wheel differently.

**Step 6: apply and verify.**

- **Bumpless transfer.** Our PID stores I already multiplied by ki (`I += ki·e·dt`), so changing ki causes no jump. Changing kp causes a jump of Δkp·e, so apply the new gains while parked with e ≈ 0, or ramp them over 0.5 s.
- **Verify** with one small step per loop on the real plant. Compare the measured overshoot and settling time against the model prediction; if the error is above about 30 %, roll back.
- **Persist:** write the accepted gains, the model (K, τ, θ) and the timestamp to a YAML file such as `config/tuned_<domain>.yaml`. Next boot can then start from them and only re-verify.

**Guardrails that run the whole time:**

- Abort on tilt, motor current, temperature or e-stop.
- Watchdog: the MCU watchdog already exists.
- Excitation amplitude and rate limits.
- Limit the drive excitation so the rover never leaves a 1–2 m box.
- After the startup tune, any online change to the gains is rate-limited.

### 2.3 Review of the pasted proposal

What it gets right:

- Model-based tuning with a validation gate is the right primary approach for a startup tune, and it is the industry norm. Commercial process-control autotuners work this way, and relay autotuning (Åström–Hägglund) is in most industrial PID controllers.
- Tuning the loops one at a time, because speed and steer are coupled.
- Treating steer as an integrating plant and drive as FOPDT, which matches our physics (§1.1).
- Saying that RL/NN is the wrong tool *for the 60-second startup problem*.

What needs correcting or adding for our stack:

1. **The Ms → margin numbers.** Ms 1.4–1.6 means about 8.5–11 dB of gain margin and 36–42° of phase margin, not "about 6 dB".
2. **Identify the feedforward (kv, ks, kr), not only the PID gains.** Our controller depends on it.
3. **Identify through the same feedback path the controller uses**, which is the EKF output, so that the EKF lag appears in θ. Identifying on raw encoders and then running on EKF values would give gains that are too aggressive.
4. **Battery voltage.** Loop gain scales with V_bus, so either normalise u by V_bus/V_nominal in the adapter or re-tune when the voltage shifts by more than about 10 %.
5. **Closed-loop excitation** is safer than open loop and fits the existing architecture.
6. **"NN can't do anything in 60 s" is only half true.** A NN *trained offline in sim* can do its inference in milliseconds at startup (§4.3). It still has to pass the same validation gate.
7. **60 s for 8 loops is tight but doable** if the 4 drive wheels are excited together (straight back and forth) and the 4 steer wheels are relayed together while stationary. The fit is still done separately per wheel.
8. **Unity setpoint mode** runs the PID inside Unity, so u is not on a ROS topic. Use effort mode for identification (at the editor's real fps), or add u to the bridge's feedback.

---

## 3. Classical and rule-based alternatives

### 3.1 Ziegler–Nichols, ultimate-gain method

- **Intuition:** raise kp until the loop oscillates steadily, note that gain Ku and the period Pu, then use a table (kp = 0.6Ku, …).
- **Pros:** needs no model.
- **Cons:** drives the rover to marginal stability. The table targets a quarter-amplitude decay ratio, which means 25–50 % overshoot. It is not repeatable on loose terrain.
- **Verdict:** do not use it on the real rover. In sim it is fine as a baseline to compare against.

### 3.2 Relay autotuning (Åström–Hägglund)

- **Intuition:** replace the controller with a bang-bang switch of size ±h. The loop then oscillates by itself at exactly its critical frequency, but with *bounded* amplitude that you choose.
- **Technical:** describing-function analysis gives Ku = 4h/(π·a), where a is the oscillation amplitude, and Pu is the measured period. Then use Z-N or (better) Tyreus–Luyben or SIMC-from-relay rules. Hysteresis rejects noise. An asymmetric or biased relay also identifies the static gain.
- **For us:** an excellent fit for the steer loops, which are integrating plants with friction. Relay ±0.2 duty and watch for a ±5° limit cycle. It is a good **cross-check** on the θ found by the step fit.

### 3.3 Step-response / reaction-curve methods (Cohen–Coon, AMIGO, SIMC)

- The pasted proposal is in this family, but with a least-squares fit instead of drawing a tangent by hand.
- **AMIGO** (Åström–Hägglund) is an alternative tuning rule optimised for Ms ≈ 1.4. It is worth running next to SIMC and picking the one that validates better.

### 3.4 Lambda / IMC tuning

- Same idea as SIMC: choose a closed-loop time constant λ, then invert the model.
- SIMC is IMC with better integral action for slow and integrating plants.

### 3.5 Frequency-domain and optimisation-based design (loop shaping, MIGO)

- **Intuition:** instead of a formula, *search* for the PID gains that maximise performance subject to a robustness limit.
- **Technical:** take the identified model P(s) and solve

  maximise ki (equivalently, minimise the integrated error under a load disturbance) subject to Ms ≤ 1.4, Mt ≤ 1.4.

  This is MIGO (M-constrained integral gain optimisation). It is a small non-convex optimisation, solvable in under 1 s with scipy over the three gains.
- **For us:** a drop-in upgrade for Step 4. It gives the most performance that still has a guaranteed margin. Run it as "SIMC first, MIGO if time allows".

---

## 4. Data-driven, optimisation and ML/DL approaches

These sit on a spectrum from "learn a tiny model" to "learn the whole controller".

### 4.1 Model-free, one-shot data-driven tuning: VRFT

- **Intuition:** "Given this recorded data, which controller *would have* produced this output if I wanted the loop to behave like my reference model M?" You compute it directly from one batch of data, with no model and no repeated experiments.
- **Technical:**
  1. Record (u, y) from any reasonably exciting experiment.
  2. Compute a *virtual reference* r̄ = M⁻¹·y and a virtual error ē = r̄ − y.
  3. Find the PID parameters by linear least squares so that C(ē) ≈ u.

  The PID is linear in (kp, ki, kd), so this is one least-squares solve.
- **Pros:** one batch of data and no model structure to choose. Fast enough for the 60 s window.
- **Cons:** sensitive to noise (needs instrumental variables), and stability is not guaranteed, so still validate. It handles delay poorly unless M includes it.
- **For us:** a viable alternative to Steps 3 and 4. Implement it alongside SIMC and compare in sim.

### 4.2 Iterative methods: IFT, extremum seeking, Bayesian optimisation

All of these run repeated closed-loop trials and improve the gains each time. They are **too slow for a 60 s startup**, but well suited to **offline tuning in sim** and to **slow online refinement** after startup.

**Iterative Feedback Tuning (IFT).** Estimates the gradient of a cost J = Σ e² + λ·Σ u² from special closed-loop experiments, then takes gradient steps. It is model-free but needs 2–3 experiments per iteration.

**Extremum seeking.** Add a small sinusoidal dither to each gain, correlate it with the change in cost to estimate the gradient, and climb it. It is very simple and runs online continuously. Convergence is slow (minutes), but it is ideal for "keep adapting while driving".

**Bayesian optimisation (BO).**

- *Intuition:* every trial is expensive, so build a probabilistic map (a Gaussian process) of "gains → cost", and pick the next trial where the improvement is likely to be large *and* uncertain.
- *Technical:* use a GP surrogate over (kp, ki, kd) and an acquisition function (EI or UCB). It typically converges in 20–50 trials for a 3-D gain space.
- *Safe BO (SafeOpt):* only tries gains that the GP is confident satisfy a safety constraint, for example overshoot < 20 % and no oscillation. It is published for quadrotor and robot-arm PID tuning on real hardware.
- *For us:* the best tool for **offline sim tuning**, such as finding the best τc per domain or tuning the feedforward and filter constants, and for **field refinement**, for example 30 short test drives on a new terrain.

**Evolutionary search (CMA-ES, genetic algorithms).** Same role as BO, but it needs hundreds to thousands of trials. That is fine in the pure-Python mock domain (thousands of runs per minute) and impractical on hardware.

### 4.3 Learned tuners: neural networks that output gains

**Supervised "probe → gains" network.** This is the one ML approach that genuinely fits the 60 s window.

- *Intuition:* teach a network, in sim, to look at a short probe response and say "these are the right gains", the way an experienced engineer looks at a step response and knows what to change.
- *Technical:*
  1. Generate about 10⁴–10⁶ randomised plants in the mock sim: randomise J, b, friction, backlash, delay (0–150 ms), noise, V_bus and payload.
  2. For each plant, compute the "optimal" gains offline with MIGO or BO, which is slow but only done once.
  3. Train an MLP or a 1-D CNN/GRU: input is the probe (u, y) time series or the fitted (K, τ, θ) features; output is the gains.
  4. At startup, run the same probe and do one millisecond-scale inference.
- *Pros:* can capture nonlinear effects such as stiction and backlash that SIMC formulas ignore. Inference is instant.
- *Cons:*
  - Only as good as the sim's coverage. If the real rover's latency or friction falls outside the training distribution, it fails silently.
  - There is no stability guarantee by itself.
  - It is a lot of infrastructure compared with SIMC.
- *Must:* pass the same Step 5 validation gate. In practice, SIMC on (K, τ, θ) already captures most of what this network would learn for linear-ish plants, so its added value is mainly in the nonlinear corner cases.

**Reinforcement learning (RL).** There are three ways to use it:

- **RL outputs the gains once (episodic):** the agent observes the probe and the action is (kp, ki, kd). This is essentially BO or a learned tuner with a worse sample efficiency.
- **RL schedules the gains online:** a policy adjusts the gains every 100 ms based on the state (speed, slip, terrain features). It is powerful for changing terrain, but needs a sim with realistic wheel–terrain contact (Gazebo or Unity, not mock), plus domain randomisation and careful bounds.
- **Residual RL:** keep the PID, and let a small policy add a bounded correction Δu (say |Δu| ≤ 0.1). It is safer than RL alone, because if the policy is useless the PID still works.
- *Tools:* stable-baselines3 (PPO or SAC), with the mock or Gazebo domain wrapped as a Gymnasium env.
- *Verdict:* a research project, not a startup tuner. It is worth considering later for terrain adaptation.

**Neural system identification plus model-based design.**

- Fit a small NN (or a GP) dynamics model instead of FOPDT, then tune the PID or MPC against it.
- It is useful only if the FOPDT fit is consistently poor (R² < 0.8), for example because of strong backlash or terrain effects.
- Fitting a NN in 60 s on a PC is possible for tiny networks, but it is harder to validate than 3 physical parameters.

### 4.4 Gain scheduling (any of the above, applied per regime)

- **Intuition:** use different gains for different conditions. Tune at a few operating points (low and high speed, flat and slope, light and loaded) and interpolate between them.
- **Technical:** a lookup table or a small NN mapping a scheduling variable (speed, estimated slip, V_bus) to gains. Every table entry is validated by Step 5, and the interpolation is rate-limited.
- **For us:** the natural "after the first minute" layer. The scheduling variables are already available (wheel ω, the EKF body velocity, V_bus).

---

## 5. Adaptive control: continuous self-tuning

These methods keep adapting forever instead of tuning once.

**Self-tuning regulator (STR).**

- **Intuition:** run Steps 3–4 *continuously*. Recursive least squares (RLS) updates (K, τ) at every sample, and the gains are recomputed from the latest model.
- **Technical:** RLS with a forgetting factor λ ≈ 0.98–0.995, then SIMC or pole placement each cycle.
- **The catch is persistent excitation.** When the rover cruises at constant speed there is no new information, and RLS with forgetting can "blow up" (the covariance grows without bound). The standard fixes are:
  - freeze the update when the excitation is low,
  - use directional forgetting,
  - add a tiny dither.
- **For us:** this is the passive "learn while the operator drives" path from the proposal. It is a good *second* layer, and should be bounded by the same 0.25×–4× limits.

**MRAC (model reference adaptive control) and L1 adaptive control.**

- **Intuition:** define how you want the wheel to respond (a reference model), and continuously adjust the parameters so the real wheel tracks the reference model.
- **L1 adaptive** adds a low-pass filter on the adaptation, which decouples adaptation speed from robustness. It has flown on real aircraft (NASA's AirSTAR).
- **For us:** an elegant approach, but it replaces the PID structure rather than tuning it, and it is harder to reason about than gains in a YAML file. It suits the drive loop's changing load if gain scheduling turns out not to be enough.

**Disturbance-observer / ADRC approaches.**

- **ADRC (Active Disturbance Rejection Control):** an extended state observer estimates "everything I didn't model" (friction, slope load, terrain drag) as one lumped disturbance and cancels it. What is left is a simple integrator chain with essentially one tuning knob (the observer bandwidth).
- **For us:** worth knowing about. It handles terrain changes very well and its tuning is easy to understand. It is an alternative to "PID + autotuning", not a way of autotuning.

---

## 6. MPC as a replacement

### 6.1 Intuition

PID reacts to the current error. MPC **plans**: at every step it simulates the next N steps with a model, chooses the best future sequence of inputs that respects the limits, applies only the first one, and then replans.

It is like a driver looking ahead down the road, rather than only correcting how far the car is from the lane line right now.

### 6.2 Where MPC could sit in our stack

```
cmd_vel / Nav2 path
      │
      ▼
[A] vehicle-level controller  ← MPC fits best here (path tracking, mode-aware, constraints)
      │  body twist / per-wheel setpoints
      ▼
swerve_kinematics (ackermann / crab / explicit)
      │  8 setpoints
      ▼
[B] wheel_controller, 8 loops ← PID today; MPC possible but low value
      │  duty u
      ▼
adapter (mock / gazebo / unity / CAN)
```

**Option A: MPC at the vehicle level (recommended if we want MPC).**

- The model is swerve kinematics plus first-order wheel lags.
- Constraints: max steer angle and steer rate, max wheel speed, acceleration, and the minimum turn radius.
- The cost is path-tracking error plus control effort and smoothness.
- Off-the-shelf in ROS 2 Jazzy: the **Nav2 MPPI controller** (sampling-based MPC, supports holonomic and omni motion models). There is also the Regulated Pure Pursuit controller as a non-MPC baseline.
- Custom options: CasADi plus acados (nonlinear MPC at 20–50 Hz is easy for this size of model).
- The wheel PIDs stay underneath. MPC benefits from them because a well-tuned inner loop makes the outer model simple and accurate. **So MPC does not remove the need for wheel autotuning; it raises its value.**

**Option B: MPC replacing the wheel PIDs.**

- Each wheel loop has 2–3 states (θ, ω, and a delay chain), so a linear MPC is a small QP. OSQP solves it in about 0.1 ms, which is fine at 100 Hz even in Python.
- **Advantages over PID:**
  - It handles the duty saturation explicitly, so windup cannot happen at all.
  - It compensates for known delay by predicting through it (similar to a Smith predictor).
  - It can coordinate all 4 steers, for example "don't drive until steer is aligned" as a constraint rather than `cos_scaling`.
- **Disadvantages:**
  - It still needs the identified model, so identification (§2 Step 3) is needed anyway.
  - The tuning moves from gains to weights (Q, R) and the horizon, which are less intuitive.
  - It is sensitive to model error in the delay.
  - It is harder to port to the Unity in-physics loop, which currently uses a C# PID port.
  - Deadzone, stiction and backlash are as awkward for MPC as for PID.
- **Verdict:** low value for these wheel loops. The plants are near first-order, so a well-tuned PID with feedforward is already close to optimal.

**Cheaper delay fix: a Smith predictor.** If delay turns out to be the real limit (as in Unity effort mode), a Smith predictor (PID plus an internal FOPDT model that "predicts away" the delay) gets most of MPC's delay benefit with a fraction of the complexity. It uses the same identified K, τ and θ.

### 6.3 MPC summary

| | PID + autotune | Linear MPC per wheel | Vehicle-level MPC (Nav2 MPPI / acados) |
|---|---|---|---|
| Needs a model | Yes (3 parameters) | Yes (same model) | Yes (kinematics plus wheel lags) |
| Handles constraints | Clamps plus anti-windup | Natively | Natively |
| Handles delay | Detuned gains | Predicts through it | Predicts through it |
| Compute | Trivial | Small QP at 100 Hz | 20–50 Hz NMPC or MPPI |
| Tuning effort | τc (1 knob) | Q, R, N | Cost weights, horizon |
| Debuggability | High | Medium | Medium |
| Value for us | **Essential** | Low | **High later**, for path tracking |

---

## 7. Comparison and recommendation

| Method | Works in a 60 s startup? | Safety guarantee | Data/sim needed | Effort | Best use here |
|---|---|---|---|---|---|
| Z-N ultimate gain | Yes | None (marginal stability) | None | Low | Sim baseline only |
| Relay autotune | Yes | Bounded amplitude | None | Low | Steer loops; cross-check θ |
| **SysID + SIMC + validation** | **Yes** | **Ms check, bounds, rollback** | **None** | **Medium** | **Primary startup tuner** |
| SysID + MIGO | Yes (< 1 s solve) | Ms constraint built in | None | Medium | Upgrade of Step 4 |
| VRFT | Yes | Validate after | None | Medium | Model-free alternative to compare |
| IFT / extremum seeking | No (minutes) | Bounded steps | None | Medium | Online refinement |
| Bayesian optimisation (safe) | No (20–50 trials) | SafeOpt constraint | Sim or field trials | Medium | Offline sim tuning; field refinement |
| CMA-ES / GA | No | None | Fast sim | Low | Offline in the mock domain |
| Learned tuner (NN) | Yes (inference) | None; needs the gate | Large randomised sim | High | Later, if SIMC misses nonlinear cases |
| RL gain scheduling | No | None; needs bounds | Gazebo/Unity plus randomisation | Very high | Research: terrain adaptation |
| STR (RLS) | Partly (passive) | Bounds plus freeze | None | Medium | Second layer: learn while driving |
| L1 / MRAC / ADRC | Not tuning | Theory-backed | Model or bandwidth | High | Alternative controller if loads vary a lot |
| Smith predictor | With the SysID model | Robust if θ is right | Same model | Low | If delay dominates (Unity, CAN) |
| MPC (wheel level) | With the SysID model | Constraints native | Same model | High | Not recommended |
| MPC (vehicle level) | No (it is a controller) | Constraints native | Kinematics | Medium (MPPI) | Path tracking on top of the tuned PIDs |

**Recommended roadmap:**

1. **Phase 1, startup tuner.** Closed-loop excitation, then a FOPDT/integrator fit with a delay grid, then SIMC for the PID gains and kv/ks/kr, then the validation gate (R², Ms on the nominal and perturbed models, bounds, wheel consistency), then bumpless apply, verify and rollback. Add a relay test on steer as a cross-check. Add MIGO as an optional Step 4.
2. **Phase 2, offline sim optimisation.** Use (safe) BO or CMA-ES in the mock domain to choose the meta-parameters: τc/θ ratio, excitation amplitude and length, and the validation thresholds. Use the result to measure the Phase 1 success rate across randomised plants.
3. **Phase 3, after startup.** Gain scheduling on speed and V_bus, plus a bounded RLS/STR refinement with an excitation-freeze rule. Consider a Smith predictor if the real CAN+EKF delay is large.
4. **Phase 4, optional.** Nav2 MPPI as the vehicle-level controller. Investigate a learned tuner or residual RL only if Phases 1–3 leave a measurable gap on real terrain.

---

## 8. Testing in simulation

### 8.1 Which domain tests what

| Domain | Fidelity | Speed | Use for |
|---|---|---|---|
| **Offline batch (pure Python)**: `mobility_core.PID` plus `JointPlant` plus injected delay, noise and backlash, with no ROS | Low–medium | Thousands of runs per minute | Unit tests; Monte Carlo over randomised plants; BO/CMA-ES; training a learned tuner |
| **mock** (`mock_adapter`) | Same plant, full ROS graph | Real time | End-to-end node logic: state machine, abort, rollback, YAML persistence |
| **Gazebo** | Contact, ground friction, ros2_control | About real time | Coupling between steer scrub and drive; terrain |
| **Unity** | Different physics; real 10–30 fps delay in effort mode | Real time (headless: `run_bridge_test.sh`) | Large-delay robustness; a second independent plant to catch over-fitting |

A tuner that works in all four with the **same code and thresholds** is a strong sign it will work on the real rover.

### 8.2 Plant randomisation for the offline batch

To add to `JointPlant` for the test harness (the core model stays unchanged):

- **Inertia J:** ×0.5–3 (payload, ground contact)
- **Viscous b, Coulomb friction:** ×0.3–3 (terrain, temperature)
- **Backlash:** 0–2° (steer gearbox)
- **Delay:** 0–150 ms (a FIFO buffer on u and/or y; covers CAN, EKF and Unity)
- **Measurement noise:** σ 0–0.5° and 0–0.1 rad/s; plus EKF-style low-pass on y (adds lag)
- **V_bus:** 20–26 V (loop gain)
- **Load torque steps:** a slope or a rock hit during the verification step

### 8.3 Metrics and pass criteria

For each randomised plant, record:

- whether the tuner accepted, softened or rejected;
- whether the identified (K, τ, θ) is within ±20 % of the truth (available only in sim, and very valuable);
- the closed-loop step response on the **true** plant: overshoot, settling time, IAE;
- the steady-state error and the hill-hold drift;
- the true Ms;
- the effort RMS and the saturation percentage;
- the time taken;
- whether rollback triggered correctly on deliberately broken cases (a stuck wheel, a sign-flipped encoder, a stale joint).

Suggested targets for Phase 1 across the randomised set:

- ≥ 95 % accepted;
- 0 % accepted with true Ms > 2 (no unsafe acceptances);
- every broken case rejected;
- under 60 s per full tune.

### 8.4 Comparisons to run

1. Default gains against SIMC against MIGO against VRFT against Z-N (baseline), all on the same randomised plants.
2. Closed-loop excitation against open-loop excitation: fit accuracy and safety.
3. Step excitation against PRBS against relay: accuracy of θ per second spent.
4. With and without the EKF-lag model in the fit, which tests the §2.3 point 3 claim directly.
5. Unity effort mode at 10, 30 and 60 fps: does the tuner find the correct kp ceiling by itself? (Expected roughly: kp ≈ 0.5 at 10 fps and about 1.3 at 30 fps; see §1.1.)

### 8.5 Sim-to-real cautions

- Sim friction and contact are always wrong. Rely on the tuner identifying the plant, not on gains copied from sim.
- First real-rover runs: wheels off the ground, then on flat ground, then on terrain. On a stand the drive inertia is much lower, so its gains will **not** transfer to the ground; use the stand only to check that the pipeline works.
- Measure the real CAN and EKF delay first (timestamp u out against the y response). That single number decides most of the tuning.

---

## 9. Suggested implementation layout

This keeps the existing split: pure Python in `mobility_core`, ROS in `mobility_ros`, and hardware specifics in YAML.

```
mobility_core/mobility_core/tuning/
    excitation.py   # step sequences, PRBS, relay; amplitude/rate limits
    sysid.py        # FOPDT / integrator+lag LS fit, delay grid, R², covariance, relay Ku/Pu
    rules.py        # SIMC, AMIGO, (MIGO via scipy) → PIDGains incl. kv/ks/kr
    validate.py     # model sim with sat/deadzone/delay, Ms (nominal + perturbed), bounds, consistency
mobility_core/test/test_tuning.py      # recovers known K,τ,θ from JointPlant data; rejects bad data
tools/autotune_batch.py               # offline Monte-Carlo harness (§8.2–8.4), no ROS
mobility_ros/mobility_ros/autotune_node.py
    # state machine: precheck → excite (publishes setpoints via scripted_drive-style topics,
    # logs EFFORT_CMD + joint feedback) → fit → tune → validate → set wheel_controller
    # params (or controller_config JSON in unity remote mode) → verify → persist/rollback
mobility_bringup/config/autotune.yaml  # τc ratio, amplitudes, thresholds, bounds — per domain overridable
```

Open items before implementing:

- Does `wheel_controller` accept gain changes at runtime (a parameter callback), or does it need a `/mobility/set_gains` service?
- Unity setpoint mode: either identify in effort mode, or add u to the bridge feedback.
- The real CAN+EKF latency budget. Add it to `OPEN_QUESTIONS.md`.

---

## References

- S. Skogestad, "Simple analytic rules for model reduction and PID controller tuning", *J. Process Control*, 2003 (SIMC).
- K. J. Åström, T. Hägglund, *Advanced PID Control*, ISA, 2006 (relay autotuning, AMIGO, MIGO, Ms).
- M. C. Campi, A. Lecchini, S. M. Savaresi, "Virtual reference feedback tuning", *Automatica*, 2002 (VRFT).
- H. Hjalmarsson et al., "Iterative feedback tuning: theory and applications", *IEEE Control Systems*, 1998 (IFT).
- F. Berkenkamp, A. Schoellig, A. Krause, "Safe controller optimization for quadrotors with Gaussian processes", ICRA 2016 (SafeOpt).
- N. Hovakimyan, C. Cao, *L1 Adaptive Control Theory*, SIAM, 2010.
- J. Han, "From PID to active disturbance rejection control", *IEEE Trans. Ind. Electron.*, 2009 (ADRC).
- L. Ljung, *System Identification: Theory for the User*, 2nd ed., 1999.
- Nav2 MPPI controller documentation (ROS 2 Jazzy).

---

## 10. Implementation and simulation results (2026-11-25, branch `pid_auto`)

The recommended pipeline (§2) is implemented and validated in simulation up to the
real-rover software path on the bench. Gazebo/Unity runs (L5) and the hardware stages are
still to do.

### 10.1 What exists and how to run it

| Piece | File |
|---|---|
| Maths (no ROS): excitation, fit, SIMC, gate | `mobility_core/mobility_core/tuning/` (`excitation`, `sysid`, `rules`, `validate`, `pipeline`) |
| Bumpless live gain change | `PID.set_gains`, `WheelController.set_gains`; `wheel_controller` parameter callback |
| ROS node | `mobility_ros/autotune_node.py` (`ros2 run mobility_ros autotune`) |
| Settings, used by the node AND the harness | `mobility_bringup/config/autotune.yaml` |
| Offline Monte Carlo + hindcasts + faults | `tools/autotune_batch.py` |
| Unit tests | `mobility_core/test/test_tuning.py` |

```bash
# tune (runs instead of swerve_kinematics; exits when done)
ros2 launch mobility_bringup mobility.launch.py domain:=mock autotune:=true
# -> ~/.ros/mobility_autotune/autotune_<domain>_<stamp>.{json,yaml,npz}
# acceptance test with the tuned gains
ros2 launch mobility_bringup mobility.launch.py domain:=mock demo:=true \
     extra_params:=~/.ros/mobility_autotune/autotune_mock_<stamp>.yaml
# offline validation (about 20 s on 16 cores)
python3 tools/autotune_batch.py --n 200
```

`wheel_controller` now publishes the resolved gains on `/mobility/controller_gains` (latched
JSON) and accepts `steer.*`, `drive.*` and `<joint>.*` gain changes while running. Values
are checked (finite, ≥ 0) and swapped in without a jump in u.

### 10.2 Design details that differ from §2, and why

| Topic | Implemented | Reason (found in simulation) |
|---|---|---|
| Fit method | Output-error (simulate the model from u, compare with y), on the **rate** for both loops; grid over delay × τ with linear least squares | ARX fails on staircase feedback (20 Hz data at 100 Hz). Fitting the steer *angle* drifts: a small duty that does not move a stuck wheel integrates into a large position error |
| Steer excitation | ±ramps at **two rates** (0.5 and 1.5 rad/s) | At one speed, the plant gain and the Coulomb friction cannot be told apart (K came out 30 % low with negative friction) |
| Validation split | Blocked cross-validation (every third 0.5 s block held out) | "Last 30 %" validated on a different leg than it trained on |
| Sample-and-hold feedback | Detected (hold length L); the fit uses the centre of the stairs, and the perturbed robustness check adds L samples of delay | A 10–20 Hz hold behaves like more delay than a pure delay near the hold rate: the true gain margin was 2–2.5 where the model said 4 |
| Integral time | SIMC first; if the overshoot check fails, Ti = 4(τc+θ) ("slow"); τc ratio 1 → 12 | With exact feedforward (kv = 1/K) the SIMC integral winds up on the ramp lag: 25–45 % overshoot |
| Overshoot (steer) | Absolute limit 0.06 rad; band 0.05 rad (inside the 3° acceptance tolerance) | Relative limits punished small moves; the acceptance test is in degrees |
| Gate checks | Ms ≤ 1.5 on the exact *sampled* loop (discrete plant + the real discrete PID), Ms ≤ 2 on K×1.3 and delay×1.5 (+1 hold); closed-loop poles; simulated move with the real `PID` class + stiction; parked-hold jitter; bounds 0.02–4× (kp, ki) | |
| Bounds | kp, ki lower bound 0.02× (not 0.25×) | Long delay legitimately needs very low gains (Unity 10 fps: kp 0.3 instead of 5.5). Lower is the safe direction |
| Verification on the plant | Overshoot/steady error within 1.5× the gate limits, no sustained oscillation, no saturation; parked hunting warns at 0.5°, rolls back at 1.5° | See §10.4: hunting at the steer encoder's resolution happens with any gains |

### 10.3 Offline results (`tools/autotune_batch.py --n 200`, 1200 random plants)

The plants are randomised: inertia ×0.5–3, viscous and Coulomb friction ×0.3–3, V_bus 20–26 V, noise, steer backlash 0–2°, and delay 0–120 ms (ideal chain). Every truth check runs on the true nonlinear plant, not on the model.

| Loop / chain | Accepted | Accepted but true GM < 2 | K error ≤ 20 % | True response within limits | Defaults with true GM < 2 |
|---|---|---|---|---|---|
| drive / ideal  | 200/200 | **0** (true Ms ≤ 2: 0 violations) | 100 % (median 0.4 %) | 100 % | 66/200 |
| drive / bench  | 200/200 | **0** | 100 % (1.0 %) | 100 % | 0/200 |
| drive / frames | 200/200 | **0** | 100 % (0.8 %) | 98 % | 4/200 |
| steer / ideal  | 200/200 | **0** (true Ms ≤ 2: 0 violations) | 100 % (0.5 %) | 99 % | 32/200 |
| steer / bench  | 200/200 | **0** | 100 % (14.6 %) | 100 % | 194/200 |
| steer / frames | 197/200 | **0** | 99 % (7.3 %) | 100 % | 0/200 |

In the ideal chain the delay was found within 20 ms on 100 % of plants. All fault cases were rejected: a stuck wheel, a sign flip and a dead encoder, for both loops. Hindcasts:

1. **20 Hz bench drive.** The tuner finds a 70 ms delay and gives kp 0.03 / ki 0.04. It rejects the sim gains 0.3/1.0, for which Ms = ∞ (they oscillated at 3.5 Hz on the bench). The hand-found 0.05/0.3 come out as marginal: Ms 1.6, or 3.0 with the perturbed model.
2. **Unity effort mode at 30 fps.** kp 5.5 is rejected (Ms 3.9) and the tuner gives kp ≈ 1.0.
3. **10 fps.** kp 1.8 is rejected (Ms 3.1) and the tuner gives kp ≈ 0.3.

These use our steer plant, not Unity's, so they check the mechanism, not Unity's exact numbers.

The price of the guaranteed margin: where the defaults happened to be stable, they are often faster. IAE was no worse than the defaults in only 44–71 % of plants.

### 10.4 ROS end-to-end (L3 mock, L4 real software path on the bench)

**Mock** (`domain:=mock autotune:=true`, about 26 s):
- Identification: drive K = 14.0–14.4, τ = 51–60 ms (the true values are 14.4 and 60 ms); steer K = 6.8–7.2 (true 7.2).
- All 8 joints were accepted and verified.
- With the tuned YAML, `scripted_drive` passes **default 11/11** and **hold**: parked error 0.09–0.11° against the defaults' 0.18°, back-and-forth 0.00°.
- Fault drills: an e-stop during identification aborts with nothing applied. An e-stop after applying rolls all 8 joints back. Killing the adapter (stale feedback) aborts.

The mock tests turned up two bugs:
- `JointPlant` Coulomb friction chattered. The velocity flipped sign every substep, which caused non-physical creep and a false hold-test failure. It is fixed: friction now stops a joint and cannot reverse it. A regression test is in `test_core.py`.
- The node crashed on an rclpy logger quirk while aborting. It is fixed, and every tick is now guarded.

**Real software path, bench** (`domain:=real fake_wheels:=true`: the real `can_adapter`, the EKF, 20 Hz data and 7-bit PWM):
- **Drive identification works.** K = 14.1–14.8, τ ≈ 85 ms and delay 70–80 ms, consistent across the 4 wheels and matching the harness.
- **The deadband compensation exceeds the friction (Q22).** With `deadband: 0.05` the tuner identifies *negative* friction, because 0.05 duty of compensation is more than the bench motor's ~0.028. The gate then refuses, for predicted overshoot.
- **The verification step catches a model mismatch.** With `deadband: 0`, all 4 drive joints pass the gate, but on the plant they overshoot 34–46 % against a predicted 11 %. Verification catches this and **rolls back**. The cause appears to be integral windup at the start of each ramp: the tick-based speed reads 0 until the wheel has moved a full tick. Add to that the deliberately slow integral, and the unwinding takes seconds. The harness bench chain does not reproduce this yet, even with PWM quantisation. The raw logs (`.npz`) are saved for an offline replay.
- **The existing default steer gains hunt badly when parked (Q23).** This is a finding about the current stack, not about the tuner. In the bench hold test the defaults show 471° of back-and-forth with `deadband: 0.05`, and 53° with 0. The tuned steer gains hunted far less (0.03–0.05 rad) but still exceeded the 1.5° rollback limit, so they were rolled back.

### 10.5 Confidence for hardware, and what is next

What the simulations show:
- Under wide plant variation, with the noise, delays, holds and quantisation we can model, the gate has not let unsafe gains through: 0 of 1189 accepted plants.
- On the real software path, verification and rollback catch what the model misses.

What they do not show yet:
- That the gains will be *better* than hand tuning on the 20 Hz real path. The drive verification failure above has to be fixed first.
- Gazebo and Unity (L5).

Next steps, in order:
1. **Fix the drive ramp windup.** Replay the bench `.npz` logs in the harness to reproduce the failure. The likely fix is a two-degree-of-freedom error (feedback acting on the deviation from the feedforward's *expected* response). That is a `pid.py` structure change, and the C# port `MobilityPid.cs` would need the same change, so it needs your decision. A less invasive alternative is a minimum-speed condition before the integrator runs.
2. **Q22/Q23 on the real config:** set `deadband` from the identified friction; set the steer deadzone to at least half an encoder count, or use the quadrature signal.
3. **L5:** Gazebo, and Unity `unity_control:=effort` at 10/30/60 fps.
4. **H0–H4** on the rover, with `apply: false` first (§6 of the plan).

### 10.6 Update (2026-11-25, later): parked integral, 2-DOF PID, steer deadzone

**Root cause of the bench drive failure (§10.4).** A replay of the bench logs through the identified model reproduced the measured speed: the *model* was right. What it missed was the starting state. A parked wheel held by stiction keeps up to about ±friction of integral without moving. On the bench that was +0.0265 duty before a forward move. The gate had simulated every move from a clean integrator.

The gate and the harness now start every simulated move from I = 0, +friction and −friction, and judge the worst case. Judged that way, no plain PI with exact feedforward passes on a delayed, high-friction plant:
- a fast integral winds up on the ramp lag and overshoots 27–40 %;
- a slow integral leaves a 2 s tail of 0.1–0.2 rad/s.

**2-DOF error (pid.py and MobilityPid.cs; approved).** This is opt-in through two new `PIDGains` fields, `ref_delay` and `ref_tau`; both 0 means exactly the classic PID.
- P and I act on `r − y`, where r is the setpoint delayed by `ref_delay` and lagged by `ref_tau`, i.e. what the feedforward is expected to achieve. The feedforward keeps the raw setpoint.
- The tuner sets `ref_delay` to the identified delay plus one sample, and `ref_tau` to the identified lag. With that, the strong SIMC integral is usable and the parked kick unwinds in about 0.5 s.
- The C# port is identical: `unity/parity/parity.py` shows **0 difference**, now with 2-DOF joints (delay plus lag, and lag only) alongside classic ones.
- Live switching (`set_gains`) is bumpless in every on/off/delay-change combination, and tests cover this.

**Other changes:**
- The drive rule is now *improved SIMC*, which uses τ + θ/3 (Grimholt & Skogestad 2012) and is more robust when delay dominates.
- The τc ladder has finer rungs (1 … 12), because the feasible window between "robust enough" and "unwinds the kick fast enough" is narrow.
- The harness now reports safety (must hold) separately from coverage (a target; plants it refuses keep their gains).

**Q23 (parked steer hunting on the 8-bit encoder path).** A steer deadzone of 0.007 rad (0.4°) cuts hunting on the bench chain from 51/60 to 5/60 plants with the default gains, and from 60/60 to 0/60 with tuned gains. Parked error stays at about 0.5°. This is now set in `real.yaml`, tagged `[OPEN Q23]`.

**Results after these changes.** Offline, `--n 200` (1200 plants), judged with the worst-case parked integral:

| Loop / chain | Accepted | Unsafe accepted | Tuned response within limits | Defaults within the same limits |
|---|---|---|---|---|
| drive / ideal  | 90 % | 0 | 100 % | 26 % |
| drive / bench  | 96 % | 0 | 100 % | 6 % |
| drive / frames | 95 % | 0 | 100 % | 50 % |
| steer / ideal  | 98 % | 0 | 100 % | 84 % |
| steer / bench  | 100 % | 0 | 100 %, hunting 12/200 (defaults 24/200) | 100 % |
| steer / frames | 96 % | 0 | 100 % | 92 % |

The steer rows use the larger steer excitation: ±0.3 / ±0.5 rad, 1.5 s holds. With 0.2 / 0.35 rad the bench steer fit was marginal (R² 0.79–0.91, against the 8-bit encoder's 0.025 rad per count). With the larger moves it is 0.93–0.95.

All faults were rejected. Hindcast 1: kp 0.028 / ki 0.263, against your hand-found 0.05 / 0.3. Hindcasts 2 and 3: kp 5.5 and kp 1.8 are rejected. The tuner gives kp ≈ 1.0 at 30 fps and kp ≈ 0.4 at 10 fps. With the smaller steer excitation it refused at 10 fps; either answer is safe.

**ROS end-to-end:**
- **Mock:** all 8 joints accepted and verified, drive overshoot 0. With the tuned gains, `scripted_drive` passes both default and hold (back-and-forth 0.00°).
- **Real software path, bench**, with `apply: true` given explicitly (`real.yaml` itself defaults to `apply: false`):

| can_adapter deadband | Drive | Steer |
|---|---|---|
| 0.05 (current) | **4/4 accepted and verified on the plant** (overshoot 10 % vs predicted 4 %) | refused: fit R² 0.793 < 0.8 (the deadband lift distorts slow steer motion) |
| 0.0 | 1/4 verified; 3/4 refused (delay 80 ms → worst-case parked kick > 10 %) | **4/4 accepted and verified**, no parked hunting |
| per joint: drive 0.05, steer 0.0 | **4/4 verified** | 0.2/0.35 rad moves: refused (R² 0.798). **0.3/0.5 rad moves: 4/4 accepted and verified, twice** (R² 0.93, 0.95) |

Refused joints keep their gains, and nothing was left half-applied.

**Still open:**
- L5: Gazebo, and Unity effort mode at 10/30/60 fps.
- The hardware stages H0–H4.
- Q22: the real breakaway duty. It decides the deadband, and the bench result above shows the deadband decides which loops can be tuned.

### 10.7 Gazebo (L5, part 1), 2026-11-26

Command: `ros2 launch mobility_bringup mobility.launch.py domain:=gazebo include_sim:=true gui:=false autotune:=true`. That is the reference `rover_gazebo` (Harmonic + gz_ros2_control) on branch `apratim/new-controls`, with our `gazebo_adapter` motor model in between.

**Finding 1: on the ground, the 4 drive wheels are one plant, not four.** The first run fitted each wheel on its own and found K ≈ 2 rad/s per duty, against about 15 for the motor model. All 4 were refused. The data showed why. All four wheels turned at the same speed, while the front wheels pushed with about −0.2 duty and the rear wheels with about +0.2. The chassis couples the wheels rigidly, so one wheel's duty barely changes its own speed. The independent integrators then drift apart: the wheels *fight each other*, which costs energy on the real rover too.

Averaging the four wheels (the common mode, which is what moves the rover) gives K ≈ 15, matching the motor model. The autotuner now fits the **drive common mode** (mean duty → mean speed) and gives all 4 drive wheels one gain set (`drive_common_mode: true`, the default). It also reports the duty spread between wheels: 0.03–0.2 observed in Gazebo. Steer stays per joint.

**Finding 2: Gazebo's ros2_control also has a node called `/wheel_controller`** (an inactive controller). The autotuner's parameter change reached both nodes. Ours applied it and Gazebo's refused, and reading the wrong reply would have aborted the run. The node now confirms the change on `/mobility/controller_gains`, the gains `wheel_controller` actually runs, instead of trusting whichever service reply arrives. It warns when a duplicate name answers.

**Tuning result (run 3):**

| Joint | Model | Gains | Result |
|---|---|---|---|
| drive ×4 (common mode) | K 14.8, τ 158 ms (now includes the rover's mass), delay 0, R² 1.00 | kp 0.31, ki 2.2, kv 0.068 (+2-DOF) | accepted, **verified on all 4** (overshoot ≤ 1.7 %) |
| fl_steer | K 7.6, τ 2 ms, R² 0.99 | kp 1.44, ki 1.98, kr 0.131 | accepted, verified |
| fr/bl/br_steer | K 7.4–7.5, R² 0.99–1.00 | (ki 2.00–2.03) | **refused by the gain bound only**: ki > 4 × Gazebo's default 0.5 |

**Acceptance tests in Gazebo (`scripted_drive`):**

| Gains | Default drive | Hold |
|---|---|---|
| Gazebo defaults (`gazebo.yaml`) | **FAIL**: crab_45 steer p95 56°, drive about 730 % of tolerance; explicit 15° | not run |
| As tuned (drive ×4 + fl_steer; 3 steer joints keep defaults) | FAIL, marginal: steer p95 3.0–4.1° in 4 segments | FAIL: the default-gain steer joints hunt by 48° when crabbed |
| fl_steer's verified gains on all 4 steer joints (test only) | **PASS**, every segment (steer p95 ≤ 1.8°) | **PASS** (back-and-forth ≤ 0.02°) |

**Decision for you:** the kp/ki bound is relative to the *current* gains (0.02–4×). Its job is to catch a garbage identification. Here it blocked good gains because the Gazebo defaults are poor, while the four steer models agree within 3 % and fit with R² ≈ 0.99. The options are:
- raise `gate.bound_hi` for domains whose defaults are known to be poor;
- make the bound relative to the *consistency* of the four wheels instead of the defaults;
- keep it strict, so a human copies the gains once and the next run starts from better defaults.

**Practical notes:**
- Gazebo's server (`gz sim`) can survive a launch shutdown. A leftover server collides with the next run, because Gazebo's transport is not separated by `ROS_DOMAIN_ID`. Check with `pgrep -af "[g]z sim"`.
- `gazebo.yaml` now gives the autotuner `wait_timeout: 120` and `max_duration: 150` for spawning.

New helper tools:
- `tools/autotune_report.py`: one-screen summary of a report.
- `tools/autotune_drills.py`: the L3 fault drills (e-stop during identification, e-stop after apply, killed adapter). All pass after the apply-confirmation change.

**Watching it tune (proof of concept).** Run with the GUI:
```bash
ros2 launch mobility_bringup mobility.launch.py domain:=gazebo include_sim:=true gui:=true autotune:=true
ros2 topic echo /mobility/autotune/status        # second terminal: phases and decisions live
```
What you see, in about 40 s of sim time once the rover has spawned:
1. 2 s standing still.
2. About 9 s driving forward and back in ±1, ±2, ±3 rad/s steps (net ≈ 0 m).
3. About 12 s of the four wheels steering in place to ±0.3 rad and ±0.5 rad at two speeds.
4. A short pause for the fit.
5. The verification moves (one speed ramp, one steer move).
6. Shutdown.

The report, YAML and raw logs land in `~/.ros/mobility_autotune/`.

## 11. The new workflow (what changes at startup)

### 11.1 Before
1. Hand-tune gains per domain, and write them into `config/<domain>.yaml`.
2. Start `mobility.launch.py` and drive.
3. When something oscillates, retune by hand: that happened with Unity's frame delay and with the real 20 Hz path.

### 11.2 Now: tune first, then drive
```
          ┌──────────── autotune run (one launch, ~30-40 s of motion) ────────────┐
 power on │ wait: feedback fresh + controller running (arm on the real rover)     │
 + arm  ─▶│ precheck 2 s still ─▶ drive ID ─▶ steer ID ─▶ fit + gate (bg thread)  │
          │ ─▶ apply (live, bumpless) ─▶ verify moves ─▶ keep  │  or roll back    │
          │ writes ~/.ros/mobility_autotune/autotune_<domain>_<stamp>.{json,yaml,npz}
          └────────────────────────────────────────────┬──────────────────────────┘
                                                       ▼
   review:  python3 tools/autotune_report.py   (accept/reject per joint, why, model)
                                                       ▼
   drive:   ros2 launch mobility_bringup mobility.launch.py domain:=<d> \
                extra_params:=~/.ros/mobility_autotune/autotune_<d>_<stamp>.yaml
            (or copy the per-joint block into config/<d>.yaml to make it the default)
```

**What is different from before:**
- **There is an extra launch at startup** (`autotune:=true`), run *instead of* the driving stack. It owns the setpoints while it runs: no teleop, no Nav2, no `swerve_kinematics`. When it exits, the launch shuts down.
- **The rover needs space.** Drive identification rolls it back and forth by up to about 0.5 m per leg with zero net displacement (the real rover uses smaller ramps). The steering moves to ±0.5 rad in place.
- **Gains can change while the stack runs.** `wheel_controller` accepts gain parameters live and publishes the gains it uses on `/mobility/controller_gains`. A tuned YAML is just per-joint overrides (`fl_drive: {kp, ki, kd, kv, ks, kr, ref_delay, ref_tau}`).
- **The PID has the opt-in 2-DOF reference** (`ref_delay`, `ref_tau`). Tuned gains use it; gains written by hand without it behave exactly as before. Unity's `MobilityPid.cs` matches it.
- **Anything the tuner refuses keeps its current gains.** A partly accepted run is normal; the report says why each joint was refused.

### 11.3 On the real rover: staged bring-up
| Stage | How | What you get |
|---|---|---|
| H0 | `can_adapter backend: dryrun`, `autotune:=true` | The state machine and logs; nothing moves |
| H1 | Wheels off the ground, `apply: false` (the `real.yaml` default) | Measured delay, gain and friction per wheel (Q22 deadband, Q16/Q20 delay), a candidate YAML, raw logs. Stand gains are **not** for driving |
| H2 | On the stand, `apply: true` | The verify-and-rollback path exercised on real motors |
| H3 | Flat ground, a 2 m clear box, deadman held | The first real tune; then `scripted_drive` default + hold with the YAML |
| H4 | Slope, loose terrain | Compare the models with flat ground; decides whether gain scheduling is needed |

**After bring-up**, the routine is: power on → `autotune:=true` (about 40 s) → glance at the report → drive with the YAML. When the terrain or payload changes, run it again.

Not built yet: a single launch that tunes and then hands over to driving. It needs `swerve_kinematics` to start after the tuner exits. Tune once per session or per terrain until then.

### 11.4 Where each domain stands
| Domain | Tuner status |
|---|---|
| mock | All 8 tuned and verified; demo + hold PASS |
| real (bench, `fake_wheels`) | Drive 4/4 and steer 4/4 verified with per-joint deadband (drive 0.05, steer 0) and the larger steer moves |
| gazebo | **All 8 tuned and verified automatically** (§10.8); with those gains, demo PASS and hold PASS (one intermittent crab failure in 4 hold runs with one gain set) |
| unity setpoint (default) | Not tunable yet: Unity computes the duty, so ROS cannot log it (needs a bridge addition, your call) |
| unity effort | Ran at 60/30/10 fps (§10.9): nothing unsafe left applied; drive delay measured correctly, but the tuned drive gains oscillated and were rolled back; steer refused. Not a deployment mode |


### 10.8 Gazebo, continued: what is tuned how, the bound decision, and the visual run

**How the 8 loops are tuned (no wheel is tuned on its own):**
- **Drive.** All 4 wheels get the same speed steps at the same time, with the steering held straight. One model is fitted to the *mean* duty against the *mean* wheel speed, so the rover body, its mass and the coupling between the wheels are all inside that model. All 4 drive wheels get the same gains.
- **Steer.** All 4 steer joints move at the same time while the rover stands still. Each gets its own model and gains, because each steer joint (motor, gearbox, tyre scrub) is its own plant. The four models are cross-checked against each other.
- **Verification.** The common gains are tested by one move commanded to all wheels together, and each wheel's response is judged. "Overshoot ≤ 1.7 %" means all 4 wheels stayed within 1.7 % on that shared move.

**Bound decision (taken 2026-11-26): the gain bound is checked against the wheels' consistency.** The strict rule stays (kp, ki within 0.02–4× the current gains). A joint refused *only* by that upper limit gets a second chance with the limit at `bound_hi_consistent` (10×), but only if:
- its model passes the cross-wheel consistency check (K, τ and delay within 30 % of the other wheels' median), and
- its fit has R² ≥ `r2_consistent` (0.95).

Reason: the bound is there to catch a bad identification, and a bad identification rarely agrees with three other wheels. Poor defaults, such as Gazebo's steer ki 0.5, should not block good gains. The drive common mode has a single model, so it stays on the strict bound. Code: `pipeline.only_upper_bound_failed` and `pipeline.relaxed`; the second pass is in `autotune_node.run_fits`; settings `gate.bound_hi_consistent`, `gate.r2_consistent`; unit tests in `test_tuning.py`.

**Results, all gains found by the tuner with no hand edits:**

| Run | Tuned and verified | Default drive | Hold |
|---|---|---|---|
| Visual run (`gui:=true`) | 8/8 (strict bound was enough: with GUI load the steer lag fitted 7 ms, giving ki ≈ 1.4) | **PASS** | 3 of 4 runs PASS; 1 run FAIL in crab (the rover suddenly yawed at 0.56 rad/s mid-crab, then steer swung 134°) |
| Headless, relaxed bound | 8/8 (3 steer joints via the relaxed bound, ki ≈ 4.0; fl_steer strict, ki 1.98) | **PASS** (steer p95 ≤ 1.5°, against 56° with the Gazebo defaults) | **PASS** (back-and-forth ≤ 0.02°) |

The intermittent crab failure did not repeat in 3 further runs with the same gains, and the stiffer gain set passed it twice. Gazebo contact is not perfectly repeatable from run to run. If it shows up again, the next step is to record the crab segment and see which wheel yaws the rover first.

Each run also differs a little: drive K 14.8–15.6, steer lag 2–7 ms depending on simulator load. So the tuned gains vary within the verified-safe range. That is expected and is one reason the gate checks margins instead of exact values.


### 10.9 Unity effort mode (L5, part 2), 2026-11-26

**What effort mode is, and why we tested it.** In effort mode the PID runs on the ROS side and its duty reaches Unity over ROS-TCP, once per rendered frame. That puts the frame time *inside* the loop (about 17 / 33 / 100 ms at 60 / 30 / 10 fps). It is the mode that is not stable with Unity's gains, which is why Unity defaults to setpoint mode (the PID runs inside Unity's physics). We did not test it to drive with it. We tested it as a plant with a large, adjustable delay, the closest sim analogue of the real 20 Hz CAN + EKF path, to check that the tuner measures the delay and never leaves unsafe gains behind.

**Setup:**
- `unity/Tools/MobilityBridgeTest/run_bridge_test.sh`, copied to a scratch wrapper with `autotune:=true unity_control:=effort` (the shipped script is unchanged), headless, `FPS=60/30/10`.
- Starting steer gains kp 0.5 / ki 0.2. Unity's setpoint-mode kp 5.5 oscillates in effort mode, and the tuner identifies *through* the running loop, so it needs a stable loop to start from.

**Results:**

| fps | Drive (common mode) | Steer | Left applied |
|---|---|---|---|
| 60 | K 13.3, τ 138 ms, **delay 30 ms**, R² 0.98. Passed the gate; on the plant it **oscillated** (25–29 sign changes, 35–86 % overshoot) → **rolled back** | refused: fits invalid (K < 0, R² down to −0.9) | none |
| 30 | K 12.3, τ 100 ms, **delay 60 ms**, R² 0.96. Passed the gate; **oscillated** on the plant → **rolled back** | refused (R², consistency) | none |
| 10 | K 11.9, τ 117 ms, **delay 130 ms**, R² 0.98. **Refused by the gate** (predicted overshoot 39 %) | refused (R², consistency) | none |

**What this shows:**
1. **The delay is measured correctly.** The identified drive delay follows the frame time (30 → 60 → 130 ms as fps drops). This is the quantity that limits the gains.
2. **Safety held.** The gate refused where no safe gains exist (10 fps). Where the model missed the instability (60 and 30 fps), the **verification step on the plant caught it and rolled back**. No run left a gain changed.
3. **A gap in the model-based gate.** Unity's frame timing jitters (variable frame time plus TCP), while the model and the perturbed check assume one fixed delay. The harness's "frames" chain uses perfectly periodic frames, which is why it did not show this. *For the real rover this means:*
   - CAN/EKF timing jitter could do the same, so the verification step is essential and must stay on;
   - a future improvement is to measure the delay *spread* during identification and add it to the perturbed check.
4. **Steer cannot be identified in effort mode with gentle gains.** Unity's wheel hulls scrub about 20 N·m when steering, about 0.14 duty of Coulomb friction (7× the mock). At kp 0.5 the wheels stall short of target (about ±0.25 rad against setpoints of ±0.3/±0.5) and move in stick-slip, which a linear model cannot fit. This is the catch-22 of effort mode: Unity's steering needs stiff gains to beat the scrub (kp 5.5 in setpoint mode), and the frame delay makes stiff gains oscillate. The tuner refused, which is the right answer.

**Conclusion.** Effort mode stays a test rig, as expected. To tune Unity for real use, the tuner would have to identify in **setpoint mode**. That needs Unity to publish the duty its PID applies to ROS, a small addition to `MobilityBridge.cs` (your call: Unity code). Everything else (2-DOF, the gains message, parity) is already in place for it.

## 12. Loop delay on the real rover: budget, limits, questions for the elec team

### 12.1 Why delay matters, and what the real limit is
Delay limits how *stiff* (high-kp) a loop can safely be. Friction decides how stiff it *must* be. A stopped steer wheel only moves once the controller outputs more than the friction duty, and with P control that happens at an error of friction ÷ kp. The steer loop starts to oscillate at about kp ≈ π / (2 · K · delay), with K ≈ 7 rad/s per duty. Allowing a margin and solving for the delay gives a rough guide (pessimistic: P alone breaks the friction; the integral and a friction feedforward both relax it):

| Steer friction (duty) | Delay affordable to hold within 1° | Within 3° |
|---|---|---|
| 0.02 (bench motor model) | ~80 ms | ~240 ms |
| 0.05 | ~30 ms | ~95 ms |
| 0.14 (Unity's wheel scrub) | ~11 ms | ~34 ms |

So there is no single maximum delay: it depends on the real friction. One identify-only run on the stand (H1) measures both the delay and the friction for every joint. Drive is less sensitive: its feedforward (kv, ks) carries most of the effort, and it tuned and verified fine on the bench with about 70 ms.

### 12.2 Expected delay along the rover chain (estimates, to be measured)
Feedback (rows 1–6), then the command (rows 7–10):

| # | Stage | Expected | Notes |
|---|---|---|---|
| 1 | MCU samples the encoders (mag, quad, IMU, drive counter) | 1–10 ms | MCU loop rate |
| 2 | MCU → CAN frame, 500 kbit/s | 1–5 ms | frame period, bus load |
| 3 | USB-CAN adapter → PC → `can_controller` | 1–3 ms | |
| 4 | **`mobility_can` re-publishes the latest values on a fixed 20 Hz timer, no timestamp** | **0–50 ms, ~25 average, plus jitter** | **The largest item.** It also hides a dead MCU (Q20) |
| 5 | ROS hop → `can_adapter` | ~1 ms | |
| 6 | `can_adapter` EKF on its 100 Hz timer (steer) | 0–10 ms | |
| 6b | Drive speed over the 0.1 s tick window | ~50 ms lag | drive only; ours; shrinks with faster data |
| 7 | `wheel_controller` 100 Hz loop | 0–10 ms | |
| 8 | `can_adapter` → `/drive_command` on its 100 Hz timer | 0–10 ms | |
| 9 | `mobility_can` → CAN → MCU | 1–5 ms | is the duty applied on receipt or on the next MCU loop? |
| 10 | SmartElex 30D and motor electrical response | ~1 ms | |

**Estimated totals:** steer about 40–90 ms, drive about 70–130 ms, with 0–50 ms of jitter from row 4.

Measured on the bench (`fake_wheels`): steer 10–30 ms, drive 70–80 ms. The bench leaves out rows 1–3 and 9, and the EKF's prediction step hides part of the steer delay.

Unity showed that **jitter is worse than a fixed delay**: gains that were safe on a fixed-delay model still oscillated (§10.9).

### 12.3 Questions for the elec team
1. How often does the MCU sample each encoder (mag, quad, IMU, drive counter), and how often does it send `motor_data` / `sensor_data`?
2. Can `mobility_can` publish each message **when it is received**, instead of re-publishing on a 20 Hz timer? Can it add a **timestamp**: an MCU tick or sequence number, or at least the receive time? This alone could remove about 25–50 ms and most of the jitter.
3. Does the MCU apply a new duty as soon as the CAN frame arrives, or on its next loop? What is the loop period?
4. Which CAN adapter, which bitrate, and what is the bus load with 100 Hz commands?
5. What is the steering encoder resolution, in quad counts per steering revolution (Q19)?
6. Could the STM32 run the **steer position loop locally**? That needs:
   - the encoders and IMU read on the MCU;
   - a loop of about 1 kHz, with CPU headroom;
   - a CAN message carrying angle setpoints and gains;
   - the MCU reporting back the duty it applies (the autotuner needs that, exactly as for Unity's setpoint mode).

### 12.4 If delay × friction turns out too high (in order of cost)
1. **Faster, timestamped feedback** (question 2). Cheapest; may be enough on its own.
2. **Steer friction feedforward on the PC side.** Beat the friction with a measured push, not with stiffness; the tuner already measures the friction. A small PID change (and its C# port).
3. **Delay compensation (predictor).** With timestamps, predict the current state from the stamped measurement plus the duty applied since then. A bigger change.
4. **Steer inner loop on the STM32** (question 6). The loop delay drops to about 1 ms; the PC sends angle setpoints. This is the rover's equivalent of Unity's setpoint mode, which is what fixed Unity.

In every case the tuner stays useful: it measures the plant, finds the best safe gains, or refuses. If no safe and good gains exist, that is a property of the plant and the loop placement, not of the tuning.

## 13. Unity: plan for setpoint mode and for an effort-mode rehearsal of the rover fixes

### 13.1 What Unity sends today (`MobilityBridge.cs`)
- `/unity/joint_states` and, in setpoint mode, `/unity/controller_state`. The latter carries the **applied duty u** (effort field) and the setpoint used, in the same physics step, at `jointStateRate`.
- Both have **zero header stamps** (`new HeaderMsg()`). ROS-TCP delivers them once per rendered frame, in bursts, so ROS only knows when a batch arrived, not when each sample was taken. That is the same problem as the rover's `mobility_can` (§12.2, row 4), and likely part of the effort-mode jitter in §10.9.

### 13.2 Setpoint mode (the default): making it tunable
| # | Change | Side |
|---|---|---|
| 1 | Stamp both topics with physics time (`Time.fixedTimeAsDouble`) | Unity, `MobilityBridge.cs` (your call), ~5 lines |
| 2 | autotune: read u from `/unity/controller_state`, select samples by arrival time but place them on the timeline by their stamps | ROS |
| 3 | Launch: allow `autotune:=true` with `unity_control:=setpoint` | ROS |
| 4 | Gains reach Unity through `controller_config`. `wheel_controller` already re-publishes it on every gain change, and `MobilityPid.cs` already has the 2-DOF fields (parity 0) | done |
| 5 | Check how Unity applies a new config mid-run (does it rebuild the controller and reset the integrators?); apply while parked | check |

The excitation setpoints still reach Unity once per frame. That delay is *outside* the loop (it only shifts the reference), so identification through Unity's internal loop sees the true, low-delay plant. This mode checks the tuner on the configuration Unity really uses.

### 13.3 Effort mode: rehearsing the rover's mitigations
Effort mode is the closest sim analogue of the rover: the PID is on the "PC", feedback is delayed and jittery, and steering has heavy friction (scrub ≈ 0.14 duty, worse than the rover is likely to be). Each rover fix from §12.4 has a Unity test:

| Rover fix | Unity test | Expected effect (not certain) |
|---|---|---|
| Timestamped feedback (Q2) | Unity stamps joint_states (13.2 #1); the adapter and tuner use the stamps | Correct timeline for identification (fits should improve); jitter becomes *measurable*. On its own it does not remove the transport delay |
| Faster feedback | Higher fps (already run: 60/30/10 → delay 30/60/130 ms) | Less delay; but 60 fps still oscillated through jitter, so not enough alone |
| Friction feedforward | New steer term (a push of about the identified friction in the direction of the required motion, smoothed near zero), PID side, so it runs in effort mode as is | The steer moves without stiff kp: identifiable and holdable at 60/30 fps; 10 fps uncertain. Risk: chatter if over-compensated (use ~80 % of the identified friction) |
| Jitter-aware gate | Measure the delay spread during identification; add it to the perturbed check | The gate refuses what verification caught at 60/30 fps, before applying |
| Delay compensation (predictor) | Uses the stamps: predict the current state from the stamped sample plus u since then | The largest gain from the delay side; the largest change |

**Shared prerequisite:** Unity stamping (13.2 #1) is needed both for setpoint-mode tuning and for the timestamp and predictor tests.

### 13.4 Done so far (2026-11-26): stamps and setpoint-mode tuning

**Unity side (`MobilityBridge.cs`, approved).** `/unity/joint_states` and `/unity/controller_state` are now stamped with the physics time of the step (`Time.fixedTimeAsDouble`, `frame_id: unity_physics`). Both messages of one step carry the same stamp. The change is copied into the repo's `unity/` copy.

**ROS side:**
- **The tuner takes its input topics as parameters** (`u_topic`, `y_topic`). The launch sets them for `unity_control:=setpoint` (u from `/unity/controller_state`, y from `/unity/joint_states`), and `autotune:=true` is now allowed in setpoint mode.
- **Foreign clocks.** A stamp more than 5 s from ROS time is treated as another clock. The tuner keeps the smallest arrival − stamp offset and uses it to cut its data windows; the raw `.npz` logs store `clock_offset` and `foreign`.
- **Baseline before applying** (`verify_baseline: true`). The verification move first runs with the *current* gains. New gains that miss the absolute limits still pass if they are no worse than the old ones on the same move: IAE ≤ 1.15×; overshoot, steady error and parked jitter ≤ 1.2×. Reason: in Unity the drive wheels ripple on their faceted collision hulls with *any* gains (the baseline with Unity's own gains: 29–40 sign changes, 37–57 % overshoot), which failed every absolute check. Real terrain will do the same.
- **Fault drills.** `tools/autotune_drills.py` now fires the after-apply e-stop when the log shows the apply, not at a fixed time; the baseline phase had moved the apply later. All 3 drills pass, the after-apply one with a real rollback.

**Unity setpoint mode, 10 fps (the editor's rate), headless:**

| | Result |
|---|---|
| Delay | Drive **0 ms**, steer 0–10 ms. Correct: the loop runs inside physics (effort mode at 10 fps: 130 ms) |
| Drive (common mode) | K 13.9, τ 123 ms, R² 0.99. 3 wheels no worse than baseline, fl_drive worse (IAE about 1.2×) → drive rolled back as a set |
| Steer | fr/bl/br **accepted and verified** (kp 1.35–1.6, ki 2.8–3.6; Unity's hand gains kp 5.5, ki 1.0). fl_steer refused (R² 0.77) |
| Default demo, tuned steer | **FAIL** in one segment: `explicit_zero` 4.1° (limit 3°); all other segments pass |
| Default demo, Unity's own gains | **PASS** |

**Finding: the tuner under-stiffens high-friction steering.** Unity's scrub is about 0.14 duty. A wheel stalls short of target by roughly friction ÷ kp: about 5° at kp 1.5, about 1.5° at kp 5.5. The gate's worst-case parked-integral check treats a friction-sized integral kick as a disturbance, so *more* friction makes it choose *gentler* gains, while friction itself needs *stiffer* ones. The verification move (0.3 rad at 1 rad/s) is too small to show the stall; the demo's large sweep back to straight shows it. The next step, **steer friction feedforward** (§13.3), targets exactly this: the measured friction is pushed through directly, so the gains no longer have to fight it. It will be tested in Unity setpoint mode (this demo) and in effort mode.

**Bug in the existing test script (not changed):** `unity/Tools/MobilityBridgeTest/run_bridge_test.sh`, run from the repo copy, sees the repo's `unity/Assets` (which holds only the two bridge scripts) and builds from it. The build then fails (no `RoverDriveController`). Run it from `~/ROS_unity/unity/Tools/...`, or from a copy outside the repo.

### 13.5 Steer friction feedforward and the stiffness-first ladder (2026-11-26)

**What was built:**
- **`PIDGains.kf`, `kf_band`** in `pid.py` and `MobilityPid.cs` (parity 0, now including `kf`). The controller adds F = kf · sign(e) while |e| > kf_band, otherwise 0. `kf = 0` is exactly the classic PID. `set_gains` is bumpless with it.
- **The tuner** sets kf = `kf_frac` (0.7) × the identified friction for steer joints with friction > 0.01 duty (`gate.friction_ff`).
- **A third integral rung, "slower"** (4× SIMC's Ti for steer), and a **configurable search order**. Steer uses `ladder: tc_first`: at each stiffness every integral strength is tried before softening P, giving a stiff P with a weak I. Drive keeps `ti_first` (strong integral for disturbance rejection).

**Why the order matters:** an offline replay of the Unity setpoint data showed that stiffer steer candidates (kp 3–4) were refused for their very strong SIMC integral (ki 13–24: the ki bound and the perturbed Ms), not for overshoot. With `tc_first` the replay picks **kp 3.0–3.2, ki 3.3–3.6, kf ≈ 0.1**, about twice the earlier stiffness. Unity's hand gains have the same shape (kp 5.5, ki 1.0).

**Safety finding: friction feedforward with delay can sustain a limit cycle.** The argument "kf < friction, so the push cannot move a joint" holds for a *parked* joint only. While the joint moves, the push flips with the error sign, late by the loop delay, and with high gain that sustains an oscillation (relay plus delay). In the harness bench chain (20 Hz, EKF), 3 of 200 high-friction steer plants (Coulomb ≈ 8.5 N·m, about 3× nominal) went unstable at 2× gain with kf on, and stayed stable with kf off.
- A wider band (0.02 rad) did not help.
- A simulated 2×-gain check on the identified model did not catch it either: the model hides the EKF's lag. It only cost drive coverage, so it is off (`nonlinear_gain_margin: 0`).
- Each change on its own (kf, or `tc_first`) was safe.

**So:** `friction_ff` is **off by default** and **on in `unity.yaml` only**, where setpoint mode has about 0 loop delay. With that default the full 1200-plant batch is back to **0 unsafe acceptances** (steer coverage 96–100 %, drive 90–96 %). For the rover it stays off until stand data (H1) shows the steer friction needs it. If it does, the next options are an inner loop on the MCU (§12.4, option 4) or a limit-cycle-safe friction compensator.

**Unity setpoint run with these settings (10 fps):** the steer fits came in at R² 0.70–0.79, against 0.77–0.89 in the previous identical run, so all 4 were refused at the fit check before the friction push could be tried. Drive was rolled back on the baseline comparison as before. Unity's stick-slip scrub makes the steer fit quality vary from run to run, right at the `r2_min: 0.8` threshold.

**Open decision:** a domain-specific `r2_min` for Unity steer (for example 0.65). The verification on the plant, the baseline comparison and the rollback stay as the backstop. Alternatively, improve the identification under stick-slip (larger or slower steer moves) before touching the threshold.

### 13.6 Decision A and the result (2026-11-26)

**Decision:** `unity.yaml` sets `autotune.steer.r2_min: 0.65` for Unity only. Unity's steering moves in stick-slip against its scrub, which a linear model never fits well. The verification on the plant, the baseline comparison and the rollback remain the safety net. Other domains keep 0.8.

**Why Unity setpoint mode matters even though the friction push is off for the rover.** The push is only risky with loop delay. Unity setpoint mode (PID inside physics, about 0 delay) is a stand-in for the rover's fallback, the steer inner loop on the STM32 (§12.4, option 4), where the push would be usable again. Unity effort mode is the stand-in for the current PC-side loop, and there the push stays off. What transfers to the rover in every case is the tuner itself (identification, gate, baseline comparison, rollback). The friction push transfers only if the steer loop moves to the MCU.

**Run (setpoint mode, 10 fps):**
- **Steer:** `fr_steer` accepted and verified (kp 3.44, ki 3.52, kf 0.116); `br_steer` accepted and verified (kp 2.38, ki 2.29, kf 0.116). `fl_steer` and `bl_steer` were refused by the cross-wheel consistency check on the lag τ (30 ms and 8 ms against a median of 15 ms).
- **Drive:** 2 wheels no worse than baseline, 2 worse → rolled back as a set.
- **Default demo with these gains: PASS.** `explicit_zero`, the segment that failed before, went from **4.1° (kp ≈ 1.5, no push) to 2.17°**. Unity's hand gains give 2.36°.

**Open points:**
- **Consistency check on τ for steer.** τ is 8–30 ms here, i.e. 1–3 samples, which the fit can barely resolve, so its spread is noise rather than a hardware difference. Exempting τ from the steer consistency check when τ < 3·Ts would accept the remaining two joints.
- **Drive in Unity** is rolled back every time on the baseline comparison: the faceted-hull ripple makes single moves noisy.

### 12.5 Elec team answers (2026-11-27) and what they change

| # | Question | Answer | Consequence |
|---|---|---|---|
| 1 | MCU sampling and send rates | *not answered yet* | still open (below) |
| 2 | Publish on receive + timestamp | *not answered yet* | still open, and now **the main fix** (see 6) |
| 3 | When the MCU applies a new duty | Polls for the PWM, applies it on the next clock cycle, within **microseconds** | Row 9 of §12.2 (command → MCU → PWM): negligible delay |
| 4 | CAN adapter, bitrate, load | **MCP2515**, **500 kbit/s**, "2 msgs per clock cycle" | One frame is about 0.25 ms on the bus. Which cycle is meant still needs clarifying |
| 5 | Steer encoder resolution | **12 bit per 360°** (4096 counts, 0.088°/count) | 16× finer than the 8 bit (1.4°) in `real.yaml` (taken from the elec code, which treats `explicit_mag` as 0–255). **If the full 12 bits reach ROS**, the parked hunting (Q23) mostly goes away and the steer deadzone can go back down. Unconfirmed, so no config is changed yet |
| 6 | Steer loop on the STM32? | **No: it has to run on the RPi 5** | Option 4 of §12.4 (MCU inner loop) is ruled out. For the rover, faster, timestamped feedback plus delay compensation (predictor) on the RPi becomes the main route. Unity **effort** mode (the PC-side loop) is now the relevant rehearsal. Unity setpoint mode stays useful for Unity itself, but no longer stands in for a rover setup. The steer friction feedforward stays **off** for the rover (it needs a near-zero-delay loop) |

**Follow-up questions:**
1. *(open)* How often does the MCU sample each sensor (mag, quad, IMU, drive counter)? How often does it send `motor_data` / `sensor_data`?
2. *(open, most important)* Can `mobility_can` publish each message when it arrives, with a timestamp (MCU tick or sequence number, or at least the receive time)? **New:** can the MCU echo the duty it actually applied in its feedback frame? That lets the tuner identify the plant cleanly and measure the link delay and jitter sample by sample; it is the input a predictor needs.
3. "2 msgs per clock cycle": which cycle (the MCU loop, or our 100 Hz commands)? Which two messages, and how many frames per second in total?
4. Is the MCP2515 on the RPi 5 over SPI (SocketCAN `can0`)? Interrupt-driven or polled? Any dropped frames, RX overflows or rising bus-error counters? (It has only two RX buffers, so bursts can be lost.)
5. Is the 12-bit encoder the magnetic one, the quadrature one, or both? Is the full 12-bit value sent over CAN, or reduced to 0–255? What does `explicit_imu` measure, in which unit? (The rest of Q19.)
6. What else runs on the RPi 5 (Nav2, ZED, SLAM)? Is it a PREEMPT_RT kernel? Can the mobility nodes get CPU priority or pinning? With the loop on the RPi, Linux scheduling jitter is part of the loop delay.
7. *(older, still open)* PWM full scale, 127 or 255 (Q18); which message set is current, `MobilityData` or `EncoderData`, and the wheel order (Q17); the heartbeat `statuscheck` (Q20).

### 13.7 Effort mode with stamps + applied-duty echo: measuring the link (2026-11-27)

**What it is.** In Unity effort mode (PID on the ROS side, the frame link inside the loop: the same layout as the rover), `MobilityBridge.cs` now also publishes `/unity/controller_state` in **effort** mode. It carries the duty Unity **applied** in each physics step, stamped with physics time like the joint states (Unity change approved). The tuner can take u from that echo and y from Unity's stamped joint states (`u_topic`, `y_topic`). It then also logs what ROS sent (`/mobility/effort_cmd`) and what the controller saw (`/mobility/joint_states`), plus every message's arrival time against its stamp.

`tools/autotune_link.py <run>.npz` fits both views:
- **plant**: applied u → stamped y, on Unity's clock. This is the plant without the link.
- **end to end**: sent u → seen y, on the ROS clock. This is what the controller lives with.

The difference is the **link**. Arrival − stamp gives the **feedback jitter**.

The run is **identify-only** (`apply: false`). The Unity-clock model alone omits the link delay, so tuning gains from it for effort mode would be unsafe. The gate does not use it yet.

**Results, drive common mode, headless:**

| fps | Plant (Unity clock) | End to end (ROS clock) | Link (round trip) | Feedback lateness beyond the fastest message |
|---|---|---|---|---|
| 30 | delay 0 ms, τ 55 ms, K 8.6, R² 0.95 | delay 50 ms, τ 132 ms, K 13.1, R² 0.97 | **+50 ms delay, +77 ms lag** | median 15, p95 26, max 140 ms; 44 % of messages in bursts (< 2 ms apart) |
| 10 | delay 0 ms, τ 107 ms, K 11.6, R² 0.98 | delay 130 ms, τ 148 ms, K 14.9, R² 0.99 | **+130 ms delay, +41 ms lag** | median 42, p95 85, max 140 ms; 70 % in bursts |

**What this establishes:**
1. **The split works.** With stamps and the applied-duty echo, the plant comes out with **0 ms delay** (correct: the plant itself has none), while the end-to-end view carries the full link. The link can be measured; it no longer has to be guessed.
2. **The delay and the jitter are measured.** At 10 fps the link adds about 130 ms of delay, and individual samples arrive up to 85 ms (p95) later than the fastest one, mostly in bursts. This is the jitter that the fixed-delay gate could not see (§10.9).
3. **The same tool works on the rover** as soon as the elec side provides a timestamp on the encoder data and an echo of the applied duty (§12.5, question 2). It then gives the rover's real link delay and jitter.

**Not explained yet:** the plant gain K differs between the two fits (8.6 against 13.1 at 30 fps, 11.6 against 14.9 at 10 fps), though it should be the same plant. Possible causes: Unity applying only the latest command per frame, so the applied and sent series differ in content, not just in time; or the drive ripple. **The delay split is the robust result; the K difference needs a look before the plant model is used for tuning.**

**Steer:** the fits stay poor on *both* clocks (R² 0.4–0.7, some with negative K). The stick-slip against Unity's scrub with the gentle starting gains is a data-quality problem that timestamps do not fix. At 10 fps the steer identification was **aborted by the tracking-error guard** (0.42 rad > 0.4 for 0.5 s): with the gentle gains and 130 ms of link, the steering could not follow. The guard was correct.

**Next steps on this path:**
- **Jitter-aware gate:** in the perturbed robustness check, add the measured p95 lateness to the delay instead of a fixed +1 hold. That should make the gate refuse what verification caught at 60/30 fps (§10.9).
- **Predictor:** with the stamps and the echo, predict the current state from the stamped sample plus the applied duty since then.
- **Resolve the K difference** above.

### 13.8 Jitter-aware gate (2026-11-27)

**What was built:**
- **Gate:** `TuneConfig.jitter` (s). The perturbed robustness check adds `ceil(jitter / Ts)` samples of delay **on top of** the model-uncertainty margin (they have different sources, so they add). With `jitter = 0` (the default, nothing measured) behaviour is unchanged. The full harness batch still passes safety.
- **Node:** an optional `jitter_topic`, a stamped feedback topic (Unity: `/unity/joint_states`; rover: the stamped encoder data, once the elec side has it). During identification, each message's arrival − stamp, minus the smallest, gives its lateness. The **p95** goes into the gate. It is logged and reported as `feedback_jitter_p95_s`. The tuner keeps fitting on the ROS-side signals, which include the link delay, so the model stays honest.
- **Bug fixed:** the relative "no worse than before" check compared parked jitter for drive too; it now applies to steer only.
- **Unit tests:** jitter raises the perturbed delay and refuses gains that pass without it; zero jitter changes nothing.

**Unity effort mode, 30 fps, drive only** (steer identification is aborted by the tracking guard in effort mode: stick-slip, §13.7):

| | Unity's own drive gains (baseline) | Tuned with the jitter-aware gate |
|---|---|---|
| Model / gate | — | K 11.9–12.8, τ 111 ms, delay 60 ms; **jitter p95 28 ms** → perturbed check +60 ms → gentler gains (τc ratio 3) |
| Verification move, overshoot | 74–106 % | 37–69 % |
| Sign changes | 20–29 | 18–28 |
| IAE | 0.53–0.59 | 0.60–0.67 (two wheels 1.17–1.19× the baseline, two within 1.15×) |
| Outcome | — | 2 wheels "no worse", 2 slightly worse → **drive rolled back** |

**What this establishes:**
1. The jitter is measured and used as designed: the gate became more conservative by exactly the measured amount.
2. **In effort mode the "oscillation" is not caused by the gains.** Unity's own gains show it as well, worse. It is the link (about 70–80 ms round trip at 30 fps, bursty) plus the wheel-speed ripple from the faceted hulls (about ±0.4 rad/s on a 1.5 rad/s move). Peak-based metrics (overshoot, sign changes) mostly measure that ripple; IAE is the meaningful comparison.
3. **No choice of gains removes it.** Gentler gains halve the overshoot but are a little slower (IAE +10–19 %). Fixing effort mode needs the **predictor** (delay compensation from the stamps and the applied-duty echo), not other gains. For the rover: if its link turns out as delayed and bursty as Unity's at 30 fps, expect the same, and the predictor and/or faster feedback from `mobility_can` (§12.5, question 2) are the levers.

**Next:** the predictor, then repeat this test. Separately, `verify_amp` for drive could use a smoothed (filtered) speed so the overshoot metric does not count ripple peaks.

### 13.9 Smith predictor for drive (2026-11-27)

**What was built:**
- **`PIDGains.sp_K`, `sp_tau`, `sp_delay`** in `pid.py` and `MobilityPid.cs` (parity 0, including predictor joints with and without 2-DOF). The PID acts on y_fb = y + y0[k] − y0[k−n], where y0 is a delay-free first-order model driven by the duty computed. `sp_K = 0` is exactly the classic PID. Switching it on, off or changing it is bumpless. It is for velocity loops (drive) only: a plain Smith predictor does not reject constant loads on an integrating (steer) loop.
- **Gate:** the loop analysis includes the predictor, C_sp = C / (1 + C·Gm·(1 − z⁻ⁿ)). The perturbed check runs a true plant with more delay (model margin plus measured jitter) and more gain against the predictor's nominal model, i.e. exactly the mismatch jitter causes. Analysis and simulation agree.
- **Tuner** (`gate.predictor`, **off by default**): for drive it designs the PI for the delay-free plant and sets `sp_*` from the identified K, τ and delay.
- **Unit tests** (78 in total, all pass).

**Where it helps (pure delay, model correct):**
- Gains designed for *no* delay go unstable on a 100 ms plant without the predictor (397 % overshoot) and are clean with it. That also holds with the predictor's delay 30 ms off either way, and with its gain 30 % high.
- **Load rejection** (a 0.1 duty load step at 1.5 rad/s): it recovers within 0.05 rad/s after **0.44 s** instead of 0.74 s, with IAE −36 %. The peak drop is about the same; the delay itself is still there.
- **Tracking:** no better than today's delay-aware PI with the 2-DOF reference (IAE 0.37 against 0.35). The 2-DOF feedforward already handles tracking.

**Where it fails (sample-and-hold links, jitter):**

| Offline batch (drive) | Accepted, predictor off | Accepted, predictor on | Unsafe accepted (true GM < 2) |
|---|---|---|---|
| ideal (pure delay) | 90 % | 60 % | 0 |
| bench (20 Hz, EKF) | 96 % | **9 %** | 0 |
| frames (Unity-like) | 95 % | 44 % | **5** |

- **Unity effort mode, 30 fps** (jitter measured, p95 32 ms): the gate **refused every predictor design** (Ms on the perturbed model 3.6, limit 2.0). Correct.
- **Why:** the predictor's internal model (a smooth lag plus a fixed delay) does not match a link that holds values per frame and delivers in bursts. A Smith predictor is known to be sensitive to exactly that, and on the held "frames" chain the linear gate could not fully certify it (5 unsafe acceptances, all fine at 1× but without margin at 2×).

**Conclusions:**
1. **The predictor stays off by default** and is not recommended for sample-and-hold or bursty links. The code stays for when the link is close to a pure delay.
2. **For the rover:** a predictor only pays off once the feedback link is close to a pure delay with small jitter. That needs `mobility_can` to publish each message when it arrives, with timestamps (§12.5, question 2). Even then, its gain over the delay-aware PI with 2-DOF is in *disturbance* rejection (slopes, bumps), not in tracking.
3. **Unity effort mode** cannot be made good from the controller side with its present link. It remains a test rig. Its main use now is to measure link delay and jitter (§13.7) and to check that the gate refuses what it cannot certify, which it does.
4. **The biggest lever for the rover remains the feedback path itself** (publish on receive plus timestamps), not more controller structure.

### 12.6 Consolidated questions for the elec team (everything that affects the PID), 2026-11-27

Answered so far: the MCU applies a new duty within microseconds; CAN is an MCP2515 at 500 kbit/s; the steer encoder is 12 bit/360°; the steer loop must run on the RPi 5.

**A. Feedback timing (the largest effect: decides whether the link is a stable delay)**
1. How often does the MCU sample each sensor (mag, quad, IMU, drive counter)? On a fixed timer, or whenever the main loop gets to it?
2. How often does the MCU send each feedback frame (`motor_data` / `sensor_data`)? Evenly spaced?
3. Can `mobility_can` publish each feedback message **as soon as it is received**, instead of re-publishing the latest values on a 20 Hz timer?
4. Can each feedback frame carry the **MCU's tick at the moment the sensors were read**, or at least a sequence number? (A receive-time stamp alone still hides the hold.)
5. Are steer and drive data for one wheel sampled at the same moment and sent in the same frame?

**B. Command timing**

6. Does `mobility_can` send `/drive_command` to CAN **as soon as it is received**, or on its own timer?
7. Can the MCU **echo the duty it actually applied**, with the sequence number of the command it came from? (This shows whether commands are dropped or held, and lets the tuner identify the plant cleanly, as in §13.7.)
8. "2 msgs per clock cycle": which cycle, which two messages, and how many frames per second in total?

**C. Bus and computer**

9. Is the MCP2515 on the RPi 5 over SPI (SocketCAN `can0`)? Interrupt-driven or polled? Any dropped frames, RX overflows or rising error counters? (It has only two RX buffers.)
10. What else runs on the RPi 5 (Nav2, ZED, SLAM)? A PREEMPT_RT kernel? Can the mobility nodes get CPU priority or pinning?

**D. Sensor and actuator details**

11. Which sensor is the 12-bit one (mag, quad, or both)? Are all 12 bits sent over CAN, or reduced to 0–255? What does `explicit_imu` measure, in which unit? (Q19)
12. PWM full scale, 127 or 255? Does `direction = True` mean forward on every motor? (Q18)
13. Does the motor driver or MCU have a minimum duty or deadband of its own? (It interacts with our `deadband` and friction compensation, Q22.)
14. Which message set is current, `MobilityData` or `EncoderData`, and in which wheel order? (Q17) Is the heartbeat `statuscheck` available? (Q20)

### 13.10 Feedback-synchronous control (2026-11-27)

**What was built (both opt-in, default off, the existing behaviour unchanged):**
- **Adapters, `publish_on_new_data`** (`base.py`, `can_adapter.py`): publish `/mobility/joint_states` only when new source data has arrived (a Unity message, a CAN encoder frame), instead of re-sending the latest values every 10 ms.
- **`wheel_controller`, `sync_to_feedback`:** run the 8 loops once per joint-states message, with dt equal to the real time since the last run (capped at `sync_max_dt` 0.25 s), and hold u in between. The 10 ms timer keeps running the safety state machine and sends zeros when feedback goes stale.
- **Limitation:** the 2-DOF reference and the Smith predictor keep their delays in *samples*, which assumes a constant dt. With sync mode they would need time-based buffers. The tests below use the default gains, which use neither.

**Real-rover software path, bench (`fake_wheels`: 20 Hz encoder data, EKF), `real.yaml` gains, no retuning:**

| `scripted_drive` | Timer (100 Hz on stale data) | Sync (once per measurement, ~20 Hz) |
|---|---|---|
| default: steer p95 arc_left / crab / explicit_zero / final_stop | 1.68 / 1.45–1.71 / 2.01 / 1.56° | **0.14 / 0.75 / 1.17 / 0.82°** (PASS both) |
| hold: back-and-forth, parked aimed / crabbed | 523° / 470° | **6.9° / 13°** |
| hold: parked steer error | 1.9 / 1.6° | **0.4 / 0.3°** |

The hold test still fails its strict 0.5° limit in both modes. The bench emulates the 8-bit encoder; the elec team reports 12 bit (§12.5).

**Correction to §10.4 / Q23:** the bench already ran with the 0.007 rad steer deadzone in timer mode and still hunted 523°. So most of the hunting on this path was the controller recomputing every 10 ms on data (EKF predictions between 20 Hz measurements) that only changes every 50 ms. It was *not* mainly the encoder resolution, as the offline harness had suggested.

**Unity effort mode (identify-only, drive common mode):**

| | Controller output interval | End-to-end delay, lag | Feedback jitter p95 | Identification with Unity's default drive gains |
|---|---|---|---|---|
| 30 fps, timer | 10 ms | 60 ms, 88 ms | 30 ms | completed |
| 30 fps, sync | 30 ms (p95 40) | 60 ms, 104 ms | 30 ms | completed |
| 10 fps, timer | 10 ms | — | 94 ms | **aborted**: a drive wheel 6.3 rad/s off (unstable) |
| 10 fps, sync | 100 ms | 140 ms, 165 ms | 88 ms | **completed** |

**What this establishes:**
1. **The rover path benefits a lot.** Running the PID once per real measurement roughly halves the steer tracking error and cuts parked hunting 40–75×, with the same gains. This answers **Q16** ("own timer or once per EKF message?"): once per new measurement.
2. **In Unity, sync changes little, and it does not shorten the link**: the delay and jitter are in the transport (both directions once per frame). Between frames Unity's feedback is simply *held*, so 10 timer steps on the same error integrate exactly what one sync step with dt = 100 ms does. The two modes are nearly equivalent there. *Correction (same day):* the 10 fps abort in timer mode is one run, and an earlier timer-mode run at 10 fps (§10.9) completed identification, so the run does **not** show that sync stabilises Unity at 10 fps.
2b. **Why the rover bench differs:** between the 20 Hz encoder messages, `can_adapter`'s EKF *predicts* the steer state every 10 ms and jumps when the next measurement corrects it. In timer mode the PID runs 5× per measurement, chasing the extrapolation and kicking on each correction (P and D), which is the hunting. In sync mode it runs once, right after the correction. What matters is the kind of data between measurements (held vs predicted-then-corrected), not the frame rate as such. Both bench comparisons are single runs, though with large effects.
3. Our own asynchrony was a large, fixable share of the problem **on the rover path**. What remains there is the real transport delay and jitter, which is the elec side's part (§12.6, A3, A4, B6).

**Next steps:**
- **The tuner at the real control rate:** model the controller at the measured output interval (identify at 100 Hz, design and check at the control period).
- **Time-based buffers** for 2-DOF and the predictor, so they work with a variable dt.
- Then **tune in sync mode** on the bench (rover path) and in Unity effort mode.
- **Decision for you:** enable `sync_to_feedback` + `publish_on_new_data` in `real.yaml` by default? The bench evidence is strong, but it comes from simulated motors.

### 12.7 Elec answers, round 2 (2026-11-27), checked against the new code (`iitbmartian rover_elec_ros2_2027 main src.zip`, extracted to `~/rover_elec_ref/new_2026-11-27`)

**What the new code is.** It is only the `src/` folder of `main`. Against our old reference copy (`~/rover_elec_ref/rover_elec_ros2_2027-main`):
- `mobility_can.py` and all `can_interfaces` messages are **identical**.
- The changes are on the arm side, plus `can_controller.py` and a new steer-encoder `calibration_script.py`.
- The `rover_mobility` package (their old mobility node) is not in this zip, because it sits outside `src/`.

| # | Elec answer | What the code shows | Status |
|---|---|---|---|
| 1 | MCU samples at **55 Hz** (can go to 30–40) | — | answered |
| 2 | Evenly spaced | — | answered |
| 3 | Publish on receive: "could, but less reliable; possible if freq increased" | `pubthread` still re-publishes the latest values every **50 ms (20 Hz)**, with no header. So the 55 Hz data reaches ROS as a 20 Hz sample-and-hold | **clarify**: why less reliable? Publishing on receive would give fresh 55 Hz data, about 2.75× more often and without the hold |
| 4 | MCU time / sequence: **yes** | Not in the frames or messages yet. `motor_data` is full (8 bytes: steer quad, drive quad, 2 currents); `sensor_data` has **2 spare bytes** (6 used); `MobilityData*` has no header or sequence field | answered (feasible); needs firmware + message changes |
| 5 | Steer and drive read at the same moment, same frame | `motor_data` carries steer quad + drive quad together. Mag + IMU come in the **separate** `sensor_data` frame | answered; mag/IMU vs quad timing within a wheel still differs by frame |
| 6 | `/drive_command` forwarded immediately | `drive_command_callback` sends to the bus on receipt | answered |
| 7 | Applied-duty echo: yes, can be bundled with the heartbeat | not in code | answered (feasible) |
| 8 | "idk, will check" | Each `/drive_command` becomes **8 CAN frames** (`drive_pwm` + `explicit_pwm` per node: the "2 messages"). At our 100 Hz that is 800 frames/s, plus about 440/s of feedback (55 Hz × 2 frames × 4 nodes) and heartbeats: **~1300 frames/s ≈ 30 % of 500 kbit/s** | answered from code (to confirm) |
| 9 | MCP2515 interrupt-driven, no dropped frames | — | answered |
| 10 | The full elec ROS 2 stack runs on the RPi 5 | — | **open**: real-time kernel? CPU priority/pinning for mobility? |
| 11 | Mag, IMU, quad: 2 bytes each | Decoded as signed int16 (`sensor_data[0:2]` mag, `[3:5]` IMU; `motor_data[0:2]` steer quad). The 12-bit mag value fits | **open**: mag range 0–4095? quad counts per steering revolution? IMU unit and scale? |
| 12 | Full PWM = **255**; assume forward on every motor | `drive_pwm_bits = 8` (0–255) | answered: our `real.yaml` `pwm_max: 127` should become **255** |
| 13 | Driver min duty **8 %**, max **94 %** | — | answered: our `deadband: 0.05` / `max_duty: 0.9` should become about **0.08 / 0.94** (Q22) |
| 14 | "EncoderData is current"; wheel order written; heartbeat customisable | `main` has **only `MobilityData*`** (published on `encoder_data_{W}`). Order is [FR, FL, BR, BL] for commands and feedback, matching our `can_adapter`. `mobility_can` checks heartbeats every 0.1 s but **never publishes `statuscheck`**. It also listens on `heartbeat_replies`, which this `main` `can_controller.py` **does not publish** (the old copy did) | **contradiction**: EncoderData is not in `main`. Where is it (branch or package)? Which `can_controller` is deployed? |

**New from the code:**
- **Motor current** (`explicit_acs`, `drive_acs`, 2 bytes each) is already in `motor_data`, but not published to ROS. It would be valuable for a current-based abort in the autotuner and for identifying friction.
- **`statuscheck` is computed but not published.** We need it (dead-MCU detection, Q20).

**Our config changes once confirmed (not changed yet):**
- `real.yaml`: `pwm_max: 255`, `deadband: 0.08`, `max_duty: 0.94`.
- `steer.mag_counts_per_rev: 4096` *if* the mag value is 0–4095.
- The quad counts and IMU scale, once known.


**Update (2026-11-27): question 14 resolved.** The elec team clarified that "EncoderData" is the **topic name** (`encoder_data_{FL,FR,BL,BR}`) and the message **type** is `MobilityData{FL,FR,BL,BR}`, exactly as `mobility_can` publishes them. Our `real.yaml` already uses that (`feedback_topic: /encoder_data_{W}`, `feedback_type: MobilityData{W}`, `command_order: [fr, fl, br, bl]`), so nothing changes. The heartbeat part stays open: `statuscheck` is not published, and the `heartbeat_replies` routing is missing from `main`'s `can_controller.py`.

**Update (2026-11-27): question 3, publishing on receive, now agreed as possible** (the elec team first called it "less reliable"). Effect once it is done:
- Feedback becomes fresh 55 Hz data instead of a 20 Hz sample-and-hold. The 0–50 ms re-publish delay and most of its jitter go away.
- Our side needs only config: `can_adapter.publish_on_new_data: true` + `wheel_controller.sync_to_feedback: true` run the PID once per real measurement (§13.10).
- With fresher data, `can_adapter.drive.velocity_window` (0.1 s) can shrink, which reduces the drive delay further.
- Still worth asking what the reliability concern was. If it was bursts or dropped messages, size the ROS queue for it; with the sequence numbers (question 4), drops become directly visible.

## 14. Status and next steps: RESUME HERE (2026-11-28)

**Where things live:** branch `pid_auto` (nothing committed; the user stages and commits). This report (§10–13 results, §12 elec questions and answers), `OPEN_QUESTIONS.md` (Q16, Q17, Q19, Q22, Q23 updated), the tools in `tools/` (`autotune_batch.py` offline harness, `autotune_drills.py`, `autotune_report.py`, `autotune_link.py`), test files in `log/autotune_tests/` (gitignored).

**Built** (all opt-in where it changes behaviour; `pid.py` and Unity `MobilityPid.cs` match exactly, `unity/parity/parity.py` = 0):
- the autotuner (identify → SIMC → gate → baseline → apply → verify → rollback), with drive in common mode;
- the 2-DOF reference;
- steer friction feedforward (Unity only; off for the rover);
- the Smith predictor (off: not safe on bursty links);
- the jitter-aware gate (`jitter_topic`);
- feedback-synchronous control (`publish_on_new_data` + `sync_to_feedback`);
- in Unity `MobilityBridge.cs`: physics-time stamps and the applied-duty echo in effort mode.

**Domain status:** mock and Gazebo tune and verify; the real-rover bench path tunes and verifies, and sync mode helps a lot there; Unity setpoint mode is **dropped** (the lead: it hides the link, so it is not a rover test bed); Unity **effort** mode is the **main focus**; the real rover has not run anything yet.

**Real rover, still to do (parked while Unity effort is the focus):**
1. Make 2-DOF and the predictor use time-based buffers, and the tuner model the real control period, so tuned gains and sync mode can run together.
2. Config once confirmed: `pwm_max` 255, `deadband` 0.08, `max_duty` 0.94, mag 4096 counts.
3. Elec: publish on receive (now agreed), timestamps/sequence, applied-duty echo, publish `statuscheck`, publish motor current; open: mag range, quad counts, IMU unit, RT kernel.
4. Hardware stages H0–H4.

**Unity effort mode: the problem to solve.** ROS-TCP exchanges messages once per *rendered frame*. At low fps that gives:
- a round trip of 1–2 frames (30 fps: about 50–80 ms);
- feedback in bursts (p95 jitter about 30 ms at 30 fps, about 85 ms at 10 fps);
- commands held for a frame, with the in-between ones dropped;
- physics steps run back to back at frame time rather than evenly in real time.

On top of that, the drive wheels ripple on their faceted collision hulls (about ±0.4 rad/s), and the steering scrubs at about 0.14 duty. Result: no gains work; the gate correctly refuses, or verification rolls back. **Goal: make effort mode a reliable, repeatable test bed whose link can be set to look like the rover's.** The candidate approaches are in the 2026-11-28 chat summary and the next session.

## 15. Unity effort mode in lockstep with an emulated rover link (2026-11-28)

The §14 problem is solved on the link side: `unity_control:=effort lockstep:=true
[link:=rover|rover_now]`. Design, presets and results: `docs/UNITY_BRIDGE.md` → Lockstep.
Short version:
- Unity steps physics only when ROS answers; ROS runs on Unity's clock. Frame rate and ROS-TCP
  timing are out of the loop; the link is whatever `link.*` says (rate, delay, jitter, drops,
  quantisation, drive speed from counts), seeded and repeatable.
- Unity's own gains (kp 5.5) now PASS the demo in effort mode at 10 and 30 fps (before: 21-30°
  oscillation). 10 vs 30 fps agree within ~0.2°.
- Found on the way: the ROS-TCP endpoint and connector both leave Nagle on, which costs
  ~38 ms per small message pair once frames stop hiding it. `mobility_hw/unity_endpoint` (the
  stock server + TCP_NODELAY/QUICKACK) fixes it; UDP is not needed.
- Autotune on `link:=rover`: drive identifies cleanly (R² 1.00, delay 10 ms) but verification
  rolls back because of the Unity wheel-hull speed ripple (plant, not link). Steer: 2/4.

**Next:** (1) plant fidelity: the hull ripple (smoother wheel collision or a ripple-free
speed measurement) and steer scrub vs the real rover's friction (needs H1 data); (2) exempt
tau < 3 samples from the steer consistency check; (3) exact repeatability: drive setpoint
generation from the same lockstep tick; (4) set the `rover` preset from bench measurements.
