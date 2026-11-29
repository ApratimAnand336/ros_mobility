# Wheel feedback message (`mobility_msgs/WheelFeedback`)

Status: **implemented and tested 2026-11-29** on branch `pid_auto`, then ported to `main`
(same message and adapters; `main` has no autotuner). §9 has the test results, §9.5 the
ones on `main`.

This doc explains:
- what the controller received as feedback before this change, and why that was not enough;
- the new message and what every field means;
- which code produces it, which code reads it, and which dependencies changed;
- what the real rover can fill in today and what needs the elec team (OPEN Q24);
- how the change was tested.

Related: [ELEC_INTERFACE.md](ELEC_INTERFACE.md) (the elec chain, pre-test checklist),
[UNITY_BRIDGE.md](UNITY_BRIDGE.md) (Unity / lockstep), `OPEN_QUESTIONS.md` Q20 and Q24.

---

## 1. Words used here

| Term | Meaning |
|---|---|
| **Wheel feedback** | What each wheel module is doing: steer angle and rate, drive wheel speed (and angle). Per joint. **This is what the 8 PIDs need.** |
| **Wheel odometry** | What the *rover body* is doing (vx, vy, wz, and the integrated pose), computed *from* wheel feedback. `nav_msgs/Odometry` on `/mobility/wheel_odom`. Used for localisation (the team's `rover_ekf`), **not** for control: 8 wheel values cannot be recovered from 3 body numbers. |
| **Module** | One wheel corner: its steer joint and its drive joint. On the rover, one corner = one wheel MCU = one CAN node id (`arbitration_id.py`: FR=1, FL=2, BR=3, BL=4), and its `motor_data` frame carries both the steer and the drive counter. |
| **Adapter** | The only domain-specific node (`mock_adapter`, `gazebo_adapter`, `unity_adapter`, `can_adapter`). It turns the domain's sensors into canonical feedback. |

---

## 2. Before this change

All four adapters published **`/mobility/joint_states` as a plain `sensor_msgs/JointState`**
(`mobility_hw/base.py`, `publish_joint_states`):

```
header.stamp    one stamp for the whole message (see table below)
header.frame_id ""
name     = [fl_steer, fr_steer, bl_steer, br_steer, fl_drive, fr_drive, bl_drive, br_drive]
position = [θ, θ, θ, θ, NaN, NaN, NaN, NaN]     steer angle (rad); drive always NaN
velocity = [θ̇, θ̇, θ̇, θ̇, ω, ω, ω, ω]             steer rate, wheel speed (rad/s)
effort   = []
```

A joint whose source went silent (`source_timeout`) was simply left out of the message.

What `header.stamp` meant per domain:

| Domain | Feedback source | `header.stamp` |
|---|---|---|
| mock | the adapter's own motor model | adapter time at publish |
| gazebo | `/joint_states` (ros2_control) | adapter time at publish (Gazebo's stamp dropped) |
| unity, lockstep | `/unity/joint_states` | Unity physics time (correct) |
| unity, free-running | `/unity/joint_states` | adapter time at publish |
| real | `/encoder_data_{W}`: raw int counts at 20 Hz, no stamp | adapter's 100 Hz timer tick |

Consumers: `wheel_controller` (the 8 PIDs), `swerve_kinematics` (seeds steer setpoints
once), `wheel_odometry`, `scripted_drive` (demo checks); on `pid_auto` also `autotune` (fits).

### What was missing

1. **Measured vs. predicted.** On the rover the steering EKF runs at 100 Hz on 20 Hz
   data, so ~4 of 5 messages are EKF predictions. The controller could not tell.
2. **Timing.** One stamp for all 8 joints, meaning "published", not "sampled". No
   sequence number, so drops were invisible.
3. **Validity and health.** Only implied: a joint missing or NaN. The adapter knew the
   magnetic encoder / IMU health, the limit switch, and the EKF variance, but threw them away.
4. **Drive angle.** Always NaN, though the rover has an absolute drive counter and Gazebo
   reports wheel angle.
5. **Actuator echo and current.** The u actually applied (after watchdog / e-stop) was
   not in the feedback. Unity sent it on a separate topic (`/unity/controller_state`);
   currents exist on the CAN bus but never reach ROS.

---

## 3. The new message

New package **`mobility_msgs`** (ament_cmake, rosidl). Two messages.

### `mobility_msgs/WheelModuleState` (one wheel corner)

```
string wheel                       # fl | fr | bl | br
builtin_interfaces/Time sample_time  # when this module's newest data was taken (node clock; §5)
uint32 seq                         # +1 for every new source sample of this module

float64 steer_position             # rad, REP-103 (+ = CCW / left), wrapped to [-pi, pi)
float64 steer_velocity             # rad/s
float64 drive_position             # rad, accumulated (unwrapped) wheel angle; NaN = not available
float64 drive_velocity             # rad/s (+ = forward)

float32 steer_position_variance    # rad^2 (EKF), NaN = unknown
float32 drive_velocity_variance    # (rad/s)^2, NaN = unknown

float32 steer_effort               # u actually sent to the actuator, [-1, 1]; NaN = unknown
float32 drive_effort
float32 steer_current              # A, NaN = unknown
float32 drive_current

uint16 flags
uint16 STEER_VALID=1               # steer_* is fresh and usable
uint16 DRIVE_VALID=2               # drive_* is fresh and usable
uint16 STEER_NEW=4                 # a new steer measurement arrived since the previous message
uint16 DRIVE_NEW=8                 #   (not set = the value is a prediction / repeat)
uint16 HEALTH_REPORTED=16          # the source reports sensor health; MAG_OK / IMU_OK are meaningful
uint16 MAG_OK=32
uint16 IMU_OK=64
uint16 LIMIT_SWITCH=128            # steering limit switch active
```

### `mobility_msgs/WheelFeedback` (the topic)

```
std_msgs/Header header             # stamp = the time this feedback stands for (identical to the
                                   #   /mobility/joint_states mirror's stamp); frame_id = base_link
uint8 source
uint8 SOURCE_UNKNOWN=0
uint8 SOURCE_MOCK=1
uint8 SOURCE_GAZEBO=2
uint8 SOURCE_UNITY=3
uint8 SOURCE_REAL=4
uint32 seq                         # +1 per published message
WheelModuleState[] modules         # one per wheel that has data; look up by `wheel`
```

### Design decisions

- **Grouped per module (4 entries), not per joint (8).** This mirrors the hardware: one
  MCU and one CAN node per corner, steer and drive counters in one frame, health and limit
  switch per corner. Timing and health belong to a corner. This is a design choice, not a
  requirement of the elec code; the controller still sees 8 joints (§6).
- **Unknown = NaN, flags positive.** Every domain fills what it can. A consumer never has
  to know which domain it runs in: it checks `*_VALID`, and NaN means "not measured".
- **`*_NEW` instead of "predicted".** Absence of the bit means "repeat or prediction",
  which is also what a source that cannot tell new from old must report.
- **`header.stamp` keeps its old meaning exactly.** Lockstep and `sync_to_feedback` rely
  on the controller echoing that stamp in `effort_cmd`; nothing about that changes.
- **The JointState is kept as a mirror.** `/mobility/joint_states` is still published,
  same content and stamp as before, for RViz, robot_state_publisher, PlotJuggler, bag
  tools, `scripted_drive` (and `autotune` on `pid_auto`). It is derived from the same data in the same
  call, so the two can never disagree.

---

## 4. Topics

| Topic | Type | Publisher | Subscribers |
|---|---|---|---|
| `/mobility/wheel_feedback` (**new**) | `mobility_msgs/WheelFeedback` | the adapter | `wheel_controller`, `swerve_kinematics`, `wheel_odometry` |
| `/mobility/joint_states` (mirror) | `sensor_msgs/JointState` | the adapter, same call | `scripted_drive`, RViz / tools (`autotune` on `pid_auto`) |

Consumers that read feedback take a parameter **`feedback_msg`**: `wheel_feedback`
(default) or `joint_states` (the old path, kept as a fallback, e.g. to drive the
controller from an external JointState source).

---

## 5. What each domain fills in

| Field | mock | gazebo | unity (free) | unity (lockstep) | real (today) |
|---|---|---|---|---|---|
| steer position / velocity | ✔ | ✔ | ✔ | ✔ (through the link emulator) | ✔ (EKF) |
| drive velocity | ✔ | ✔ | ✔ | ✔ | ✔ (counter / window) |
| drive position | ✔ (plant) | ✔ (if `/joint_states` has it) | ✔ (if Unity sends it) | NaN | ✔ (unwrapped counter) |
| steer position variance | NaN | NaN | NaN | NaN | ✔ (EKF P₀₀) |
| steer / drive effort (applied u) | ✔ | ✔ | ✔ (effort modes) / NaN (setpoint) | NaN (*) | ✔ (after e-stop) |
| currents | NaN | NaN | NaN | NaN | NaN (elec doesn't publish, Q24) |
| `*_NEW` | always | per source message | per source message | always (each sample is new) | ✔ steer: EKF update this tick; drive: new counter sample (**but see the caveat below**) |
| `HEALTH_REPORTED`, `MAG_OK`, `IMU_OK` | – | – | – | – | ✔ (`/sensor_check_*`) |
| `LIMIT_SWITCH` | – | – | – | – | ✔ (`/ls_*`) |
| `sample_time` | now | arrival | arrival | Unity physics time | arrival at the adapter |
| `seq` | per tick | per source message | per source message | per emulated sample | per `/encoder_data_*` message |

(*) The lockstep adapter knows the applied u; filling it is a follow-up.

`sample_time` is always on the node clock (sim time where `use_sim_time` is on), so it
can be compared with `now()`. It is the **best time the source gives**, which today is
the arrival time everywhere except Unity lockstep.

**Real-rover caveat (OPEN Q20 / Q24).** `mobility_can` republishes its last stored values
every 50 ms whether or not a CAN frame arrived, with no stamp or counter. So on the rover
today, `seq`, `sample_time` and `*_NEW` describe *arrival of `/encoder_data_*` messages*,
not of real measurements, and a dead wheel MCU still looks alive. The message has the
right fields; the elec side has to fill them with real information. See the pre-test
checklist in [ELEC_INTERFACE.md](ELEC_INTERFACE.md).

---

## 6. How the consumers use it

All three switch through one helper, `mobility_ros/common.py`:

- `wheel_feedback_to_dicts(msg) -> (pos, vel)`: only joints with `*_VALID` set, only
  finite values. This reproduces exactly what the old JointState gave them (a stale joint
  was missing there; here its VALID bit is clear).
- `subscribe_feedback(node, callback)`: subscribes to `/mobility/wheel_feedback` or, with
  `feedback_msg: joint_states`, to `/mobility/joint_states`, and calls
  `callback(pos, vel, stamp, msg)` either way.

So **the controller's behaviour does not change**. The new fields are there for the next
steps (not part of this change):

- step the PID only on `*_NEW` measurements (`sync_to_feedback` on the rover);
- per-module freshness from `sample_time`, drop detection from `seq`;
- refuse to run on a corner whose `MAG_OK` is clear;
- odometry from `drive_position` instead of integrating velocity;
- (on `pid_auto`) the autotuner reading the applied effort from the feedback instead of `u_topic`.

---

## 7. What changed where (dependencies)

| Where | Change |
|---|---|
| `mobility_msgs/` (**new package**) | `msg/WheelModuleState.msg`, `msg/WheelFeedback.msg`, `CMakeLists.txt`, `package.xml` (ament_cmake + rosidl_default_generators; depends on std_msgs, builtin_interfaces). First non-Python package in the repo. |
| `mobility_hw/package.xml`, `mobility_ros/package.xml` | `exec_depend mobility_msgs` |
| `mobility_ros/common.py` | `WHEEL_FEEDBACK` topic name, `make_wheel_feedback`, `wheel_feedback_to_dicts`, `subscribe_feedback` |
| `mobility_hw/base.py` | Per-joint extras (`drive_pos`, `var`, `new`, `seq`, `sample_time`, `applied`, health); `publish_joint_states` publishes the WheelFeedback and the JointState mirror together; base ingest also reads drive position |
| `mock_adapter.py`, `gazebo_adapter.py`, `unity_adapter.py`, `can_adapter.py` | Fill the extras they have (§5); lockstep publishes both messages per emulated sample with the same stamp |
| `wheel_controller_node.py`, `swerve_kinematics_node.py`, `wheel_odometry_node.py` | Read feedback through `subscribe_feedback` |
| `scripted_drive.py`, `tools/*` (and `autotune_node.py` on `pid_auto`) | **Unchanged**, keep reading the JointState mirror |
| Unity (`MobilityBridge.cs`) | **Unchanged.** Unity still publishes `/unity/joint_states`; `unity_adapter` converts. Generating `mobility_msgs` in Unity is not needed. |
| elec code | **Unchanged.** `can_adapter` converts. |

**Build and deployment.** Every machine that runs this stack (rover RPi 5, sim PCs) now
builds `mobility_msgs`, which needs `rosidl_default_generators` (part of a normal ROS 2
Jazzy desktop/base install, `ros-jazzy-rosidl-default-generators`) and a C/C++ compiler.
`colcon build` handles the order. Tools that read bags with these topics (PlotJuggler,
`ros2 bag`) need the workspace sourced; the JointState mirror needs nothing.

---

## 8. Startup guard in `can_adapter` (fix for the zero values)

`mobility_can` starts its value arrays at 0 and its publisher thread runs from startup,
so before any wheel MCU answers it publishes steer mag 0, quad 0, drive counter 0, with
`sensor_check = [1, 1]`. Without a guard, our EKF initialises on that fake angle and the
controller goes to `running`.

`can_adapter` param **`startup_guard`** (default `true`): a wheel's encoder messages are
ignored until the first one with **any non-zero raw field** (mag, quad, imu, drive
counter). Until then that wheel is not published, so the controller stays in
`feedback_stale`. The adapter logs which wheels it is waiting for.

Edge case: a real wheel that powers up with every raw value exactly 0 (quad and drive
counters start at 0 on MCU boot, a still IMU reads 0, and mag reads 0 with chance 1/256)
is held until something changes. Nudge the wheel, or
`ros2 param set /can_adapter startup_guard false`. The proper fix is on the elec side
(publish only after the first frame, publish `statuscheck`; Q24).

---

## 9. Tests and results (2026-11-29)

Measured on branch `pid_auto`. Logs: `log/wheel_feedback_tests/` (gitignored). "Baseline" = the untouched commit
`e459d56`, built in a separate worktree and run the same way. The bench needs
`wheel_controller.auto_arm: true` (the real domain starts disarmed); the extra yaml is
in the log folder.

### 9.1 Unit tests
`colcon test`: **111 tests, 0 failures** (104 before + 7 new):
- `mobility_ros/test/test_wheel_feedback.py`: 300 randomised cases where the controller's
  view of the WheelFeedback (`wheel_feedback_to_dicts`) equals its view of the JointState
  (`joint_state_to_dicts`), including stale joints and NaN; defaults, header, seq wrap.
- `mobility_hw/test/test_feedback_publish.py`: `AdapterBase.publish_feedback` with a real
  rclpy node. Mirror and feedback match, same stamp; NEW flags set by `mark_new` and
  consumed by the publish; per-module seq; module left out when both joints are stale;
  health / limit-switch flags; drive angle, variance and applied effort; sample_time = the
  newest source time.
- `test_elec_protocol.py`: `frame_has_data` (the startup-guard predicate).

### 9.2 End-to-end, behaviour unchanged (demo = 11 segments, PASS/FAIL thresholds)

| Domain | Baseline | After | Notes |
|---|---|---|---|
| mock | PASS | PASS | metrics identical to 0.01° (deterministic) |
| real bench (`fake_wheels`), old fake-wheel conditions | 3/3 PASS, worst steer p95 1.86 / 2.13 / 2.45° | 4/4 PASS, 2.03 / 2.38 / 2.07 / 2.47° | same spread: the code change is neutral |
| real bench, final fake wheels (1 s boot zeros, drive counter from 1000) | – | 4/4 PASS, worst steer p95 1.58 / 2.11 / 2.54 / 2.59° | guard engaged in every run (`first non-zero encoder data after ~20 all-zero msgs`) |
| gazebo (headless, flat.sdf) | 2/2 PASS (explicit_aim 1.92 / 1.93°) | 4/5 PASS (explicit_aim 1.91–1.92° in every passing run) | the 1 FAIL was the first, cold Gazebo start: explicit_aim 3.27° (limit 3°), reverse/stop also off; not reproduced in the next 4 |
| unity lockstep, 30 fps, zero link | PASS (explicit_aim 2.82°) | PASS (explicit_aim 2.94°), 0 reply timeouts | the controller answers every WheelFeedback; stamp echo intact |
| unity lockstep, 30 fps, `link:=rover` | – | PASS (explicit_aim 3.00°, on its known limit) | |
| mock autotune | – | FINISHED, all 8 verified | autotune reads the JointState mirror |

A first version of the bench stand-in started the steering at 0.05 rad (to make the
first real frame non-zero). That widened the bench spread (explicit_aim drive up to 106 %
of tolerance, 1 FAIL in 5), so it was replaced by a non-zero drive-counter start that
doesn't change the motion. The `explicit_aim` drive column is noisy in all variants
(baseline 32–46 %, final 28–78 %).

### 9.3 The new message, live (`tools/check_wheel_feedback.py`)

Every run: **WheelFeedback and the JointState mirror paired 1:1 with 0 mismatches.**

| Domain | Rate | `*_NEW` | stamp − sample_time | Filled extras |
|---|---|---|---|---|
| mock | 200/s | 100 % | 0 | drive angle, effort |
| gazebo | 197/s | 100 % | 1 ms median, 2 ms p95 | drive angle, effort |
| real bench | 100/s | **20 %** (20 Hz data on the 100 Hz tick: 4 of 5 messages are EKF predictions, now visible) | 21 ms median, 42 ms p95 (arrival age) | drive angle, EKF variance, effort, health flags |
| unity lockstep, zero link | 103/s | 100 % | 0 | – |
| unity lockstep, `link:=rover` | – | 100 % | **5 ms median, 10 ms p95** = the emulated 4–8 ms link delay at the 5 ms physics step | – |

### 9.4 Startup guard (dead wheel MCUs: fake wheels sending only zeros)

| `startup_guard` | Result over 20 s |
|---|---|
| true (default) | nothing published, controller stays `feedback_stale`, adapter logs the waiting wheels every 5 s |
| false (old behaviour) | controller `running` 0.15 s after start, **on fake all-zero data** |
| true, then `ros2 param set /can_adapter startup_guard false` at 8 s | `running` 0.1 s after the param change |

### 9.5 On `main` (ported 2026-11-29)

`main` got the common parts of `pid_auto`: this message, the elec interface (replacing the
old placeholder `can_protocol`), the motor-model friction fix, and Unity lockstep with the
link emulator. It did not get the autotuner or the PID extensions (`main`'s `pid.py` is
the classic one; `pid_auto`'s computes exactly the same outputs with its extensions off,
checked numerically: max difference 0.0 over 300k random steps). Logs: `log/main_sync_tests/`.

| Test | `main` before | `main` after |
|---|---|---|
| unit tests | 36 pass | 61 pass |
| mock demo | PASS | PASS (crab_right 0.31 → 0.43°: the friction fix; same as `pid_auto`) |
| gazebo demo | 2/2 PASS (explicit_aim 1.92°) | 3/3 PASS (explicit_aim 2.61 / 1.92 / 1.92°) |
| real bench (`fake_wheels`) | not possible (no elec interface) | 8/10 PASS; both FAILs are the `explicit_aim` *drive* check (110 / 119 % of tolerance, steering fine) |
| startup guard, dead MCUs | – | controller never left `feedback_stale` (20 s) |
| unity setpoint, 10 fps | FAIL (explicit_aim 4.11°) | PASS (explicit_aim 2.22°): run-to-run spread on a segment at its limit |
| unity lockstep, 30 fps | – (did not exist) | PASS, 0 reply timeouts |
| unity lockstep, 30 fps, `link:=rover` | – | 1 FAIL (explicit_aim 3.34°), 1 PASS (2.66°) |
| WheelFeedback vs mirror (checker) | – | 0 mismatches in mock, bench, gazebo, lockstep, lockstep rover |

**Flaky check (both branches):** on the bench, `explicit_aim`'s drive column (wheel speed
while the wheels steer in place at zero speed command) ranges 23–119 % of tolerance run to
run, over 100 % in about 2 of 20 runs on either branch. The bench code and config are
identical on both branches; removing the 1 s boot zeros did not change it (64 / 67 / 94 /
23 %). Not investigated further.

---

## 10. Relation to odometry and the team EKF

- **This message is the input for odometry, not odometry itself.** Body odometry = a fit
  of (vx, vy, wz) to the 4 steer angles and 4 wheel speeds.
- **Our `wheel_odometry`** (opt-in, `publish_odom:=true`, always on with the demo) reads
  `/mobility/wheel_feedback` and publishes `/mobility/wheel_odom` (`nav_msgs/Odometry`,
  with a twist covariance).
- **The team's `rover_ekf`** (`ROS2_Autonomous_2026_27/src/rover_ekf`) today reads
  Gazebo's raw `/joint_states` (`FLE_joint` … names) through `steer_wheel_splitter` →
  per-wheel `steer_wheel_relay` → `wheel_body_velocity` (`/wheel_odom/body`) →
  robot_localization (+ IMU `/imu_relay`). On the rover there is no `/joint_states` from
  the elec side, so that chain has **no wheel input on the real rover** unless it reads
  ours. Options (team decision, not done): point it at `/mobility/joint_states` (canonical
  names, the same in every domain), or feed robot_localization `/mobility/wheel_odom`
  directly. WheelFeedback adds what an EKF wants for this: per-module sample time,
  validity, and (on the rover) the steering variance.
