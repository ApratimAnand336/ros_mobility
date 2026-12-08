# ros_mobility

**One drive stack for the MRT rover, in mock, Gazebo, Unity and on the real rover.**

The rover has 4-wheel independent steering, so it runs 8 PID loops: one steering-angle
loop and one wheel-speed loop per wheel. The same nodes, topics and code run in every
domain. Only one thin adapter node and one YAML file change per domain.

- ROS 2 **Jazzy**, Python (`rclpy`), `ament_python`.
- No custom messages: only standard message types.
- The output is a normalized effort **u ∈ [-1, 1]** per joint. On the real rover u is the
  PWM duty. In simulation the same u goes through a DC-motor model, so gains carry over
  between sim and reality.

```
 joystick / keyboard window / Nav2 / scripted demo
            │  /cmd_vel (TwistStamped)       /mobility/steer_mode: ackermann | crab | explicit
            ▼
   swerve_kinematics ──► /mobility/wheel_setpoints   (steer rad + rate, wheel rad/s)
            ▼
   wheel_controller (8 PIDs) ──► /mobility/effort_cmd   (u ∈ [-1,1] per joint)
            ▲                            │
 /mobility/wheel_feedback (mobility_msgs/WheelFeedback; SI, REP-103;
                    + /mobility/joint_states JointState mirror)   ▼
   ──────────── adapter: the ONLY per-domain node ───────────────────────────────
   mock    : built-in DC motor + inertia plant (no simulator; CI and quick checks)
   gazebo  : /joint_states → canonical;  u → motor model → N·m → *_pid_controller
   unity   : /unity/joint_states → canonical;  u → /unity/effort_cmd → MobilityBridge (motor model in Unity)
   real    : elec /encoder_data_* counts → steering EKF + wheel speed → canonical;
             u → deadband/limit → /drive_command (dir + pwm) → elec mobility_can → CAN → MCU → SmartElex 30D
```

---

## Repository layout

```
ros_mobility/
├── mobility_msgs/        WheelFeedback / WheelModuleState (docs/WHEEL_FEEDBACK.md)
├── mobility_core/        pure Python, no ROS; unit-tested math
│   └── mobility_core/    kinematics.py (swerve IK + least-squares FK), pid.py, controller.py
│                         (the 8 loops), motor_model.py, slew.py, geometry.py
├── mobility_ros/         the domain-independent nodes
│   └── mobility_ros/     swerve_kinematics_node, wheel_controller_node, wheel_odometry_node,
│                         teleop_key_window (Tk), teleop_keyboard (terminal), teleop_joy,
│                         scripted_drive (acceptance demo), common.py (topics, QoS, run())
├── mobility_hw/          one adapter per domain
│   └── mobility_hw/      base.py (config-driven joint mapping), mock_adapter, gazebo_adapter,
│                         unity_adapter, can_adapter + elec_protocol.py, elec_fake_wheels
├── mobility_bringup/
│   ├── launch/mobility.launch.py     the one launch file for every domain
│   ├── config/                       geometry, common, mock, gazebo, unity, real (.yaml)
│   └── docs/                         ELEC_INTERFACE.md, UNITY_BRIDGE.md, WHEEL_FEEDBACK.md, PID_AUTOTUNING.md,
│                                     TEAM_EKF.md
├── unity/                reference copy of the Unity-side files (source of truth: ~/ROS_unity)
│   ├── Assets/Scripts/CoupledDiff/MobilityBridge.cs
│   ├── RoverDriveController.additions.patch
│   ├── Assets/Scripts/CoupledDiff/MobilityPid.cs   C# port of the 8 loops (runs inside Unity)
│   ├── parity/parity.py              Python vs C# controller parity test
│   ├── Tools/MobilityBridgeTest/     headless Unity ↔ ROS acceptance test
│   └── sync_from_unity.sh            refresh this copy from the Unity project
├── NODES.md              node by node: what starts what, each node's tick, start-up, shutdown
├── OPEN_QUESTIONS.md     hardware and team questions (Q1–Q16) with the placeholders in use
└── README.md
```

---

## Dependencies

### Always
- ROS 2 Jazzy (`/opt/ros/jazzy`), `colcon`, `python3-numpy`.
- These ROS packages: `rclpy`, `std_msgs`, `std_srvs`, `sensor_msgs`, `geometry_msgs`,
  `nav_msgs`, `diagnostic_msgs`, `controller_manager_msgs`, `launch_ros`. All come with
  `ros-jazzy-desktop`.
- `python3-tk` for the keyboard window (`input:=keyboard`).
- `ros-jazzy-joy` for `input:=joy`.

### Per domain: other folders this stack talks to
This repo does **not** vendor these folders. They live beside it on the laptop and are
only needed for their own domain.

| Domain | External folder | What is used from it | How |
|---|---|---|---|
| **mock** | none | — | — |
| **gazebo** | **ROS2_Autonomous_2026_27** (`~/ROS2_Autnomous_Mrt/ROS2_Autonomous_2026_27`, GitHub `iitbmartian/ROS2_Autonomous_2026_27`, branch `apratim/new-controls`) | **Launch:** `rover_bringup/launch/rover_sim.launch.py` (Gazebo Harmonic, the rover URDF, `gz_ros2_control`), included when `include_sim:=true`. **Controllers:** `steer_pid_controller` and `wheel_pid_controller` (effort controllers, spawned inactive by that launch); `gazebo_adapter` activates them through `/controller_manager/switch_controller` and deactivates `steer_controller` / `wheel_controller`. **Feedback:** `/joint_states` from `joint_state_broadcaster` (`FLE_joint`… steer, `FLD_joint`… drive). **Geometry and signs:** copied from `rover_gazebo/config/rover_kinematics.yaml` into `config/geometry.yaml` and `config/gazebo.yaml`. | Source its `install/setup.zsh` before this workspace. Its `rover_kinematics` and `explicit_pid_control` nodes still start but lose control once the switch happens (OPEN Q10). |
| **unity** | **ROS_unity** (`~/ROS_unity`; not a git repo yet) | **`unity/`:** Unity project (Unity 6000.1.17f1). Scene `mars_1`, prefab `urdf_full_withdifferential_coupled`. Our additions: `Assets/Scripts/CoupledDiff/MobilityBridge.cs` (new) and two small methods in `RoverDriveController.cs` (see `unity/RoverDriveController.additions.patch`). **`ros_ws/`:** `ros_tcp_endpoint` (ROS-TCP-Endpoint), which `domain:=unity` starts on 127.0.0.1:10000. | Source `~/ROS_unity/ros_ws/install/setup.zsh`. The Unity project is the source of truth for the C# files; `unity/sync_from_unity.sh` refreshes the copy here. Details: [UNITY_BRIDGE.md](mobility_bringup/docs/UNITY_BRIDGE.md). |
| **real** | **`rover_elec_ros2_2027`** (elec subdivision; zip unpacked at `~/rover_elec_ref`, `can_interfaces` built in `~/rover_elec_ref/ws`) | Message package `can_interfaces` (`DriveCommand`, `MobilityData{FL,FR,BL,BR}`), and on the rover their `can_controller` + `mobility_can` nodes, which own the CAN bus. We publish `/drive_command` and read `/encoder_data_*`, `/sensor_check_*`, `/ls_*`. Their `rover_mobility/mobility_node` is replaced by our stack and must not run. | Source their workspace before ours. Without it, `can_adapter backend:=dryrun` still runs (logs only). See `docs/ELEC_INTERFACE.md`; open points Q3, Q4, Q17–Q21. |

**For localisation, use the team's `rover_ekf`** (ROS2_Autonomous_2026_27: wheel fit +
IMU). This stack's `wheel_odometry` is off by default; it only runs for `demo:=true`.

---

## Build

### Option A: standalone workspace (this folder *is* the workspace)
```zsh
cd ~/ros_mobility
source /opt/ros/jazzy/setup.zsh
colcon build --symlink-install && source install/setup.zsh
colcon test && colcon test-result --verbose    # 111 tests (2026-11-29)
```

`mobility_msgs` is an ament_cmake message package, so the build needs
`rosidl_default_generators` (part of every ROS 2 Jazzy install) and a C compiler.

### Option B: inside another colcon workspace
Clone this repo into the workspace's `src/` and build as usual. The five packages have no
build-time dependency on the other repos.

---

## Run

```zsh
# Mock (no simulator): scripted drive through every mode, prints PASS/FAIL and exits
ros2 launch mobility_bringup mobility.launch.py domain:=mock demo:=true

# Gazebo
source ~/ROS2_Autnomous_Mrt/ROS2_Autonomous_2026_27/install/setup.zsh && source install/setup.zsh
ros2 launch mobility_bringup mobility.launch.py domain:=gazebo include_sim:=true input:=keyboard
ros2 launch mobility_bringup mobility.launch.py domain:=gazebo include_sim:=true gui:=false world:=flat.sdf demo:=true

# Unity: start this, then press Play in Unity (mars_1)
source ~/ROS_unity/ros_ws/install/setup.zsh && source install/setup.zsh
ros2 launch mobility_bringup mobility.launch.py domain:=unity input:=keyboard
ros2 launch mobility_bringup mobility.launch.py domain:=unity input:=keyboard unity_control:=twist  # Unity's own servos

# Real rover: needs the elec can_interfaces workspace sourced, and on the rover their
# can_controller + mobility_can running (docs/ELEC_INTERFACE.md)
source ~/rover_elec_ref/ws/install/setup.zsh
ros2 launch mobility_bringup mobility.launch.py domain:=real input:=joy
# bench test, no rover: fake wheel MCUs + mobility_can
ros2 launch mobility_bringup mobility.launch.py domain:=real fake_wheels:=true input:=keyboard
ros2 service call /mobility/arm std_srvs/srv/SetBool "{data: true}"   # the real rover starts disarmed

# The team's localisation EKF (rover_ekf) on Unity, beside a lockstep run (docs/TEAM_EKF.md).
# Source the team workspace AFTER ~/ROS_unity/ros_ws (that one has a dummy rover_ekf).
ros2 launch mobility_bringup team_ekf.launch.py
```

### Launch arguments

| Argument | Values | Notes |
|---|---|---|
| `domain` | `mock` \| `gazebo` \| `unity` \| `real` | Picks the adapter and `config/<domain>.yaml` |
| `input` | `keyboard` (key window) \| `keyboard_terminal` \| `joy` \| `none` | Use `none` when Nav2 or a script publishes `/cmd_vel` |
| `include_sim`, `world`, `gui` | | Gazebo only |
| `unity_control` | `setpoint` (default) \| `effort` \| `twist` | Unity only. `setpoint`: our 8 PIDs run *inside* Unity's physics step (a tested C# port), and ROS sends setpoints, gains and enable. `effort`: PIDs run here and u goes over ROS-TCP (only stable at high Unity fps, unless `lockstep:=true`). `twist`: only `/cmd_vel`, Unity's own servos. |
| `lockstep` | `false` \| `true` | Unity effort mode only. Unity steps physics only when ROS answers; ROS runs on Unity's clock (`/clock`), so the frame rate drops out of the loop. See `docs/UNITY_BRIDGE.md` → Lockstep. |
| `link` | `''` \| `rover` \| `rover_now` \| yaml path | With `lockstep:=true`: the emulated sensor/command link (`config/link_<name>.yaml`). Empty = zero link. |
| `start_endpoint`, `ros_ip` | | Unity only: ROS-TCP endpoint |
| `demo` | `true` \| `false` | Scripted acceptance drive, then shuts down. Also starts `wheel_odometry`. |
| `publish_odom` | default `false` | Start `wheel_odometry` without the demo |
| `use_sim_time` | default `auto` | `auto` is true for gazebo, false for the others |
| `extra_params` | path | One more YAML file, loaded last (local overrides) |
| `keyboard_prefix` | | The terminal that `input:=keyboard_terminal` opens in |

### Keyboard (`input:=keyboard` opens a small "Rover teleop" window; click it once)
- **Several keys at once** work, so `W`+`A` drives an arc. Driving continues while a key is held.
- **`W`/`S`:** forward and back.
- **`A`/`D`:** depend on the mode: turn (ackermann), strafe (crab), steer the shared aim (explicit).
- **`C`:** sweep the explicit aim back to straight.
- **`Shift`:** boost.
- **`1`/`2`/`3`:** ackermann, crab, explicit. **`M`:** cycle modes.
- **`+`/`-`:** speed scale.
- **`Space`:** stop. **`X`:** toggle e-stop. **`Esc`:** close.
- The window is a port of the team's `rover_gazebo/teleop_rover_gui.py`.

### Steering modes

| Mode | What you command | What the rover does |
|---|---|---|
| `ackermann` | vx + yaw rate | Arcs, with front and rear counter-steering. The radius is at least `min_turn_radius`. |
| `crab` | vx + vy | Translates in any direction and keeps its heading |
| `explicit` | vx + **steering rate** | All four wheels share one aim, which the stick sweeps; the rover goes where the wheels point |

All modes go through the same 8 PIDs.

---

## Conventions
- **Joint names:** `fl_steer fr_steer bl_steer br_steer fl_drive fr_drive bl_drive br_drive`.
- **Frame:** REP-103 (x forward, y left).
- **Steer:** positive points the wheel left (CCW seen from above).
- **Drive:** positive rolls the wheel forward, along wherever it points.
- **Adapters own every conversion:** renames, signs, units and offsets, configured in
  `joints.<name>.{name, topic, field, sign, scale, offset, cmd_sign}` in the domain YAML.

## Changing things (mostly YAML)

| You want to… | Edit |
|---|---|
| Change gains | `common.yaml` → `wheel_controller.steer.*` / `drive.*`, or per domain in `<domain>.yaml`. Override one joint with `br_drive: {kp: …}`. |
| Change speed or turn limits | `common.yaml` → `swerve_kinematics.*` |
| Change geometry or steer limit | `geometry.yaml` (single source for every node) |
| Change elec topics, wheel order, PWM scale | `real.yaml` → `can_adapter.command_*`, `feedback_*`, `pwm_max` |
| Change encoder scales, EKF tuning, signs or steering zero | `real.yaml` → `can_adapter.steer.*`, `drive.*`, `joints.*`, `wheels.*` (zero: `ros2 param set /can_adapter zero_steer all`) |
| Change the joystick mapping | `common.yaml` → `teleop_joy.*` |
| Change the PID rate | `<domain>.yaml` → `wheel_controller.update_rate` (see OPEN Q16) |
| Add a domain | Subclass `mobility_hw.base.AdapterBase`, add `config/<domain>.yaml`, and register it in `ADAPTERS` in the launch file |
| Add a steering mode | `mobility_core/kinematics.py`: add it to `MODES` and to `step()` |

## PID (`mobility_core/pid.py`)
```
u = kv·sp + ks·sign(sp) + kr·d(sp)/dt + kp·e + I − kd·d(meas)/dt (filtered),  clamped to ±out_limit
```
- **Anti-windup:** conditional integration, plus `i_limit`.
- **`hold_i_limit`:** a bounded brake integral, so a parked rover holds on a hill.
- **Feedforward:** drive `kv` (≈ 1/no-load speed) and `ks` (static friction); steer `kr` on
  the setpoint rate.
- **Cos scaling:** the drive target is scaled by cos(steer error), so a wheel doesn't push
  while it's still turning.
- **`steer_release`:** a parked wheel rolls freely while it steers.

## Safety
- **Command timeout:** `swerve_kinematics` commands zero after 0.5 s without `/cmd_vel`.
- **Controller output is u = 0** when the controller is disarmed or e-stopped, when **any
  one** of the 8 joints' feedback is stale (0.2 s), or when setpoints are stale.
- **Dead feedback source:** the adapter stops publishing any joint whose source (EKF,
  Gazebo, Unity) has been silent for `source_timeout` (0.15 s). On the rover this cannot
  catch a dead wheel MCU, because `mobility_can` keeps republishing its last values (Q20,
  Q24): see the pre-test checklist in `docs/ELEC_INTERFACE.md`.
- **Startup guard (real):** `can_adapter` ignores a wheel until its first non-zero encoder
  message, because `mobility_can` publishes zeros before any MCU has answered.
- **Adapter watchdog:** each adapter sends zero 0.25 s after the last `effort_cmd`.
- **Shutdown:** every node sends zero on Ctrl-C (CAN: 3 zero frames).
- **Arming:** the real rover starts disarmed (`/mobility/arm`). Sim domains arm automatically.
- **E-stop:** `/mobility/estop` (std_msgs/Bool) from any publisher. The keyboard `X` and the
  joystick button toggle it.
- **Unity:** the bridge drives only while our command stream is fresh. **F8** forces
  keyboard only, and it never takes over a `TrajectoryRecording`.
- **Still required:** a command watchdog on the elec side. `mobility_can` has none, and
  whether the MCU firmware stops the motors is unknown (OPEN Q2, `docs/ELEC_INTERFACE.md`).

### Caution: slopes the motors cannot climb

A motor that pushes without turning has no back-EMF, so its current is set only by the
load: **stopped half way up a slope, the drive motors carry current in proportion to the
slope for as long as the rover stays there, and they heat up.** This happens when a slope
is too steep for the motors, and also when it is climbable but long enough to spend the
motors' heat budget. With the placeholder motor numbers, 30° needs ~13 A per wheel
against a 10 A continuous rating (real numbers: OPEN Q26).

With `wheel_controller` `stall.enabled: true` (default **off**; branch `dynamic-pid-v1`,
`mobility_bringup/docs/DYNAMIC_PID.md` §7e):

- **Detection, the drive overload alarm.** A wheel that is asked to move, has stopped
  while pushing at its current limit, and is then pushed backwards; or one held in place
  (or crawling at a fraction of its command) above its continuous current with its heat
  budget spent. Tested against false alarms in 396 randomised normal drives (slopes up
  to 25°, hill starts, stop-go, reversals, downhill braking, slip, noise, 20 Hz feedback,
  motor mismatch; 1197 drives over 3 seed sets): **0 false alarms**; 98-99.5 % of real
  overloads caught (`tools/stall_fp_sim.py`). Unity: 0 false alarms in 10 runs; a
  deliberate overload on a 25° ramp was caught and backed down to flat ground. The current
  is *estimated*, so zero false alarms costs a few missed overloads until the battery
  voltage or the motor current is measured (Q26).
- **Response.** The alarm is published on `/mobility/stall` (`"overload"`), as an ERROR
  log line and as an ERROR diagnostic, and the rover **holds** (the guard never limits
  braking, so it is never let roll away). Control goes back to the planner once the drive
  command has been stopped for 0.5 s.
- **Retreat (off by default, 2026-12-05).** With `stall.retreat.enabled: true` the rover
  also **backs down the way it came** (0.1 m/s, steering held) until the motor load drops,
  or 2 m / 20 s, and **never further than the ground it just drove over** under the
  current command. It has no perception of what is behind it, so on the rover any reverse
  motion should come from (or be approved by) the planner / rear perception; keep it off
  there. It is meant for the Unity tests.
- **Parked on a slope, motors overheating (2026-12-05).** A parked hold cannot be cut
  (the rover would roll). When a parked drive holds above its continuous rating with its
  heat budget nearly spent, the rover raises an alarm (ERROR log "PARKED ON A SLOPE, MOTORS
  OVERHEATING", the `mobility/drive_overload` diagnostic, `/mobility/stall` with
  `kind: parked_hot`) and, if the way it last came was downhill, **retraces that path**
  slowly (never further than it just drove, at most 2 m) until the load drops, then holds.
  If retracing would climb, it does not move. The alarm stays until a drive command
  arrives: the operator or planner must move the rover to flatter ground.
- **What autonomy must do:** on an `overload` alarm, **flag that path segment as not
  climbable** and plan around it. Do not re-attempt the same climb: the motors are hot,
  and the next attempt will fail sooner. A dedicated stress signal for the planner may be
  added later; until then `/mobility/stall` is the interface.
- **Limits of this:** the motor current is *estimated* from the motor model (no current
  sensor yet); a slope steeper than the motors can even hold cannot be held by any
  software (it backs down faster than commanded); and a parked rover on a steep slope
  still holds at high current (flagged `hold_hot`, not cut: releasing a hold rolls the
  rover). Whether the gearboxes self-lock or the driver can brake changes all of this
  (Q26).

## Verification status (2026-11-25)
- **`colcon test`:** 43 unit tests pass. They cover kinematics, PID, motor model, a
  closed loop with all 8 PIDs, the steering EKF and wheel-speed estimator, the elec
  command encoding, joystick shaping and key handling.
- **Mock demo:** PASS.
- **Gazebo demo** (headless, `flat.sdf`, the team's rover model): **PASS on all 11 segments**
  under the `ROVER_CONTROLS.md` §12 thresholds. Worst steering p95 is 1.9°.
- **Unity demo** (headless, flat ground, the coupled rover prefab, through ROS-TCP, Unity
  capped at **10 fps** like the editor): default setpoint mode, where our 8 PIDs run in
  Unity's physics step. **PASS on all 11 segments**, worst steering p95 2.4°. The hold
  test also passes: wheels parked at 0°, 43° and 90° move back and forth ≤ 0.07°. When the
  ROS stack stops, control returns to Unity's own keyboard controller. Python and C#
  controllers match exactly (`unity/parity/parity.py`).
- **Real, bench** (`fake_wheels:=true`: the elec message types, 8-bit steering counts,
  20 Hz republished feedback, mock motors): **demo PASS 11/11**, worst steering p95 2.3°,
  with `real.yaml`'s lowered drive gains. The sim drive gains oscillated at that feedback
  rate. Arming, e-stop (zero commands), steering zero calibration and the dryrun
  backend were checked.
- **Not yet tested:**
  - Gazebo slope and obstacle worlds;
  - a real joystick;
  - Unity twist mode, and Unity in the `mars_1` scene with the GUI;
  - anything on the real rover.

## Known issues
- **Unity `unity_control:=effort` without lockstep oscillates in the editor** (~10 fps puts
  ~100 ms of delay in the loop). Use `lockstep:=true` (2026-11-28: demo PASS at 10 and 30 fps
  with Unity's own gains).
- After `ros2 launch` stops, the Gazebo server from `rover_sim.launch.py` sometimes
  survives SIGINT. Clean up with `pkill -f "^gz sim "`.
- Real-rover gains: steering uses the sim gains, drive gains are lowered for the elec
  side's 20 Hz feedback (bench-tested only). They need tuning on the rover (OPEN Q15).
- Unity publishes no `/clock`, so `use_sim_time` stays false there.

## More documentation
- [NODES.md](NODES.md): what the launch file starts, what each node does every tick, the
  start-up timeline and the shutdown order.
- [OPEN_QUESTIONS.md](OPEN_QUESTIONS.md): hardware and team answers needed, Q1–Q21.
- [mobility_bringup/docs/UNITY_BRIDGE.md](mobility_bringup/docs/UNITY_BRIDGE.md): the
  Unity bridge, its hand-over rules, motor model and gains.
- [mobility_bringup/docs/ELEC_INTERFACE.md](mobility_bringup/docs/ELEC_INTERFACE.md): how
  the real rover connects to the elec subdivision's CAN nodes, the message types, and
  the bench test.
- [mobility_bringup/docs/TEAM_EKF.md](mobility_bringup/docs/TEAM_EKF.md): the team's
  localisation EKF, its sensors in Gazebo, the Unity IMU, and running the EKF on Unity.
- [CHANGES_TEAM_EKF.md](CHANGES_TEAM_EKF.md): change note for the 2026-12-02 IMU/EKF work
  (files, reasons, advised changes in the team repo and ROS_unity, commit messages).
