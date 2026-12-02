# Unity ↔ mobility bridge (MobilityBridge)

**Status (2026-11-25):** setpoint mode, the default, runs our 8 PID loops **inside Unity's
physics step**. Headless at **10 fps** (the editor's real rate in `mars_1`), the
acceptance drive passes 11/11, worst steering p95 2.4°.

**Why it changed.** Over ROS-TCP, Unity only handles ROS messages once per rendered
frame. At 10 fps that put about 100 ms of delay inside the control loop, plus 20 physics
steps run back to back on each stale command, so the steering oscillated in the editor.
Now:
- ROS sends setpoints, gains and an enable flag;
- Unity closes the loop every physics step (5 ms), like its own mode 5;
- the frame delay only affects how fast a new *command* arrives, never stability.

## Where the code lives
The Unity project is `~/ROS_unity/unity`. A reference copy of the files is in this repo
under [`unity/`](../../unity).

| File | What it is |
|---|---|
| `Assets/Scripts/CoupledDiff/MobilityBridge.cs` | **New.** The bridge itself. |
| `Assets/Scripts/CoupledDiff/MobilityPid.cs` | **New.** A line-for-line C# port of `mobility_core/pid.py` + `controller.py`, plain C# with no Unity API. `unity/parity/parity.py` runs both versions on 4000 identical steps and requires identical outputs (currently a difference of exactly 0). **Run it after changing either side.** |
| `Assets/Scripts/CoupledDiff/RoverDriveController.cs` | **Two small additions**: `ResyncFromMeasured()` and `WheelRadiusScale(i)`. Nothing else changed. The original is in `Backups/controls_2026-11-24/`. |
| `Tools/MobilityBridgeTest/` | The headless end-to-end test. It is outside `Assets`, so it never ends up in a build. |

No prefab, scene or ProjectSettings file changed. The bridge attaches itself at Play to
every object with a `RoverDriveController`, through `RuntimeInitializeOnLoadMethod`.

## When the bridge drives, and when the keyboard does
Unity behaves exactly as before **unless** the ros_mobility stack is actively commanding
the rover. ROS drives only while **all** of these hold:
1. `enableRosControl` is ticked (the default);
2. a command arrived less than `streamTimeout` (0.5 s, real time) ago;
3. "keyboard only" is not latched (toggle it with **F8**);
4. `RoverDriveController.useKeyboard` is on. `TrajectoryRecording` turns it off, so an
   automated recording is never taken over.

If any of these stops holding, the bridge does the following:
- zeros the torques;
- resyncs `RoverDriveController` from the measured joints (so nothing snaps);
- re-enables `RoverDriveController`, which brakes the rover to a stop and hands back to the
  keyboard.

The ROS connection being up is not enough. `CameraPublisher` already connects in
`mars_1`, so the bridge waits for an actual command stream.

**Recording without ROS:** nothing changes. Recording *while* the ROS stack runs: press
F8 first, or untick `enableRosControl`.

### Who is driving right now?
There are two different keyboards:
- **The "Rover teleop" window** (ROS, `input:=keyboard`) drives through our PIDs. It moves
  the Unity rover **only while the bridge is engaged**.
- **WASD in Unity's Game view** is the old `RoverDriveController`. It works whenever the
  bridge is **not** engaged, and is ignored while ROS drives (F8 gets it back).

| Unity console | ROS terminal (`unity_adapter`) | Meaning |
|---|---|---|
| `not connected to the ROS endpoint` | `no /unity/joint_states from Unity …` every 5 s | Unity and ROS aren't talking. Old controls drive. Start the launch, then press Play, and check that the ROS HUD (top-left of the Game view) is green. |
| `connected, but no commands … yet` | — | The endpoint is up, but ros_mobility isn't running with `domain:=unity`. |
| `controller gains from ROS: …` then `ROS driving (Setpoint: our 8 PIDs run in Unity …)` | `Unity MobilityBridge connected …` | **Our stack drives.** Use the teleop window; Unity's WASD is ignored. |
| `setpoints arriving but no gains … yet` | — | ROS was launched with `unity_control:=effort`, or an old launch file is in use. |
| `back to keyboard: …` | `Unity joint states stopped` | Handed back to the old controls. |

## Control modes
`rosControl` in the inspector is **Auto** by default: the bridge picks the mode from what
ROS sends. Twist is the only mode you have to choose by hand.

| | **Setpoint** (default) | **Effort** | **Twist** |
|---|---|---|---|
| ROS launch | `domain:=unity` | `domain:=unity unity_control:=effort` | `domain:=unity unity_control:=twist` |
| ROS runs | teleop, kinematics, `wheel_controller` **remote** (gains + arm/e-stop/stale state machine), adapter (feedback) | everything, including the 8 PIDs | teleop only |
| ROS sends | `/mobility/wheel_setpoints`, `/mobility/controller_config` (gains, JSON), `/mobility/controller_enable` | `/unity/effort_cmd` (u × 8) | `/cmd_vel`, `/mobility/steer_mode` |
| Loop runs | **in Unity, every physics step** (MobilityPid.cs) → motor model | in ROS → u over TCP → motor model | Unity's own servos |
| Stable in the editor (~10 fps)? | **yes** | no (fine only at high fps, e.g. headless) | yes |

Safety stays with ROS in setpoint mode. Unity outputs u = 0 unless `wheel_controller` says
`running` (armed, no e-stop, fresh feedback and setpoints). Unity also listens to
`/mobility/estop` directly.

The steering setpoint is carried forward along its rate between messages (at most 0.15 s),
so a frame's burst of physics steps doesn't see a frozen ramp. While it drives, the bridge
publishes `/unity/controller_state` (the setpoints the loops used, and u) at the same
physics instant as the joint states. `demo:=true` grades against it, so the TCP delay
isn't counted as tracking error.

### The motor model (setpoint and effort modes) runs inside Unity
At every physics step (200 Hz, set by `RoverSolverSettings`), the bridge does what a PWM
driver does to a real motor:
```
torque = G·kt·(u·V − ke·G·ω)/R
  u part:        jointForce = G·kt·V·u/R            (clamped to max torque)
  back-EMF part: ArticulationDrive.damping = G²·kt·ke/R   (PhysX solves this implicitly)
```
Running back-EMF as drive damping keeps the loop stable, even though ROS commands arrive
only about every 10 ms. It's the same trick Unity's own mode 5 uses. The steering joints
also get the URDF friction (0.5 N·m Coulomb, 1.0 N·m·s/rad viscous). The motor constants
are inspector fields and must match `unity.yaml` (V 24, kt = ke = 0.03, R 0.5, G 100 steer
and 50 drive).

## Topics

| Topic | Type | Direction | Content |
|---|---|---|---|
| `/unity/joint_states` | `sensor_msgs/JointState` | Unity → ROS, 100 Hz, while connected | Names `fl_steer … br_drive`. Values are **already canonical**: rad and rad/s, steer + left, drive + forward. Signs come from `RoverDriveController`'s own axis calibration. Wheel speed is scaled by each wheel's relative collider radius (`compensateWheelRadii`). |
| `/unity/effort_cmd` | `std_msgs/Float64MultiArray` | ROS → Unity | 8 × u: steer FL FR BL BR, then drive FL FR BL BR |
| `/cmd_vel`, `/mobility/steer_mode` | TwistStamped, String | ROS → Unity | Twist mode only |

Because the values are already canonical, every `sign` in `unity.yaml` is +1. There is
nothing to verify by hand.

## Gains and results
Unity's wheel hulls are 32-sided convex meshes. They scrub about 20 N·m when steering, so
`unity.yaml` uses Unity's own tuned mode-5 steering gains, converted to duty:
800/150/6 N·m ÷ 144 N·m stall gives kp 5.5, ki 1.0, kd 0.04, with kr 0.15. The drive gains
are the Gazebo ones. ROS sends them to Unity; they are not duplicated in C#.

**Headless at 10 fps** (the editor's measured rate), setpoint mode, defaults:

| test | result |
|---|---|
| `demo:=true` (11 segments: forward, arc, reverse, stop, crab ×2, explicit ×3, final stop) | **PASS**. Worst steering p95 2.4° (explicit_aim); driving segments 0.3–1.3°. |
| hold test (`scripted_drive.sequence: hold`: parked 10 s each at 0°, about 43° and about 90°) | **PASS**. Back-and-forth steering at rest: 0.00° / 0.07° / 0.01° (limit 0.5°). |

The same gains in **effort** mode, where the loop runs over TCP, oscillated: at 30 fps the
steering error was 21–30°. That oscillation is what the editor showed on 2026-11-24.

**Radius compensation:** each wheel's speed is scaled by its relative collider radius,
because the front hulls are about 1 % larger. This cut the crab yaw drift from ±0.10 to
about 0.02 rad/s.

## Running it
```zsh
# terminal 1: ROS (needs the endpoint workspace)
source /opt/ros/jazzy/setup.zsh
source ~/ROS_unity/ros_ws/install/setup.zsh
source ~/ros_mobility/install/setup.zsh
ros2 launch mobility_bringup mobility.launch.py domain:=unity input:=keyboard
# Unity: press Play in mars_1 (before or after). The console shows
#   "[MobilityBridge] controller gains from ROS: ..." then "ROS driving (Setpoint: ...)".
```

Headless acceptance test (a throwaway project; it never opens `mars_1`):
```zsh
FPS=10 ~/ROS_unity/unity/Tools/MobilityBridgeTest/run_bridge_test.sh <tag> [extra_params.yaml] [seconds]
```
- **Always set `FPS`** to the editor's frame rate; the bridge's `loop:` console line shows
  it. Uncapped headless runs at hundreds of fps and hides delay problems, which is how
  the first effort-mode tuning passed headless but jittered in the editor.
- For the hold/jitter test, put `scripted_drive: {ros__parameters: {sequence: hold}}` in
  the extra params file.
- Parity check after changing `pid.py`, `controller.py` or `MobilityPid.cs`:
  `source install/setup.zsh && python3 unity/parity/parity.py`.
- It needs about 1.2 GB free disk. The throwaway project lands in `$WORK`
  (`/tmp/mobility_bridge_test` by default).
- It caps the open-file limit at 4096, because Unity's mono asserts when the limit is huge.

## Not done / open
- **`/clock` is not published**, so `use_sim_time` stays false for Unity. The bridge's
  timeouts use real time.
- **Twist mode** is compile-checked but has not yet been run end to end.
- **Not yet seen in the real editor:** setpoint mode in `mars_1` with the GUI. The
  headless test at 10 fps matches its frame rate, but the terrain differs.
- **Steering at an angle converges slowly at rest** (about 1° over several seconds, the
  integral working against the scrub). That's within spec; raise `steer.ki` if it matters.
- **Unity's mode 5 (`ExplicitPidController`)** is left as is: keyboard mode 5 still uses it.
  Retire it once the bridge has been used for a while.

## Lockstep (effort mode), 2026-11-28

`ros2 launch mobility_bringup mobility.launch.py domain:=unity unity_control:=effort lockstep:=true [link:=rover|rover_now]`

**Why.** In plain effort mode the loop runs ROS → TCP → Unity, and Unity only exchanges
messages once per *rendered frame* and runs its physics steps in a burst per frame. At 10 fps
that is 100+ ms of bursty delay inside every PID loop, set by the GPU and the scene rather
than by anything that resembles the rover. Lockstep removes Unity's timing completely, and the
link emulator then adds the rover's link back on purpose.

**How one exchange goes:**
```
Unity  : publish /unity/joint_states, stamped with physics time t        (then WAIT)
adapter: /clock = t  ->  link emulator (sample? delay? drop?)  ->  /mobility/wheel_feedback
         (+ JointState mirror; header.stamp = arrival t, module sample_time = emulated sample time)
controller (sync_to_feedback, use_sim_time): one u per feedback, stamped like the feedback
adapter: command delay  ->  /unity/step_cmd [t, duration, u x8]
Unity  : `duration` of physics steps with that u (Physics.simulationMode = Script), publish, wait
```
- Unity side (`MobilityBridge.cs`): engages lockstep when `/unity/step_cmd` arrives; runs as many
  exchanges per frame as fit in `lockstepFrameBudget` (pumps ROS-TCP's queue itself); calls
  the rover's own per-step scripts (`RockerDifferentialCoupler.FixedUpdate`) before each
  `Physics.Simulate`; re-sends its state if no answer within 0.25 s; hands back to the
  keyboard when answers stop (0.5 s). `RoverDriveController` is untouched.
- ROS side (`unity_adapter` with `lockstep: true`): owns `/clock`, the link emulator
  (`mobility_core/link_emulator.py`) and the watchdog (on Unity's clock). The launch sets
  `use_sim_time` for all nodes except the adapter and `sync_to_feedback` on the controller.
- Endpoint: the launch now starts `mobility_hw/unity_endpoint` = the stock ROS-TCP server with
  `TCP_NODELAY` and `TCP_QUICKACK`. Without that, Nagle + delayed ACK made every exchange wait
  ~38 ms (26 vs 520 exchanges/s measured).

**Link presets** (`config/link_<name>.yaml`, all values in `unity_adapter.link.*`):

| preset | feedback | command | sensor model |
|---|---|---|---|
| (empty) | every 10 ms, no delay | no delay | ideal |
| `rover` (target: mobility_can publishes on receive) | 55 Hz, +4..8 ms | +4..8 ms | 12-bit steer, drive speed from counts |
| `rover_now` (today: 20 Hz re-publish) | 20 Hz, +4..26 ms | +4..8 ms | 8-bit steer, drive speed from counts |

The preset numbers are provisional until the bench measures them (`tools/autotune_link.py`).
Randomness (jitter, drops, noise) is seeded and keyed to sim time, so it repeats exactly.

**Results (headless, flat ground, Unity gains kp 5.5, `tools/run_lockstep_batch.sh`):**

| run | real-time factor | demo | worst steer p95 |
|---|---|---|---|
| zero link, 10 fps (run a / b) | 0.60x | FAIL 3.23° / PASS 2.81° (`explicit_aim`, limit 3°) | 3.2 / 2.8° |
| zero link, 30 fps | 1.08x | PASS | 3.0° |
| `rover`, 10 fps | 0.39x | PASS | 2.8° |
| `rover_now`, 10 fps | 0.51x | FAIL (`explicit_aim` 3.27°) | 3.3° |
| (before: effort without lockstep, 30 fps) | 1x | FAIL, 21-30° oscillation | |

- Frame rate no longer changes the result (10 vs 30 fps agree within ~0.2° per segment).
- Not bit-identical run to run (~0.1-0.4° per segment): setpoint/grader nodes run on sim-time
  timers that race the feedback on each clock tick. `explicit_aim` sits on its 3° limit.
- Speed: at 10 fps only `lockstepFrameBudget` (50 ms) of each 100 ms frame steps physics;
  raise it for headless runs. It slows down, never speeds up the physics.

**Autotune on `link:=rover` (10 fps):** drive fits are now clean (R² 1.00, delay 10 ms, all 4
wheels agree; before lockstep Unity drive data was unusable). Steer: 2 accepted (R² 0.83/0.89),
2 refused by the tau consistency check (tau 6-21 ms < 3 samples, the known open item).
Drive verification failed and rolled back: the tuned gains halved overshoot (0.56 → 0.35) but
both old and new gains show ~25 speed sign flips. That is the faceted wheel-hull ripple of the
Unity plant itself (now cleanly separated from the link), i.e. the next item: plant fidelity.

**Effort mode follows the rover's tuning rules:** `config/unity_effort.yaml` (loaded by the
launch for `unity_control:=effort`) turns the autotuner's steer friction push off, as for the
rover. Gains tuned before 2026-11-28 with `kf` > 0 in effort mode should be re-tuned.

**Testing it:** `tools/run_lockstep_test.sh <tag>` (env `FPS`, `LAUNCH`, `WORK`) or
`tools/run_lockstep_batch.sh`; delete `$WORK/project` afterwards (disk).

## IMU and ground truth (`RoverImu.cs`, 2026-12-02)

`RoverImu.cs` auto-attaches next to MobilityBridge and publishes `/imu/data` (Gazebo's IMU:
`imu_link`, 100 Hz, centred 0.52 m above the ground) and ground truth `/odom`, stamped with
`MobilityBridge.PhysicsTimeNow`. With `team_ekf.launch.py` the team's `rover_ekf` runs on
Unity unchanged. Details and results: [TEAM_EKF.md](TEAM_EKF.md).

