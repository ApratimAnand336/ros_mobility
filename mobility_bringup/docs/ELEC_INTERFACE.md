# Real rover: the elec subdivision's mobility interface

**Source:** `rover_elec_ros2_2027-main.zip`, unpacked at `~/rover_elec_ref/rover_elec_ros2_2027-main`
(read 2026-11-25). Our `can_adapter` talks to the elec team's ROS nodes. **It never
opens the CAN bus itself**: their `can_controller` owns it.

## Who runs what on the rover
```
ours:  teleop → swerve_kinematics → wheel_controller (8 PIDs) → can_adapter
                                                                   │ /drive_command  (can_interfaces/DriveCommand)
elec:                                                    mobility_can (heartbeat 10 Hz, per-wheel frames)
                                                                   │ /can_bus_to_controller (CanMessage)
elec:                                                    can_controller (python-can, socketcan, 500 kbit)
                                                                   │ CAN
                                              wheel MCUs FR=1 FL=2 BR=3 BL=4 → PWM/DIR → SmartElex 30D
feedback:  MCUs → can_controller → /can_messages_received → mobility_can
           → /encoder_data_{FL,FR,BL,BR} (MobilityData{FL..}), /sensor_check_{fl..}, /ls_{fl..}
           → can_adapter (steering EKF, wheel speed) → /mobility/wheel_feedback
                                                       (+ /mobility/joint_states mirror)
```
- **Our stack replaces the elec `rover_mobility/mobility_node`.** That node holds their
  kinematics ("VroomVroom"), the per-wheel steering EKF and their PIDs. Don't run both:
  both publish `/drive_command`.
- **Their steering EKF now lives in our adapter**, as `mobility_core/estimators.py`
  `SteerEstimator`. It has the same model, the same H and the same noise values, and the
  same rule that a sensor reported down is dropped. Two changes: it works in rad (their
  version mixes degrees and counts, finding #5 of their own review), and the PID is our
  `wheel_controller`.
- **Start the elec side:** `ros2 run can_controller can_controller` and
  `ros2 run can_controller mobility_can`. Check that `can_controller.py` says
  `channel = "can0"` (the zip has `vcan0` hard-coded).
- **Then start ours:** `ros2 launch mobility_bringup mobility.launch.py domain:=real input:=joy`.
  Source both workspaces first (ours needs `can_interfaces`).

## Messages and topics (from the elec code)

| Topic | Type | Direction | Content |
|---|---|---|---|
| `/drive_command` | `can_interfaces/DriveCommand` | ours → mobility_can | `bool[] drive_direction`, `int32[] drive_pwm`, `bool[] explicit_direction`, `int32[] explicit_pwm`. 4 entries each, **index i goes to node [FR, FL, BR, BL][i]**. Direction True = positive duty. pwm = \|duty\| × 127. |
| `/encoder_data_FL` (FR, BL, BR) | `can_interfaces/MobilityDataFL` (…) | mobility_can → ours, 20 Hz | `int32 explicit_mag_fl` (8-bit magnetic angle), `explicit_quad_fl` (steering quadrature), `explicit_imu_fl` (steering rate), `drive_quad_fl` (drive counter, signed 16-bit) |
| `/sensor_check_fl` (…) | `std_msgs/Int8MultiArray` | mobility_can → ours, 20 Hz | `[mag_ok, imu_ok]`, 1 = OK. A sensor that is down is dropped from the EKF. |
| `/ls_fl` (…) | `std_msgs/Int8MultiArray` | mobility_can → ours, on change | `[switch, reserved]`: logged, reserved for homing |

CAN frames, for reading `candump` (`arbitration_id.py`, `mobility_can.py`):
- standard 11-bit IDs, **id = node << 5 | msgtype**, little-endian;
- msgtype 8 `drive_pwm` and 7 `explicit_pwm`: `[direction 0/1, pwm]`;
- 0 `motor_data`: `int16 steer quad, int16 drive quad, int16 steer current, int16 drive current`;
- 1 `sensor_data`: `int16 mag, u8 imu_ok, int16 imu, u8 mag_ok`;
- 10 `limit_switch`: `[ls1, ls2]`;
- 2 heartbeat (PC → node `[a+i, b+i]`) and 6 reply (`uint16 a+b+2i`), every 100 ms.
  `mobility_can` only logs a missing reply. It publishes no topic and doesn't stop the motors.

## What the adapter does with it (`mobility_hw/can_adapter.py`)
- **Steering angle.** mag and quad counts minus the per-wheel zero offset, converted
  with `steer.mag_counts_per_rev` / `quad_counts_per_rev` to rad. imu × `steer.imu_scale`
  gives rad/s. All three go to `SteerEstimator` every tick (100 Hz predict, update when a
  message arrived). Its output is θ and θ̇.
- **Wheel speed.** The drive counter is unwrapped (rollover-safe) and differenced over
  `drive.velocity_window` (0.1 s), then × 2π / `drive.ticks_per_rev`.
- **Signs.** `joints.<joint>.sign` (encoder → our convention: steer + = left, drive +
  = forward) and `cmd_sign` (motor wiring). They are checked on a test stand (Q4, Q5).
- **Commands.** `shape_duty` (deadband lift, `max_duty` cap) → `(direction, pwm)`. Zeros
  are sent on e-stop, disarm, controller silence and shutdown (3×).
- **Startup guard** (`startup_guard: true`). `mobility_can` publishes zeros before any
  MCU frame arrives; a wheel is ignored until its first message with a non-zero raw field
  (details and the edge case in [WHEEL_FEEDBACK.md](WHEEL_FEEDBACK.md) §8).
- **Feedback out.** `mobility_msgs/WheelFeedback`: θ, θ̇, ω, the unwrapped drive angle,
  the EKF angle variance, the applied u, mag/imu health (`/sensor_check_*`) and the limit
  switch (`/ls_*`), plus *_NEW flags (set on the ticks where a message arrived). See
  [WHEEL_FEEDBACK.md](WHEEL_FEEDBACK.md).
- **Steering zero.** Point the wheels straight, then run
  `ros2 param set /can_adapter zero_steer all` (or `fl` …). Copy the logged offsets into
  `real.yaml` → `wheels.<w>`.

## Bench test without the rover
```zsh
source ~/rover_elec_ref/ws/install/setup.zsh     # can_interfaces, built from the zip
ros2 launch mobility_bringup mobility.launch.py domain:=real fake_wheels:=true input:=keyboard
ros2 service call /mobility/arm std_srvs/srv/SetBool "{data: true}"
```
`elec_fake_wheels` stands in for the MCUs plus `mobility_can`. It reads `/drive_command`
in the same order, runs the mock motor model, and publishes what the real chain does:
8-bit mag counts, a signed 16-bit drive counter, no timestamps, at 20 Hz, and (since
2026-11-29) all-zero messages for the first `boot_delay` (1 s) like `mobility_can` before
any MCU frame; then the drive counter starts at `initial_drive_count` (1000) so the first
real frame is non-zero (motion unchanged). **Result
2026-11-25:** demo PASS 11/11 with `real.yaml`'s drive gains, worst steering p95 2.3°.
With the sim drive gains (kp 0.3, ki 1.0) the drive loop oscillated at about 3.5 Hz,
because of the 20 Hz refresh. That's why `real.yaml` lowers them.

## Pre-test checklist (feedback chain), before every rover test

`mobility_can` republishes stored values on a timer, so three failures are **invisible to
our software** until the elec side changes (OPEN Q20/Q24). Check them by hand. Run the
stack with the wheels off the ground and the controller **disarmed**.

1. **Every wheel MCU is really answering (dead-MCU check).** A dead MCU keeps "sending"
   its last values, so `feedback_stale` never trips.
   - `mobility_can` logs `Node <id> may be screwed` when a heartbeat fails: there must
     be **none** in its output.
   - Turn each wheel by hand, one at a time: its `/encoder_data_<W>` values must change
     (`ros2 topic echo /encoder_data_FL` …), and only that wheel's.
   - Per wheel: `python3 tools/check_wheel_feedback.py 10` shows `STEER_NEW`/`DRIVE_NEW`
     at about 20 % (20 Hz data on the 100 Hz tick). That only proves messages arrive,
     not that the MCU is alive: the hand test is the real check.
2. **No zero data at startup.** Start `mobility_can` and our stack, then power the wheel
   MCUs (or start with them powered and watch the first seconds):
   - `can_adapter` must log `<w>: first non-zero encoder data after N all-zero msgs` for
     each wheel, and the controller must stay `feedback_stale` until all four did.
   - If a wheel stays in `only all-zero encoder data so far from <w>`: its MCU isn't
     sending, or it really reads all zeros (nudge it). Never just turn `startup_guard` off.
   - Steering angles in `/mobility/wheel_feedback` match the real wheel directions
     (after the zero calibration) before arming.
3. **The EKF is not locked onto stale data.** A repeated message is fused as a new
   measurement, so the EKF can become overconfident about an old angle.
   - Turn a wheel by hand quickly and stop: `steer_position` follows and settles within
     about 0.2 s, with no lag or overshoot that grows over the test.
   - `steer_position_variance` stays roughly constant over a run (it should not shrink
     towards 0 while the wheel is moving).
   - If either fails, raise Q24(a) with elec before closed-loop tests.

Also: `mobility_can`'s heartbeat log and `/sensor_check_*` health go into the message's
`HEALTH_REPORTED`/`MAG_OK`/`IMU_OK` flags, but nothing acts on them yet.

## Known gaps on the elec side (to raise with them)
- **No timestamps; feedback republished at a fixed 20 Hz** (`pubthread`, `sleep(0.05)`).
  A dead MCU keeps sending its last values, so our stale check can't see it. Speed
  estimation also has to use the arrival time. Ask for publish-on-receive with a header
  stamp, plus a heartbeat-status topic. The full list of asks is **OPEN Q24**.
- **Zeros before the first frame**: value arrays start at 0 and are published from
  startup (guarded by our `startup_guard`).
- **Currents decoded but not published** (their TODO #7).
- **No command watchdog in `mobility_can`** (its own TODO #1). We don't know whether the
  MCU firmware stops the motors when commands stop.
- `can_controller` channel is hard-coded `vcan0`.
