# The team's localisation EKF (`rover_ekf`) and its sensors, in Gazebo and Unity

Written 2026-12-02 from ROS2_Autonomous_2026_27 `origin/main` (`680c74d`, includes the
GPS-fusion merge #11). This is the team's *localisation* EKF (robot_localization, body
pose). It is not our per-wheel *steering* EKF (`mobility_core/estimators.py`, inside
`can_adapter`).

## 1. What the EKF fuses

Pipeline default (`rover_bringup/pipeline.launch.py`): `use_imu:=true`, `use_gps:=false`,
no injected wheel noise. One `robot_localization/ekf_node` (`ekf_filter_node`), 50 Hz,
3D when the IMU is on, publishes `/odometry/filtered` and TF `odom -> base_footprint`.

| Input | Type | Built from | Fused | Count |
|---|---|---|---|---|
| `/wheel_{fl,fr,rl,rr}/odom_relayed` (odom0-3) | `nav_msgs/Odometry` | one wheel's steer angle + drive rate: vx = r·ω·cos θ, vy = r·ω·sin θ, vz = 0 | vx, vy, vz | 4 |
| `/wheel_odom/body` (odom4) | `nav_msgs/Odometry` | least-squares rigid-body fit over the 4 wheels | yaw rate only | derived |
| `/imu_relay` (imu0) | `sensor_msgs/Imu` | `/imu/data` with covariances overwritten | roll, pitch, roll rate, pitch rate, yaw rate. Not yaw (no magnetometer), not acceleration | 1 IMU |
| `/odometry/gps` (odom5, `use_gps:=true`) | `nav_msgs/Odometry` | `/gps/fix` (`NavSatFix`) through navsat_transform | x, y | none yet: nothing publishes `/gps/fix` |

**Physical sensors: 8 joint encoders (4 steer angles, 4 drive rates) + 1 IMU.** GPS is
wired but has no source. Gazebo's ground-truth `/odom`, the 3D lidar and the RGBD camera
exist but are not EKF inputs (lidar and camera serve SLAM).

### Data flow in Gazebo (`rover_bringup/ekf_rover_gazebo.launch.py`)
```
joint_state_broadcaster -> /joint_states (1 kHz, raw joint names and signs)
  -> steer_wheel_splitter (100 Hz per wheel) -> /wheel_xx/steer_encoder ["drive" rad/s, "steer" rad]
  -> steer_wheel_relay x4 -> /wheel_xx/odom_relayed -> EKF odom0-3
                          -> wheel_body_velocity -> /wheel_odom/body -> EKF odom4
gz IMU -> /imu/data (100 Hz) -> covariance_relay -> /imu_relay -> EKF imu0
```
Covariances used by the EKF: wheels (m/s)² 0.01 + injected noise² (relay); IMU from
`covariance_relay`: rates and accelerations 0.01, orientation 0.1 / 0.1 / 0.05.

## 2. The sensors in the Gazebo model

Positions converted from `rover_sensors.xacro` (mounted on `chassis_link`, the Y-up CAD
frame) into `base_link` axes (x forward, y left, z up; `base_link` is 0.7225 m above
`base_footprint`/the ground):

| Sensor | Position in base_link | Above ground | Axes | Rate, topic |
|---|---|---|---|---|
| IMU (`imu_link`) | x 0, y 0, z −0.20 m | 0.52 m | = base_link | 100 Hz, `/imu/data` |
| 3D lidar (`lidar3d_link`) | x 0, y 0, z +0.03 m | 0.75 m | = base_link | 5 Hz, 16 × 360, 0.5–30 m |
| RGBD camera (`camera_link`) | x +0.21, y 0, z −0.10 m | 0.62 m | = base_link (+ optical frame) | 15 Hz, 640×360, 90° |

IMU noise (gz-sensors): gyro σ 0.0002 rad/s, bias 5e-5 ± 1e-5; accelerometer σ 0.017
m/s², bias 0.005 ± 0.001.

Wheels (`rover_gazebo/config/rover_kinematics.yaml`): joints `FLE/FRE/BLE/BRE_joint`
(steer, position rad) and `FLD/FRD/BLD/BRD_joint` (drive, velocity rad/s); steer_sign −1
on all, drive_sign +1 except BR −1; stations x ±0.372 (BR −0.371), y ±0.218 m; radius
0.14985 m.

## 3. The same in Unity

### IMU: `RoverImu.cs` (Unity project `Assets/Scripts/CoupledDiff/`, copy in `unity/`)
Auto-attaches to the rover next to MobilityBridge. Matches the Gazebo IMU:
- `/imu/data`, `sensor_msgs/Imu`, frame `imu_link`, 100 Hz of physics time.
- Mounted centred, 0.20 m below the chassis origin; axes = rover axes, which come from
  RoverDriveController (worked out from the wheel positions), not from the chassis
  transform (CAD, Y-up).
- Converted to ROS conventions: Unity is left-handed, so the angular velocity is negated
  (ROS-TCP's own rule, `FLU.ConvertAngularVelocityFromRUF`); orientation is gravity-
  referenced (roll and pitch absolute; yaw relative to Unity's world, not fused);
  acceleration is the specific force (+9.81 on z at rest), lever arm included.
- Gazebo's noise model (white noise + a constant per-axis bias with random sign), seeded.
- Stamped with `MobilityBridge.PhysicsTimeNow`, the same clock as `/unity/joint_states`
  (and ROS `/clock` in lockstep).
- Also publishes ground truth on `/odom` (`nav_msgs/Odometry`, like Gazebo's
  OdometryPublisher): odom = the start position and heading, gravity-levelled. Reference
  only; `covariance_relay` relays it to `/odom_relay` exactly as in Gazebo, nothing fuses it.

The old `Assets/Scripts/imu.cs` is not in `mars_1` (only in the unused prefab "mobility
urdf adaptation 1") and should not be revived: its orientation was not converted to ROS
axes, its yaw rate had the wrong sign, it stamped wall-clock time and it published
`odom -> base_link` on `/tf`, which belongs to the EKF.

### Wheels: our canonical feedback, the team's nodes unchanged
`ros2 launch mobility_bringup team_ekf.launch.py` runs the team's nodes and configs as
Gazebo does (`covariance_relay`, `steer_wheel_splitter`, 4× `steer_wheel_relay`,
`wheel_body_velocity`, `ekf_filter_node` with `ekf_rover_gazebo.yaml` +
`ekf_rover_gazebo_imu.yaml`). The only difference is the splitter's input:
`/mobility/joint_states` (remapped from `/joint_states`) with
`config/team_ekf_kinematics.yaml` (our joint names, signs +1, the same stations). From
`/wheel_xx/steer_encoder` onwards every topic and message is in the Gazebo format. It also
publishes the static TF `base_footprint -> imu_link` (0, 0, 0.5225 m).

So for the IMU: Unity sends the raw IMU, the team's `covariance_relay` packs the
covariances on the ROS side and publishes `/imu_relay`, which the EKF reads, as in Gazebo.

The same launch fits the real rover once an IMU driver publishes `/imu/data`: our
`/mobility/joint_states` is the same in every domain.

### Running it
Unity must run in lockstep, so ROS has a clock (`/clock` = Unity physics time; the EKF
runs with `use_sim_time`):
```zsh
source ~/ROS_unity/ros_ws/install/setup.zsh                               # ROS-TCP endpoint
source ~/ROS2_Autnomous_Mrt/ROS2_Autonomous_2026_27/install/setup.zsh   # rover_ekf: AFTER ROS_unity
source install/setup.zsh
ros2 launch mobility_bringup mobility.launch.py domain:=unity unity_control:=effort lockstep:=true input:=keyboard
ros2 launch mobility_bringup team_ekf.launch.py            # second terminal
python3 tools/check_team_ekf.py 60                          # optional: judge it against /odom
```
The installed `rover_ekf` must be `origin/main` (2026-12-02) or newer: older builds lack the
relay's vz term and the 3D IMU config. `~/ROS_unity/ros_ws` contains a different, dummy
package also named `rover_ekf`; whichever workspace is sourced last wins, so source the
team's after it (`team_ekf.launch.py` stops with an error otherwise). Advised changes for the
team repo and ROS_unity: [CHANGES_TEAM_EKF.md](../../CHANGES_TEAM_EKF.md) §6.

## 4. Results (2026-12-02, headless, flat ground, demo sequence)

`tools/check_team_ekf.py` against ground truth; logs `log/team_ekf_tests/`.

| | Unity lockstep 30 fps (RoverImu + team_ekf.launch.py) | Gazebo (team's own ekf_rover_gazebo.launch.py) |
|---|---|---|
| IMU rate | 100.0 Hz (sim time) | 100.0 Hz |
| gyro z vs d/dt of true yaw (independent of Unity's angular velocity) | correlation +0.997, gain 0.997 | – |
| gyro z vs wheel-fitted yaw rate (independent) | correlation +0.968, RMS difference 0.044 rad/s | – |
| gyro z vs true yaw rate (same source, = noise level) | RMS 0.0002 rad/s | RMS 0.0021 rad/s |
| accel z at rest | +9.814 m/s² | +9.620 m/s² |
| EKF twist error (RMS), 3 runs | vx 0.027–0.030, vy 0.014–0.016 m/s, wz 0.034–0.038 rad/s | vx 0.011, vy 0.020 m/s, wz 0.011 rad/s |
| EKF final position error | 0.25 / 0.27 / 0.45 m after ~11.5 m (2.1–4.0 %) | 0.34 m after 12.0 m (2.8 %) |
| EKF final yaw error | −6.4 / −7.2 / −7.3° | +4.7° |
| demo (our controller) | PASS | FAIL with the EKF running, PASS without (CPU load, below) |

Roll and pitch: IMU minus truth 0.000° in Unity, but that is not an independent test (both
come from the same rover axes), and the ground was flat. The gravity direction is checked
(+9.81 on z at rest); the signs of roll and pitch on a slope are **not tested yet** (needs a
sloped scene, e.g. the Marsyard in `mars_1`). The truth twist comes from the same Unity
angular velocity as the IMU, so the independent rows are the ones that validate the gyro.

Findings about the team's EKF (same in both simulators, not caused by Unity):
- **Yaw drifts several degrees in 45 s although the gyro is almost perfect.** The
  wheel-fitted yaw rate (`/wheel_odom/body`) is fused with a variance similar to the
  gyro's (0.01 each after `covariance_relay`), and it is wrong whenever wheels scrub
  (explicit modes; `wheel_body_velocity`'s docstring says so). Weighting the gyro more, or
  not fusing the wheel yaw rate while the IMU is on, should help. A team decision.
- **CPU load.** The splitter is Python and handles Gazebo's 1 kHz `/joint_states`. With the
  EKF chain running, our Gazebo demo was off in every segment (FAIL on crab_right 3.2°,
  explicit_aim 4.6°); the same run without it passed (worst 1.9°). Throttle the
  joint_state_broadcaster (e.g. 100 Hz) or the splitter's input.
