# Change note (2026-12-02): Unity IMU + the team's EKF on Unity

For anyone who already merged an earlier ros_mobility or ROS_unity into their own repo:
this lists exactly what changed, why, what happens now, and what we advise changing in the
other repositories. Design and test details: [mobility_bringup/docs/TEAM_EKF.md](mobility_bringup/docs/TEAM_EKF.md).

Base versions: ros_mobility `main` 1a7ad27, ROS_unity `main` e30ab41, team repo
ROS2_Autonomous_2026_27 `origin/main` 680c74d.

## 1. Why

The team's localisation EKF (`rover_ekf`, robot_localization) was only runnable in Gazebo.
Unity had no usable IMU, and the EKF's launch file is wired to Gazebo's `/joint_states`.
Goal: run the team's EKF on Unity **unchanged** (same nodes, same configs, same topic and
message formats from the wheel relays on), and later on the real rover.

## 2. What the EKF needs (unchanged, from the team repo)

- 4 wheels: steer angle + drive rate per wheel (8 joint encoders) through
  `steer_wheel_splitter` -> 4× `steer_wheel_relay` -> `wheel_body_velocity`.
- 1 IMU on `/imu/data` (`imu_link`, 100 Hz) through `covariance_relay` -> `/imu_relay`
  (roll, pitch and the angular rates are fused; yaw and acceleration are not).
- GPS is wired (`use_gps:=true`); nothing in Gazebo publishes `/gps/fix`. Unity: section 9.
- Covariances are set by the team's nodes (wheel relays, `covariance_relay`), not by us.

## 3. Changes in ros_mobility (this repo)

No mobility code changed: adapters, controller, kinematics, messages and configs are as in
1a7ad27. Unit tests: 61 pass.

| File | | What and why |
|---|---|---|
| `mobility_bringup/launch/team_ekf.launch.py` | new | Starts the team's nodes with the team's configs, as `rover_bringup/ekf_rover_gazebo.launch.py` does, with 3 differences: the splitter reads `/mobility/joint_states` (remap of `/joint_states`), both wheel nodes get our kinematics file, and it publishes the static TF `base_footprint -> imu_link` (0, 0, 0.5225 m), which robot_state_publisher provides in Gazebo. Stops with a clear error if the wrong `rover_ekf` is sourced (section 6). |
| `mobility_bringup/config/team_ekf_kinematics.yaml` | new | Same layout as `rover_gazebo/config/rover_kinematics.yaml`, with our joint names (`fl_steer`, `fl_drive`, …) and signs +1 (our feedback is already in body convention). Wheel stations = `config/geometry.yaml`. |
| `mobility_bringup/docs/TEAM_EKF.md` | new | What the EKF fuses, sensor placements in the Gazebo model, the Unity IMU, how to run, results, findings. |
| `tools/check_team_ekf.py` | new | Judges the IMU and the EKF against Unity's ground truth (`/odom`), including two references independent of Unity's angular velocity. |
| `unity/Assets/Scripts/CoupledDiff/RoverImu.cs` (+ `.meta`) | new | Reference copy of the new Unity script (section 4). |
| `unity/Assets/Scripts/CoupledDiff/MobilityBridge.cs` | modified | Reference copy of the Unity change (section 4). |
| `unity/sync_from_unity.sh` | modified | Also copies `RoverImu.cs`. |
| `README.md`, `mobility_bringup/docs/UNITY_BRIDGE.md` | modified | Links to the new docs. |

## 4. Changes in ROS_unity (the Unity project, source of truth for the C# files)

| File | | What and why |
|---|---|---|
| `unity/Assets/Scripts/CoupledDiff/RoverImu.cs` (+ `.meta`) | new | The rover's IMU, modelled on Gazebo's: `/imu/data`, `imu_link`, 100 Hz of physics time, centred 0.20 m below the chassis origin (0.52 m above the ground), Gazebo's noise and bias. Converts to ROS conventions (right-handed; angular velocity negated, as ROS-TCP's `FLU.ConvertAngularVelocityFromRUF` does). Also publishes ground truth `/odom` (like Gazebo's OdometryPublisher; not fused). Auto-attaches to the rover at scene load; no scene or prefab change. |
| `unity/Assets/Scripts/CoupledDiff/MobilityBridge.cs` | modified, +16 lines | Adds `PhysicsTimeNow` (the physics clock MobilityBridge stamps with; in lockstep = ROS `/clock`) and `ToTimeMsg`, so the IMU and the joint states share one timeline. No existing behaviour changes. |

Not changed: `RoverDriveController.cs`, scenes, prefabs, `MobilityPid.cs`, the old
`Assets/Scripts/imu.cs` (unused: not in `mars_1`; do not revive it, see TEAM_EKF.md §3).

## 5. What happens now

```
Unity: MobilityBridge -> /unity/joint_states        RoverImu -> /imu/data, /odom (truth)
ROS:   unity_adapter (lockstep, link emulator) -> /mobility/wheel_feedback (our controller)
                                               -> /mobility/joint_states   (JointState mirror)
team_ekf.launch.py (team nodes):
  /mobility/joint_states -> steer_wheel_splitter -> /wheel_xx/steer_encoder -> steer_wheel_relay ×4
       -> /wheel_xx/odom_relayed -> ekf_filter_node      -> wheel_body_velocity -> /wheel_odom/body -> ekf
  /imu/data -> covariance_relay -> /imu_relay -> ekf_filter_node
  ekf_filter_node -> /odometry/filtered, TF odom -> base_footprint
```
Run (Unity must be in lockstep, which gives ROS a clock):
```bash
source /opt/ros/jazzy/setup.bash
source ~/ROS_unity/ros_ws/install/setup.bash
source ~/ROS2_Autnomous_Mrt/ROS2_Autonomous_2026_27/install/setup.bash   # AFTER ROS_unity (section 6)
source ~/ros_mobility/install/setup.bash
ros2 launch mobility_bringup mobility.launch.py domain:=unity unity_control:=effort lockstep:=true input:=keyboard
ros2 launch mobility_bringup team_ekf.launch.py        # second terminal, same sourcing
```
Results (Unity lockstep 30 fps, demo drive, 3 runs): IMU 100 Hz, yaw-rate sign and scale
confirmed independently (correlation 0.997, gain 0.997 against the true heading's rate),
gravity +9.81 at rest; EKF position error 2.1–4.0 % of the distance driven (Gazebo: 2.8 %).
Roll/pitch signs on a slope are not tested yet (flat ground only).

## 6. Advised changes in the other repositories (not made by us)

### Team repo ROS2_Autonomous_2026_27: make `ekf_rover_gazebo.launch.py` domain-independent
Today it hard-codes Gazebo's `/joint_states` and `rover_gazebo/config/rover_kinematics.yaml`,
and relies on robot_state_publisher for `imu_link`. That is why ros_mobility carries its own
copy of the node list (`team_ekf.launch.py`), which has to be updated by hand whenever the
team changes theirs. Three launch arguments would remove the copy:

```python
DeclareLaunchArgument('joint_states_topic', default_value='/joint_states'),
DeclareLaunchArgument('kinematics_file', default_value=kinematics_file),   # rover_gazebo's
DeclareLaunchArgument('imu_tf', default_value='false',
                      description='publish base_footprint -> imu_link (no robot_state_publisher)'),
DeclareLaunchArgument('imu_height', default_value='0.5225'),

# steer_wheel_splitter and wheel_body_velocity:
parameters=[..., {'kinematics_file': LaunchConfiguration('kinematics_file')}],
remappings=[('/joint_states', LaunchConfiguration('joint_states_topic'))],   # splitter only

Node(package='tf2_ros', executable='static_transform_publisher', name='imu_static_tf',
     arguments=['--z', LaunchConfiguration('imu_height'), '--frame-id', 'base_footprint',
                '--child-frame-id', 'imu_link'],
     parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('imu_tf'))),
```
Then `team_ekf.launch.py` shrinks to an include with `joint_states_topic:=/mobility/joint_states
kinematics_file:=<ros_mobility>/config/team_ekf_kinematics.yaml imu_tf:=true use_imu:=true`,
and the same launch serves Gazebo, Unity and the real rover.

Also seen while testing (same in Gazebo and Unity, details in TEAM_EKF.md §4):
- **Yaw drifts 5–7° in 45 s** although the gyro is near perfect: the wheel-fitted yaw rate
  (`/wheel_odom/body`) is fused with about the same weight as the gyro and is wrong whenever
  wheels scrub. Weight the gyro more, or skip odom4's yaw rate when `use_imu:=true`.
- **CPU load:** the Python splitter handles Gazebo's 1 kHz `/joint_states`; with the EKF
  chain running our Gazebo demo failed in every segment, without it it passed. Lower the
  `joint_state_broadcaster` rate (100 Hz is plenty, the EKF runs at 50 Hz).
- Possibly worth checking: the splitter skips a sample when `dt < MIN_DT` (0.01 s), so a
  stream at exactly 100 Hz may be halved by float rounding of the stamps. Not measured.

### ROS_unity: rename the dummy `rover_ekf` in `ros_ws/src`
`~/ROS_unity/ros_ws/src/rover_ekf` (dummy IMU/odom publishers) has the same package name as
the team's real `rover_ekf`. Whichever workspace is sourced last wins; with the dummy one,
`team_ekf.launch.py` stops with an error. Renaming it (e.g. `rover_ekf_dummy`) removes the
trap; until then, source the team workspace after ROS_unity's.

## 7. Branches

Made on `main` (commit 6800d37) and ported to `pid_auto` with the same files. On `pid_auto`
`unity/sync_from_unity.sh` also copies `MobilityPid.cs` every time (this branch's PID is the
extended one the Unity project holds); on `main` it does so only with `SYNC_PID=1`. The
autotune parts of `pid_auto` are untouched by this change.

## 8. Suggested commit messages

ros_mobility:
```
Run the team's rover_ekf on Unity: launch, kinematics, IMU copy, checker, docs

- team_ekf.launch.py: the team's EKF nodes/configs on /mobility/joint_states
  (+ our kinematics file, static TF base_footprint -> imu_link)
- config/team_ekf_kinematics.yaml: our joint names, signs +1, same stations
- tools/check_team_ekf.py: IMU and EKF vs Unity ground truth
- unity/: copies of RoverImu.cs and MobilityBridge.cs (PhysicsTimeNow)
- docs/TEAM_EKF.md, CHANGES_TEAM_EKF.md: sensors, results, advised team-side changes
No mobility code changed.
```
ROS_unity:
```
Add RoverImu (Gazebo-equivalent IMU + ground-truth /odom) for the team's EKF

- RoverImu.cs: /imu/data (imu_link, 100 Hz physics time, Gazebo mount and noise,
  ROS conventions) and ground truth /odom; auto-attaches to the rover
- MobilityBridge.cs: PhysicsTimeNow + ToTimeMsg (shared physics clock), no behaviour change
- README: IMU section, sourcing order (dummy rover_ekf in ros_ws)
```

## 9. Addendum (2026-12-03): GPS on Unity

Design, config keys and results: [TEAM_EKF.md §5](mobility_bringup/docs/TEAM_EKF.md#5-gps-added-2026-12-03).
Short version: a simulated receiver turns Unity's ground-truth pose into `/gps/fix`, so the
team's navsat_transform and `ekf_rover_gazebo_gps.yaml` run unchanged. Datum, north
(Unity +z), antenna, heading offset and receiver model (`rtk` | `standard` | `perfect`)
live in `config/gps.yaml`. RTK keeps the EKF within a few cm (2.6 cm RMS); plain GPS
(~1.5 m) is worse than no GPS over short runs.

| Repo | File | | What |
|---|---|---|---|
| ros_mobility | `mobility_bringup/config/gps.yaml` | new | datum, north axis, heading offset, antenna, receiver modes |
| ros_mobility | `mobility_core/mobility_core/gnss.py`, `test/test_gnss.py` | new | ENU <-> lat/lon, north/yaw_offset, noise model; 14 tests |
| ros_mobility | `mobility_ros/mobility_ros/gps_sim.py` (+ `setup.py` entry, `package.xml` python3-yaml) | new | the simulated receiver |
| ros_mobility | `mobility_bringup/launch/team_ekf.launch.py` | modified | `use_gps`, `gps_mode`, `gps_source`, `gps_config`: navsat_transform, antenna TF, gps_sim |
| ros_mobility | `tools/check_team_ekf.py` | modified | GPS rate/sigma, `/odometry/gps` vs truth, track rotation, EKF position error over the run |
| ros_mobility | `mobility_bringup/docs/TEAM_EKF.md`, this file, `unity/.../RoverImu.cs` | modified | docs, reference copy |
| ROS_unity | `unity/Assets/Scripts/CoupledDiff/RoverImu.cs` | modified, +22 lines | also publishes `/unity/base_pose` (ground-truth pose in Unity's world, ROS axes) |

Advised for the team repo: nothing required. `navsat_transform.yaml` has `yaw_offset: 0`,
which is only right for an IMU whose yaw is 0 facing east; our launch overrides it from
`gps.yaml`. For the real rover, set it for the actual IMU/INS.

Commit messages:
```
GPS for the team's EKF on Unity: gps_sim, gps.yaml, navsat in team_ekf.launch.py

- config/gps.yaml: datum, Unity north axis, heading offset, antenna, receiver modes
  (rtk | standard | perfect)
- mobility_core/gnss.py (+ tests): ENU <-> lat/lon, yaw_offset, noise model
- gps_sim: Unity /unity/base_pose -> /gps/fix (NavSatFix)
- team_ekf.launch.py: use_gps, gps_mode, gps_source, gps_config
- check_team_ekf.py: GPS checks; docs TEAM_EKF.md §5
```
```
RoverImu: also publish /unity/base_pose (ground-truth world pose for the GPS simulator)
```
