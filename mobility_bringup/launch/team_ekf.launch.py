"""The team's rover_ekf (ROS2_Autonomous_2026_27) on OUR canonical wheel feedback.

Same nodes, configs and topics as rover_bringup/ekf_rover_gazebo.launch.py, so everything
downstream of the wheels has the Gazebo format; only the wheel input differs:

  Gazebo :  /joint_states (FLE_joint.., raw signs)          -> steer_wheel_splitter -> ...
  here   :  /mobility/joint_states (fl_steer.., body signs)  -> steer_wheel_splitter -> ...
            (kinematics_file = config/team_ekf_kinematics.yaml: our joint names, signs +1)

  steer_wheel_splitter -> /wheel_{fl,fr,rl,rr}/steer_encoder -> steer_wheel_relay x4
      -> /wheel_xx/odom_relayed -> ekf_filter_node (vx, vy, vz)
      -> wheel_body_velocity -> /wheel_odom/body -> ekf_filter_node (yaw rate)
  /imu/data -> covariance_relay -> /imu_relay -> ekf_filter_node (use_imu:=true)
  ekf_filter_node -> /odometry/filtered, TF odom -> base_footprint

Works for any domain whose IMU publishes /imu/data like Gazebo's: Unity (RoverImu.cs, in
lockstep so /clock is Unity physics time) and, later, the real rover. In Gazebo use the
team's own ekf_rover_gazebo.launch.py instead (it reads Gazebo's /joint_states).

Needs the team workspace sourced (rover_ekf, rover_interfaces, rover_gazebo) and
robot_localization. Also publishes the static TF base_footprint -> imu_link (Gazebo:
centred, imu_height 0.5225 m above the ground); set imu_tf:=false if a
robot_state_publisher with the rover URDF already provides it.

  ros2 launch mobility_bringup team_ekf.launch.py [use_imu:=true] [noisy_wheels:=false]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _truthy(v):
    return str(v).lower() in ("true", "1", "yes")


def setup(context):
    a = {k: LaunchConfiguration(k).perform(context) for k in
         ("use_imu", "noisy_wheels", "publish_tf", "use_sim_time", "imu_tf", "imu_height",
          "feedback_topic")}
    ekf_share = get_package_share_directory("rover_ekf")
    cfg = lambda f: os.path.join(ekf_share, "config", f)  # noqa: E731
    if not os.path.isfile(cfg("ekf_rover_gazebo.yaml")) or \
            not os.path.isfile(cfg("ekf_rover_gazebo_imu.yaml")):
        raise RuntimeError(
            f"rover_ekf at {ekf_share} is not the team's ROS2_Autonomous_2026_27 rover_ekf "
            "(origin/main 680c74d or newer). ~/ROS_unity/ros_ws has a different, dummy package "
            "with the same name: source the team workspace AFTER ~/ROS_unity/ros_ws. "
            "See CHANGES_TEAM_EKF.md.")
    kin = os.path.join(get_package_share_directory("mobility_bringup"), "config",
                       "team_ekf_kinematics.yaml")
    wheels = cfg("steer_wheels_noisy.yaml" if _truthy(a["noisy_wheels"]) else "steer_wheels.yaml")
    sim = {"use_sim_time": _truthy(a["use_sim_time"])}

    ekf_params = [cfg("ekf_rover_gazebo.yaml")]
    if _truthy(a["use_imu"]):
        ekf_params.append(cfg("ekf_rover_gazebo_imu.yaml"))
    ekf_params += [sim, {"publish_tf": _truthy(a["publish_tf"])}]

    acts = [
        Node(package="robot_localization", executable="ekf_node", name="ekf_filter_node",
             output="screen", parameters=ekf_params),
        Node(package="rover_ekf", executable="covariance_relay", name="covariance_relay",
             output="screen",
             parameters=[sim, {"odom_topic": "/odom", "imu_topic": "/imu/data"}]),
        Node(package="rover_ekf", executable="steer_wheel_splitter", name="steer_wheel_splitter",
             output="screen", parameters=[wheels, sim, {"kinematics_file": kin}],
             remappings=[("/joint_states", a["feedback_topic"])]),
        Node(package="rover_ekf", executable="wheel_body_velocity", name="wheel_body_velocity",
             output="screen", parameters=[sim, {"kinematics_file": kin}]),
    ]
    for w in ("wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"):
        acts.append(Node(package="rover_ekf", executable="steer_wheel_relay", name=w,
                         output="screen", parameters=[wheels, sim]))
    if _truthy(a["imu_tf"]):
        acts.append(Node(package="tf2_ros", executable="static_transform_publisher",
                         name="imu_static_tf", output="screen", parameters=[sim],
                         arguments=["--x", "0", "--y", "0", "--z", a["imu_height"],
                                    "--frame-id", "base_footprint",
                                    "--child-frame-id", "imu_link"]))
    return acts


def generate_launch_description():
    args = [
        ("use_imu", "true", "fuse the IMU (roll, pitch, rates) from /imu_relay, as the team's "
                            "pipeline does by default"),
        ("noisy_wheels", "false", "rover_ekf's steer_wheels_noisy.yaml (0.5 m/s per wheel)"),
        ("publish_tf", "true", "the filter publishes odom -> base_footprint"),
        ("use_sim_time", "true", "true for Unity lockstep (/clock) and Gazebo"),
        ("imu_tf", "true", "publish static TF base_footprint -> imu_link"),
        ("imu_height", "0.5225", "m, imu_link above base_footprint (Gazebo: 0.7225 - 0.2)"),
        ("feedback_topic", "/mobility/joint_states", "canonical wheel feedback (JointState)"),
    ]
    return LaunchDescription([DeclareLaunchArgument(n, default_value=d, description=t)
                              for n, d, t in args] + [OpaqueFunction(function=setup)])
