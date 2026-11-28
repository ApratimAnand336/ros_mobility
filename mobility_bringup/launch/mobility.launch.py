"""One launch for every domain.

  ros2 launch mobility_bringup mobility.launch.py domain:=mock|gazebo|unity|real \\
       input:=keyboard|joy|none  [include_sim:=true] [demo:=true] [autotune:=true]

Identical core nodes in every domain (swerve_kinematics, wheel_controller,
wheel_odometry, teleop); only the adapter and config/<domain>.yaml change.
Params load in order: geometry.yaml -> common.yaml -> autotune.yaml -> <domain>.yaml
-> extra_params.

autotune:=true runs the PID autotuner instead of swerve_kinematics and teleop (it is the
only setpoint source while it runs), then shuts everything down. Gains that pass are
written to ~/.ros/mobility_autotune/*.yaml; run the demo with them via extra_params:=.
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ADAPTERS = {"mock": "mock_adapter", "gazebo": "gazebo_adapter",
            "unity": "unity_adapter", "real": "can_adapter"}
SIM_TIME = {"mock": False, "gazebo": True, "unity": False, "real": False}
# Unity: set use_sim_time:=true once the MobilityBridge publishes /clock (OPEN Q5).


def _truthy(s):
    return str(s).lower() in ("1", "true", "yes", "on")


def setup(context):
    a = {k: LaunchConfiguration(k).perform(context) for k in
         ("domain", "input", "include_sim", "demo", "publish_odom", "use_sim_time",
          "extra_params", "world", "gui", "keyboard_prefix", "start_endpoint", "ros_ip",
          "unity_control", "fake_wheels", "autotune", "lockstep", "link")}
    domain = a["domain"]
    if domain not in ADAPTERS:
        raise RuntimeError(f"domain must be one of {list(ADAPTERS)}, got '{domain}'")
    share = get_package_share_directory("mobility_bringup")
    cfg = lambda f: os.path.join(share, "config", f)  # noqa: E731
    lockstep = _truthy(a["lockstep"])
    if lockstep and not (domain == "unity" and a["unity_control"] == "effort"):
        raise RuntimeError("lockstep:=true is for domain:=unity unity_control:=effort")
    sim_time = SIM_TIME[domain] if a["use_sim_time"] == "auto" else _truthy(a["use_sim_time"])
    if lockstep:
        sim_time = True     # ROS time = Unity physics time (/clock from unity_adapter)
    params = [cfg("geometry.yaml"), cfg("common.yaml"), cfg("autotune.yaml"),
              cfg(f"{domain}.yaml")]
    if domain == "unity" and a["unity_control"] == "effort":
        # Rover rules for the PC-side loop (friction push off). Node-specific yaml, because a
        # launch dict override (/** wildcard) loses to unity.yaml's autotune: entry.
        params.append(cfg("unity_effort.yaml"))
    link_yaml = None
    if lockstep and a["link"]:
        link_yaml = a["link"] if os.path.sep in a["link"] or a["link"].endswith(".yaml") \
            else cfg(f"link_{a['link']}.yaml")
        if not os.path.isfile(link_yaml):
            raise RuntimeError(f"link preset not found: {link_yaml}")
        params.append(link_yaml)
    if a["extra_params"]:
        params.append(a["extra_params"])
    p = params + [{"use_sim_time": sim_time}]

    acts = [LogInfo(msg=f"[mobility] domain={domain} input={a['input']} "
                        f"use_sim_time={sim_time}"
                        + (f" LOCKSTEP link={link_yaml or 'zero'}" if lockstep else ""))]

    # -- simulator / bridge ---------------------------------------------------------
    if domain == "gazebo" and _truthy(a["include_sim"]):
        try:
            rb = get_package_share_directory("rover_bringup")
        except PackageNotFoundError:
            raise RuntimeError("include_sim:=true needs rover_bringup: source "
                               "ROS2_Autonomous_2026_27/install/setup.zsh first")
        acts.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(rb, "launch", "rover_sim.launch.py")),
            launch_arguments={"world": a["world"], "gui": a["gui"]}.items()))
    if domain == "unity" and _truthy(a["start_endpoint"]):
        try:
            get_package_share_directory("ros_tcp_endpoint")
        except PackageNotFoundError:
            raise RuntimeError("domain:=unity needs ros_tcp_endpoint: source "
                               "~/ROS_unity/ros_ws/install/setup.zsh first "
                               "(or start_endpoint:=false if it runs elsewhere)")
        import socket
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
            if probe.connect_ex((a["ros_ip"], 10000)) == 0:
                raise RuntimeError(
                    f"port {a['ros_ip']}:10000 is already taken by another ros_tcp_endpoint, "
                    "probably a leftover one, possibly on another ROS_DOMAIN_ID. Unity would "
                    "connect to it, not to this stack. Find it with: ss -ltnp | grep 10000, "
                    "and stop it (or use start_endpoint:=false if it is yours).")
        # The stock server with Nagle off (mobility_hw/unity_endpoint.py): without that,
        # small messages wait up to ~40 ms for an ACK, which dominates lockstep.
        acts.append(Node(package="mobility_hw", executable="unity_endpoint",
                         name="ros_tcp_endpoint", output="screen",
                         parameters=[{"ROS_IP": a["ros_ip"], "ROS_TCP_PORT": 10000}]))

    # Unity control modes:
    #   setpoint (default): the 8 loops run INSIDE Unity's physics step (MobilityPid.cs, a
    #     port of mobility_core). ROS keeps kinematics, gains and the safety state machine:
    #     wheel_controller runs with remote:=true (publishes gains + enable, no u).
    #   effort: the loops run here and u goes over ROS-TCP (only stable at high Unity fps).
    #   twist: Unity's own servos follow /cmd_vel; no PID stack runs here.
    uc = a["unity_control"]
    if uc not in ("setpoint", "effort", "twist"):
        raise RuntimeError("unity_control must be setpoint, effort or twist")
    twist_only = domain == "unity" and uc == "twist"
    remote = domain == "unity" and uc == "setpoint"
    if twist_only and _truthy(a["demo"]):
        raise RuntimeError("demo:=true checks the PIDs; use unity_control:=setpoint")
    tune = _truthy(a["autotune"])
    if tune and (_truthy(a["demo"]) or a["input"] != "none"):
        raise RuntimeError("autotune:=true runs alone (it owns the setpoints): no demo, "
                           "input:=none. Run the demo afterwards with "
                           "extra_params:=<the tuned yaml>.")
    if tune and twist_only:
        raise RuntimeError("autotune needs the PID loops: use unity_control:=setpoint or "
                           "effort, not twist")

    if not twist_only:
        # -- domain adapter (the only domain-specific node) ---------------------------
        adapter = ADAPTERS[domain]
        extra = [{"publish_effort": False}] if remote else []
        if lockstep:
            # The adapter owns /clock (from Unity's stamps), so it runs on wall time.
            extra = [{"lockstep": True, "use_sim_time": False}]
        acts.append(Node(package="mobility_hw", executable=adapter, name=adapter,
                         output="screen", parameters=p + extra))

        if domain == "real" and _truthy(a["fake_wheels"]):
            # Bench test without a rover: stands in for the wheel MCUs + elec mobility_can.
            acts.append(Node(package="mobility_hw", executable="elec_fake_wheels",
                             name="elec_fake_wheels", output="screen", parameters=p))

        # -- identical core -----------------------------------------------------------
        if tune:
            # Unity setpoint mode: the loops run inside Unity, so u and y come from Unity's
            # own topics (stamped with its physics time).
            at_extra = {"domain": domain}
            if remote:
                at_extra.update(u_topic="/unity/controller_state", y_topic="/unity/joint_states")
            at = Node(package="mobility_ros", executable="autotune", name="autotune",
                      output="screen", parameters=p + [at_extra])
            acts.append(at)
            acts.append(RegisterEventHandler(OnProcessExit(
                target_action=at,
                on_exit=[EmitEvent(event=Shutdown(reason="autotune done"))])))
        else:
            acts.append(Node(package="mobility_ros", executable="swerve_kinematics",
                             name="swerve_kinematics", output="screen", parameters=p))
        acts.append(Node(package="mobility_ros", executable="wheel_controller",
                         name="wheel_controller", output="screen",
                         parameters=p + ([{"remote": True}] if remote else [])
                         + ([{"sync_to_feedback": True}] if lockstep else [])))
    # The demo's checks read wheel odometry, so it always starts with demo:=true.
    if _truthy(a["publish_odom"]) or _truthy(a["demo"]):
        acts.append(Node(package="mobility_ros", executable="wheel_odometry",
                         name="wheel_odometry", output="screen", parameters=p))

    # -- operator input ---------------------------------------------------------------
    tp = params  # teleop runs on wall-clock in every domain (use_sim_time false in yaml)
    if a["input"] == "joy":
        acts.append(Node(package="joy", executable="joy_node", name="joy_node",
                         parameters=tp))
        acts.append(Node(package="mobility_ros", executable="teleop_joy",
                         name="teleop_joy", output="screen", parameters=tp))
    elif a["input"] == "keyboard":
        # Key window: real key press/release, several keys at once (W+A arcs).
        acts.append(Node(package="mobility_ros", executable="teleop_key_window",
                         name="teleop_key_window", output="screen", parameters=tp))
    elif a["input"] == "keyboard_terminal":
        acts.append(Node(package="mobility_ros", executable="teleop_keyboard",
                         name="teleop_keyboard", output="screen", parameters=tp,
                         prefix=a["keyboard_prefix"] or None))
    elif a["input"] != "none":
        raise RuntimeError("input must be keyboard, keyboard_terminal, joy or none")

    if _truthy(a["demo"]):
        # Unity setpoint mode: grade what the in-Unity loops used (same physics instant as
        # the joint states), not the ROS-side setpoints (which lead by the TCP frame delay).
        demo = Node(package="mobility_ros", executable="scripted_drive",
                    name="scripted_drive", output="screen",
                    parameters=p + ([{"setpoint_topic": "/unity/controller_state"}]
                                    if remote else []))
        acts.append(demo)
        acts.append(RegisterEventHandler(OnProcessExit(
            target_action=demo, on_exit=[EmitEvent(event=Shutdown(reason="demo done"))])))
    return acts


def generate_launch_description():
    args = [
        ("domain", "mock", "mock | gazebo | unity | real"),
        ("input", "none", "keyboard (key window) | keyboard_terminal | joy | none "
                          "(none = Nav2 / scripts drive /cmd_vel)"),
        ("include_sim", "false", "gazebo: also launch rover_bringup/rover_sim.launch.py"),
        ("world", "empty_world.sdf", "gazebo world when include_sim:=true"),
        ("gui", "true", "gazebo gui when include_sim:=true"),
        ("demo", "false", "run the scripted acceptance drive, then shut down"),
        ("autotune", "false", "run the PID autotuner (instead of kinematics), then shut "
                              "down; see docs/PID_AUTOTUNING.md"),
        ("publish_odom", "false", "run wheel_odometry (always on with demo:=true); "
                                  "localisation normally uses rover_ekf instead"),
        ("use_sim_time", "auto", "auto = per domain (gazebo true, others false)"),
        ("extra_params", "", "optional extra yaml loaded last (local overrides)"),
        ("keyboard_prefix", "gnome-terminal --wait --",
         "terminal for input:=keyboard_terminal ('' = this terminal, no stdin under launch)"),
        ("fake_wheels", "false", "real: simulate the elec wheel nodes + mobility_can "
                                 "(bench test of the real adapter, no rover)"),
        ("start_endpoint", "true", "unity: start ros_tcp_endpoint"),
        ("ros_ip", "127.0.0.1", "unity: ros_tcp_endpoint bind address"),
        ("lockstep", "false", "unity effort mode: Unity steps physics only when ROS answers; "
                              "ROS runs on Unity's clock; the link is set by link:="),
        ("link", "", "lockstep link preset: '' = zero link, <name> = config/link_<name>.yaml "
                     "(e.g. rover), or a yaml path"),
        ("unity_control", "setpoint", "unity: setpoint = our 8 PIDs run inside Unity's physics "
                                      "(default) | effort = PIDs here, u over TCP | twist = "
                                      "only /cmd_vel, Unity's servos drive"),
    ]
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=h) for n, d, h in args]
        + [OpaqueFunction(function=setup)])
