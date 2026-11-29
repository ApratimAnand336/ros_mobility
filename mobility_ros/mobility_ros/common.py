"""Shared ROS helpers: canonical topic names, QoS, geometry from parameters."""
import math

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState

from mobility_core import Geometry

# Canonical topics. Every domain uses exactly these; remap in launch, never in code.
CMD_VEL = "/cmd_vel"
STEER_MODE = "/mobility/steer_mode"
STEER_AIM = "/mobility/steer_aim"
SETPOINTS = "/mobility/wheel_setpoints"
JOINT_STATES = "/mobility/joint_states"          # JointState mirror of WHEEL_FEEDBACK
WHEEL_FEEDBACK = "/mobility/wheel_feedback"      # mobility_msgs/WheelFeedback (docs/WHEEL_FEEDBACK.md)
EFFORT_CMD = "/mobility/effort_cmd"
ESTOP = "/mobility/estop"
ARM_SRV = "/mobility/arm"
WHEEL_ODOM = "/mobility/wheel_odom"
DIAGNOSTICS = "/mobility/diagnostics"
# Remote execution of the 8 loops (Unity runs them inside its physics step):
CONTROLLER_CONFIG = "/mobility/controller_config"   # String, JSON: resolved gains
CONTROLLER_ENABLE = "/mobility/controller_enable"   # Bool: state == running
# Always published by wheel_controller (latched): the resolved per-joint gains, JSON.
CONTROLLER_GAINS = "/mobility/controller_gains"

# Publishers of state-like topics (mode, e-stop) are latched so late joiners get the
# last value. Subscribers use plain RELIABLE/VOLATILE, which matches *any* publisher
# (a TRANSIENT_LOCAL subscriber would silently ignore e.g. `ros2 topic pub` -- not
# acceptable for an e-stop).
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
STATE_SUB = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.VOLATILE)


def param(node, name, default):
    """Declare-if-needed and read. Works with automatically_declare_parameters_from_overrides."""
    if not node.has_parameter(name):
        node.declare_parameter(name, default)
    return node.get_parameter(name).value


def declare_geometry(node):
    """Read the shared geometry parameters (config/geometry.yaml) and build Geometry."""
    return Geometry.from_lists(
        param(node, "wheel_radius", 0.14985),
        list(param(node, "wheel_names", ["fl", "fr", "bl", "br"])),
        list(param(node, "wheel_x", [0.372365, 0.372365, -0.372365, -0.371204])),
        list(param(node, "wheel_y", [0.218, -0.218, 0.218, -0.218])),
        param(node, "steer_limit", 1.5708))


declare_geometry_safe = declare_geometry


def joint_state_to_dicts(msg: JointState):
    """-> (positions, velocities, efforts) dicts, skipping missing / NaN entries."""
    pos, vel, eff = {}, {}, {}
    for i, n in enumerate(msg.name):
        for arr, out in ((msg.position, pos), (msg.velocity, vel), (msg.effort, eff)):
            if i < len(arr) and math.isfinite(arr[i]):
                out[n] = arr[i]
    return pos, vel, eff


def make_joint_state(stamp, names, position=None, velocity=None, effort=None):
    msg = JointState()
    msg.header.stamp = stamp
    msg.name = list(names)
    n = len(names)
    msg.position = [float(x) for x in position] if position is not None else []
    msg.velocity = [float(x) for x in velocity] if velocity is not None else []
    msg.effort = [float(x) for x in effort] if effort is not None else []
    for arr in (msg.position, msg.velocity, msg.effort):
        assert len(arr) in (0, n)
    return msg


# -- wheel feedback (mobility_msgs/WheelFeedback) ------------------------------------
_NAN = float("nan")
_MODULE_FLOATS = ("steer_position", "steer_velocity", "drive_position", "drive_velocity",
                  "steer_position_variance", "drive_velocity_variance",
                  "steer_effort", "drive_effort", "steer_current", "drive_current")


def make_wheel_feedback(stamp, source, seq, modules, frame_id="base_link"):
    """modules: list of dicts keyed by WheelModuleState field names. Missing float fields
    become NaN; `sample_time` defaults to `stamp`, `seq` and `flags` to 0."""
    from mobility_msgs.msg import WheelFeedback, WheelModuleState
    msg = WheelFeedback()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.source = int(source)
    msg.seq = int(seq) & 0xFFFFFFFF
    for d in modules:
        m = WheelModuleState()
        m.wheel = str(d["wheel"])
        m.sample_time = d.get("sample_time") or stamp
        m.seq = int(d.get("seq", 0)) & 0xFFFFFFFF
        for k in _MODULE_FLOATS:
            v = d.get(k)
            setattr(m, k, _NAN if v is None else float(v))
        m.flags = int(d.get("flags", 0)) & 0xFFFF
        msg.modules.append(m)
    return msg


def wheel_feedback_to_dicts(msg):
    """-> (positions, velocities, present), the same view joint_state_to_dicts gives of
    the JointState mirror: steer joints in positions, all joints in velocities, only
    finite values, and only joints whose *_VALID flag is set. `present` = the valid joints
    (a JointState's names)."""
    from mobility_msgs.msg import WheelModuleState as M
    pos, vel, present = {}, {}, []
    for m in msg.modules:
        s, d = f"{m.wheel}_steer", f"{m.wheel}_drive"
        if m.flags & M.STEER_VALID:
            present.append(s)
            if math.isfinite(m.steer_position):
                pos[s] = m.steer_position
            if math.isfinite(m.steer_velocity):
                vel[s] = m.steer_velocity
        if m.flags & M.DRIVE_VALID:
            present.append(d)
            if math.isfinite(m.drive_velocity):
                vel[d] = m.drive_velocity
    return pos, vel, present


def subscribe_feedback(node, callback, qos=10):
    """Subscribe to the canonical wheel feedback. Param feedback_msg: wheel_feedback
    (default, /mobility/wheel_feedback) or joint_states (the JointState mirror / any
    external JointState source). callback(pos, vel, present, stamp, msg) either way."""
    kind = str(param(node, "feedback_msg", "wheel_feedback")).strip().lower()
    if kind == "joint_states":
        def on_js(msg):
            p, v, _ = joint_state_to_dicts(msg)
            callback(p, v, list(msg.name), msg.header.stamp, msg)
        return node.create_subscription(JointState, JOINT_STATES, on_js, qos)
    if kind != "wheel_feedback":
        raise ValueError(f"feedback_msg must be wheel_feedback or joint_states, got {kind!r}")
    from mobility_msgs.msg import WheelFeedback

    def on_wf(msg):
        p, v, present = wheel_feedback_to_dicts(msg)
        callback(p, v, present, msg.header.stamp, msg)
    return node.create_subscription(WheelFeedback, WHEEL_FEEDBACK, on_wf, qos)


def run(node_cls, *args, **kwargs):
    """Standard main(): spin until Ctrl-C, call node.on_shutdown() if it exists."""
    import signal

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.signals import SignalHandlerOptions
    # Keep the ROS context alive through Ctrl-C so on_shutdown() can still publish
    # zero commands; we shut the context down ourselves afterwards.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = node_cls(*args, **kwargs)
    # Without rclpy's handler, Ctrl-C only raises once spin() returns to Python. A node
    # that only wakes on messages (wheel_odometry) would hang at shutdown when its
    # publisher stops first, so wake every node periodically.
    node.create_timer(0.1, lambda: None)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        if rclpy.ok():
            raise          # a real error; only swallow the race during shutdown
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)   # a 2nd Ctrl-C must not abort this
        if hasattr(node, "on_shutdown"):
            try:
                node.on_shutdown()
            except Exception as e:  # noqa: BLE001 - best effort on the way out
                print(f"[{node.get_name()}] shutdown hook failed: {e}")
        node.destroy_node()
        rclpy.try_shutdown()
