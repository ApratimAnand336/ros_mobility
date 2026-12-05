#!/usr/bin/python3
"""Simulated GNSS receiver: Unity's world-pose truth -> sensor_msgs/NavSatFix on /gps/fix.

Sub:  /unity/base_pose (geometry_msgs/PoseStamped, base_footprint in Unity's world, ROS
      axes; published by RoverImu.cs at 100 Hz of physics time)
Pub:  /gps/fix (sensor_msgs/NavSatFix, frame gps_link), what a real receiver driver
      publishes, so navsat_transform and the EKF cannot tell the difference.

Everything is set in config/gps.yaml (param config_file): the datum (where Unity's origin
is on Earth), which Unity axis is north, the antenna position on the rover, and the
receiver model (mode rtk | standard | perfect; param `mode` overrides the file). Samples
are taken on the stamps of the incoming truth, so the rate is in sim time.

  ros2 run mobility_ros gps_sim --ros-args -p mode:=standard
Normally started by team_ekf.launch.py use_gps:=true. See docs/TEAM_EKF.md (GPS).
"""
import os

import yaml
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus

from mobility_core.gnss import GnssNoise, enu_to_geodetic, rotate, world_to_enu

from . import common as C


def default_config():
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory("mobility_bringup"), "config", "gps.yaml")


def load_config(path, mode=""):
    with open(path) as f:
        cfg = yaml.safe_load(f)
    mode = mode or cfg.get("mode", "rtk")
    if mode not in cfg["modes"]:
        raise ValueError(f"gps mode {mode!r} not in {path} (have {sorted(cfg['modes'])})")
    return cfg, mode


class GpsSim(Node):
    def __init__(self):
        super().__init__("gps_sim")
        path = self.declare_parameter("config_file", "").value or default_config()
        cfg, self.mode = load_config(path, self.declare_parameter("mode", "").value)
        m = cfg["modes"][self.mode]
        d = cfg["world"]["datum"]
        self.datum = (float(d["lat"]), float(d["lon"]), float(d["alt"]))
        self.north = cfg["world"]["unity_north_axis"]
        self.antenna = tuple(float(v) for v in cfg["antenna"]["xyz"])
        self.frame = cfg["antenna"]["frame_id"]
        self.period = 1.0 / float(m["rate"])
        self.status = int(m["status"])
        self.noise = GnssNoise(m["white_h"], m["white_v"], m["drift_h"], m["drift_v"],
                               m["drift_tau"], seed=int(cfg.get("seed", 1)))
        self.cov = self.noise.variances()
        in_topic = self.declare_parameter("pose_topic", "/unity/base_pose").value
        out_topic = self.declare_parameter("fix_topic", "/gps/fix").value
        self.pub = self.create_publisher(NavSatFix, out_topic, 10)
        self.create_subscription(PoseStamped, in_topic, self.on_pose, 50)
        self.next_due = None
        self.last_t = None
        self.count = 0
        self.get_logger().info(
            f"{in_topic} -> {out_topic}: mode {self.mode} ({m['rate']:.0f} Hz, "
            f"sigma h {self.cov[0] ** 0.5:.3f} m, v {self.cov[2] ** 0.5:.3f} m), datum "
            f"{self.datum[0]:.6f}, {self.datum[1]:.6f}, {self.datum[2]:.1f} m, north = Unity "
            f"{self.north}, antenna {self.antenna} m in base_footprint ({path})")

    def on_pose(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_t is not None and t < self.last_t - 1e-6:
            self.get_logger().warn("time went backwards (Unity restarted?); resetting")
            self.next_due = None
        self.last_t = t
        if self.next_due is None:
            self.next_due = t
        if t + 1e-9 < self.next_due:
            return
        self.next_due += self.period
        if self.next_due <= t + 1e-9:
            self.next_due = t + self.period
        p, q = msg.pose.position, msg.pose.orientation
        a = rotate((q.x, q.y, q.z, q.w), self.antenna)
        e, n, u = world_to_enu(p.x + a[0], p.y + a[1], p.z + a[2], self.north)
        err = self.noise.sample(t)
        lat, lon, alt = enu_to_geodetic(e + err[0], n + err[1], u + err[2], *self.datum)
        fix = NavSatFix()
        fix.header.stamp = msg.header.stamp
        fix.header.frame_id = self.frame
        fix.status.status = self.status
        fix.status.service = NavSatStatus.SERVICE_GPS
        fix.latitude, fix.longitude, fix.altitude = lat, lon, alt
        fix.position_covariance = [self.cov[0], 0.0, 0.0, 0.0, self.cov[1], 0.0, 0.0, 0.0, self.cov[2]]
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self.pub.publish(fix)
        if self.count == 0:
            self.get_logger().info(f"first fix at t {t:.3f}: {lat:.8f}, {lon:.8f}, {alt:.2f} m")
        self.count += 1


def main():
    C.run(GpsSim)


if __name__ == "__main__":
    main()
