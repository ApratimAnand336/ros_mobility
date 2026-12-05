"""GNSS helpers: local metres <-> latitude/longitude, the sim world's north, receiver noise.

Pure Python, no ROS. Used by mobility_ros/gps_sim.py and team_ekf.launch.py; see
mobility_bringup/docs/TEAM_EKF.md (GPS section) and config/gps.yaml.

Frames
  ROS world : what Unity's /unity/base_pose uses: x = Unity +z, y = -Unity x, z = Unity +y.
  ENU       : east, north, up at the datum (what navsat_transform works in).
The sim world has no real north, so config/gps.yaml declares which Unity axis is north;
everything else (east, the IMU's yaw offset for navsat_transform) follows from that.
"""
import math
import random

# WGS84
_A = 6378137.0
_E2 = 6.69437999014e-3

# Unity axis -> that direction in ROS-world coordinates (x, y).
_UNITY_AXIS_IN_ROS = {"+z": (1.0, 0.0), "-z": (-1.0, 0.0), "+x": (0.0, -1.0), "-x": (0.0, 1.0)}


def north_east(unity_north_axis):
    """Unit north and east vectors (x, y) in ROS-world coordinates for the declared axis."""
    key = str(unity_north_axis).strip().lower()
    if key not in _UNITY_AXIS_IN_ROS:
        raise ValueError(f"unity_north_axis must be one of {sorted(_UNITY_AXIS_IN_ROS)}, got {unity_north_axis!r}")
    n = _UNITY_AXIS_IN_ROS[key]
    e = (n[1], -n[0])           # north turned 90 deg clockwise (seen from above); e x n = up
    return n, e


def world_to_enu(x, y, z, unity_north_axis):
    """ROS-world point (relative to the Unity origin = datum) -> (east, north, up)."""
    n, e = north_east(unity_north_axis)
    return x * e[0] + y * e[1], x * n[0] + y * n[1], z


def navsat_yaw_offset(unity_north_axis):
    """navsat_transform's yaw_offset (rad) for an IMU whose yaw is measured in ROS-world axes.

    navsat_transform wants yaw 0 = facing east, and uses yaw_enu = yaw_offset + yaw_imu.
    Facing east the IMU reads atan2(e_y, e_x), so the offset is minus that.
    (Unity +z north: the IMU reads 0 facing north -> pi/2, as robot_localization's docs say.)
    """
    _, e = north_east(unity_north_axis)
    return -math.atan2(e[1], e[0])


def _radii(lat_rad):
    s = math.sin(lat_rad)
    w = math.sqrt(1.0 - _E2 * s * s)
    return _A * (1.0 - _E2) / w ** 3, _A / w          # meridian M, prime vertical N


def enu_to_geodetic(east, north, up, lat0, lon0, alt0):
    """Local tangent plane at the datum -> (lat, lon, alt) in degrees/metres.

    Small-area approximation with WGS84 radii of curvature; error ~d^2/R (2 mm at 100 m,
    0.2 m at 1 km), far below GNSS noise for a rover yard.
    """
    p0 = math.radians(lat0)
    m, n = _radii(p0)
    lat = lat0 + math.degrees(north / (m + alt0))
    lon = lon0 + math.degrees(east / ((n + alt0) * math.cos(p0)))
    return lat, lon, alt0 + up


def geodetic_to_enu(lat, lon, alt, lat0, lon0, alt0):
    """Inverse of enu_to_geodetic (same approximation)."""
    p0 = math.radians(lat0)
    m, n = _radii(p0)
    return (math.radians(lon - lon0) * (n + alt0) * math.cos(p0),
            math.radians(lat - lat0) * (m + alt0), alt - alt0)


class GnssNoise:
    """Receiver position error: white noise + a slowly wandering offset (first-order
    Gauss-Markov, the usual model for multipath/atmosphere), per axis (east, north, up).

    white_h/white_v and drift_h/drift_v are standard deviations in metres, drift_tau the
    correlation time in seconds. The drift starts at a random value (stationary process).
    """

    def __init__(self, white_h, white_v, drift_h, drift_v, drift_tau, seed=1):
        self.rng = random.Random(seed)
        self.white = (white_h, white_h, white_v)
        self.drift_sd = (drift_h, drift_h, drift_v)
        self.tau = max(1e-3, float(drift_tau))
        self.d = [s * self.rng.gauss(0.0, 1.0) for s in self.drift_sd]
        self.t = None

    def sample(self, t):
        if self.t is not None and t > self.t:
            phi = math.exp(-(t - self.t) / self.tau)
            k = math.sqrt(1.0 - phi * phi)
            self.d = [phi * d + s * k * self.rng.gauss(0.0, 1.0) for d, s in zip(self.d, self.drift_sd)]
        self.t = t
        return [d + w * self.rng.gauss(0.0, 1.0) for d, w in zip(self.d, self.white)]

    def variances(self):
        """Per-axis variance a receiver would report (white + drift), m^2."""
        return [w * w + s * s for w, s in zip(self.white, self.drift_sd)]


def rotate(q, v):
    """Rotate vector v by unit quaternion q = (x, y, z, w)."""
    x, y, z, w = q
    vx, vy, vz = v
    # t = 2 q_vec x v ; v' = v + w t + q_vec x t
    tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
    return (vx + w * tx + y * tz - z * ty, vy + w * ty + z * tx - x * tz, vz + w * tz + x * ty - y * tx)
