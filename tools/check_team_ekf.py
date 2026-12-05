#!/usr/bin/env python3
"""Judge the IMU and the team's EKF against ground truth (Unity: RoverImu.cs's /odom).

Subscribes /imu/data, /odom (ground truth, odom = start pose, twist in base_footprint) and
/odometry/filtered (rover_ekf). Pairs by header stamp (sim time) and reports:
  IMU : rate, gyro z vs true yaw rate (RMS, correlation -> sign), accel z at rest,
        roll/pitch vs true roll/pitch
  EKF : vx, vy, wz vs truth (RMS), position error over the run (RMS, max) and final
        x/y/yaw error vs the distance driven
  GPS (when /gps/fix exists, team_ekf.launch.py use_gps:=true): fix rate and reported
        sigma; /odometry/gps (navsat_transform's GPS in the odom frame) vs truth: RMS,
        and the rotation between the two tracks (a wrong north/yaw_offset shows here)

usage (stack + team_ekf.launch.py running, workspace sourced):
  python3 tools/check_team_ekf.py [wall_seconds=60]
See mobility_bringup/docs/TEAM_EKF.md.
"""
import bisect
import math
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, NavSatFix


def ts(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def rpy(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Check(Node):
    def __init__(self):
        super().__init__("check_team_ekf")
        self.imu, self.gt, self.ekf, self.wb, self.fix, self.og = [], [], [], [], [], []
        self.create_subscription(NavSatFix, "/gps/fix", lambda m: self.fix.append(m), 50)
        self.create_subscription(Odometry, "/odometry/gps", lambda m: self.og.append(m), 50)
        self.create_subscription(Imu, "/imu/data", lambda m: self.imu.append(m), 200)
        self.create_subscription(Odometry, "/odom", lambda m: self.gt.append(m), 200)
        self.create_subscription(Odometry, "/odometry/filtered", lambda m: self.ekf.append(m), 200)
        self.create_subscription(Odometry, "/wheel_odom/body", lambda m: self.wb.append(m), 200)


def nearest(times, t, tol):
    i = bisect.bisect_left(times, t)
    best = None
    for j in (i - 1, i):
        if 0 <= j < len(times) and abs(times[j] - t) <= tol:
            if best is None or abs(times[j] - t) < abs(times[best] - t):
                best = j
    return best


def rms(v):
    return math.sqrt(sum(x * x for x in v) / len(v)) if v else float("nan")


def corr(a, b):
    n = len(a)
    if n < 3:
        return float("nan")
    ma, mb = sum(a) / n, sum(b) / n
    sa = math.sqrt(sum((x - ma) ** 2 for x in a))
    sb = math.sqrt(sum((x - mb) ** 2 for x in b))
    return sum((x - ma) * (y - mb) for x, y in zip(a, b)) / (sa * sb) if sa and sb else float("nan")


def check_gps(n, gt_t):
    ft = [ts(m.header) for m in n.fix]
    span = ft[-1] - ft[0]
    sd = math.sqrt(n.fix[0].position_covariance[0])
    print(f"GPS  : /gps/fix {len(ft)} fixes, {(len(ft) - 1) / span if span > 0 else 0:.1f} Hz of sim "
          f"time, status {n.fix[0].status.status}, reported sigma {sd:.3f} m (frame "
          f"{n.fix[0].header.frame_id})")
    if not n.og:
        print("       no /odometry/gps (navsat_transform not running or not initialised)")
        return False
    gx, gy, tx, ty = [], [], [], []
    for m in n.og:
        j = nearest(gt_t, ts(m.header), 0.006)
        if j is not None:
            g = n.gt[j].pose.pose.position
            gx.append(m.pose.pose.position.x); gy.append(m.pose.pose.position.y)
            tx.append(g.x); ty.append(g.y)
    if len(gx) < 3:
        print("       too few /odometry/gps samples paired with the truth")
        return False
    err = [math.hypot(a - c, b - d) for a, b, c, d in zip(gx, gy, tx, ty)]
    # Rotation that best maps the truth track onto the GPS track (both from their first
    # pair): a wrong north / yaw_offset rotates the GPS track about its first point.
    cr = dt = 0.0
    for a, b, c, d in zip(gx, gy, tx, ty):
        u, v = a - gx[0], b - gy[0]
        p, q = c - tx[0], d - ty[0]
        cr += p * v - q * u
        dt += p * u + q * v
    rot = math.degrees(math.atan2(cr, dt))
    print(f"       /odometry/gps minus truth ({len(err)} pairs): RMS {rms(err):.3f} m, max "
          f"{max(err):.3f} m, mean offset ({sum(a - c for a, c in zip(gx, tx)) / len(gx):+.3f}, "
          f"{sum(b - d for b, d in zip(gy, ty)) / len(gy):+.3f}) m; track rotation {rot:+.2f} deg")
    ok = rms(err) < 3 * sd + 0.05 and abs(rot) < max(2.0, math.degrees(3 * sd / 5.0))
    if not ok:
        print("       GPS FAIL: error larger than 3 sigma, or the track is rotated (north?)")
    return ok


def main():
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
    rclpy.init()
    n = Check()
    end = time.monotonic() + secs
    while time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.05)
    ok = True
    print(f"messages: /imu/data {len(n.imu)}, /odom {len(n.gt)}, /odometry/filtered {len(n.ekf)}")
    if not n.imu or not n.gt:
        print("CHECK: FAIL (no IMU or ground truth)")
        sys.exit(1)
    gt_t = [ts(m.header) for m in n.gt]
    it = [ts(m.header) for m in n.imu]
    span = it[-1] - it[0]
    print(f"IMU  : {len(it) / span if span > 0 else 0:.1f} Hz of sim time over {span:.1f} s, "
          f"frame {n.imu[0].header.frame_id}")
    gz, tz, az_rest, droll, dpitch = [], [], [], [], []
    for m, t in zip(n.imu, it):
        j = nearest(gt_t, t, 0.006)
        if j is None:
            continue
        g = n.gt[j]
        gz.append(m.angular_velocity.z)
        tz.append(g.twist.twist.angular.z)
        moving = abs(g.twist.twist.linear.x) + abs(g.twist.twist.linear.y) + abs(g.twist.twist.angular.z)
        if moving < 0.01:
            az_rest.append(m.linear_acceleration.z)
        ri, pi_, _ = rpy(m.orientation)
        rg, pg, _ = rpy(g.pose.pose.orientation)
        droll.append(math.degrees(wrap(ri - rg)))
        dpitch.append(math.degrees(wrap(pi_ - pg)))
    # Independent references for the gyro's sign and scale (the truth twist above comes from
    # the same Unity angular velocity as the IMU): (1) d/dt of the true yaw, which is built
    # from the rover's axes, not from the angular velocity; (2) the wheel-fitted yaw rate.
    gyaw = [rpy(m.pose.pose.orientation)[2] for m in n.gt]
    dyaw_t, dyaw = [], []
    for k in range(1, len(n.gt) - 1):
        dt = gt_t[k + 1] - gt_t[k - 1]
        if dt > 0:
            dyaw_t.append(gt_t[k])
            dyaw.append(wrap(gyaw[k + 1] - gyaw[k - 1]) / dt)
    a1, b1 = [], []
    for m, t in zip(n.imu, it):
        j = nearest(dyaw_t, t, 0.006)
        if j is not None:
            a1.append(m.angular_velocity.z)
            b1.append(dyaw[j])
    print(f"       gyro z vs d/dt(true yaw) [independent]: correlation {corr(a1, b1):+.3f}, "
          f"gain {sum(x * y for x, y in zip(a1, b1)) / max(1e-12, sum(y * y for y in b1)):.3f}, "
          f"RMS error {rms([x - y for x, y in zip(a1, b1)]):.4f} rad/s")
    if n.wb:
        wt = [ts(m.header) for m in n.wb]
        a2, b2 = [], []
        for m, t in zip(n.imu, it):
            j = nearest(wt, t, 0.011)
            if j is not None:
                a2.append(m.angular_velocity.z)
                b2.append(n.wb[j].twist.twist.angular.z)
        print(f"       gyro z vs wheel-fitted yaw rate [independent]: correlation {corr(a2, b2):+.3f}, "
              f"RMS difference {rms([x - y for x, y in zip(a2, b2)]):.4f} rad/s")
        if not corr(a2, b2) > 0.8:
            ok = False
    if not corr(a1, b1) > 0.9:
        ok = False
    c = corr(gz, tz)
    err = rms([a - b for a, b in zip(gz, tz)])
    print(f"       gyro z vs true yaw rate: RMS error {err:.4f} rad/s over {len(gz)} samples, "
          f"correlation {c:+.3f} (true |wz| max {max(map(abs, tz)) if tz else 0:.2f} rad/s)")
    if az_rest:
        print(f"       accel z at rest: mean {sum(az_rest) / len(az_rest):+.3f} m/s^2 "
              f"({len(az_rest)} samples; expect about +9.81)")
    def ms(v):
        m = sum(v) / len(v) if v else float("nan")
        return m, rms([x - m for x in v])
    (rm, rs), (pm, ps) = ms(droll), ms(dpitch)
    print(f"       IMU minus true roll: mean {rm:+.3f} deg, scatter {rs:.3f} deg; "
          f"pitch: mean {pm:+.3f} deg, scatter {ps:.3f} deg")
    if not (c > 0.9) or (az_rest and abs(sum(az_rest) / len(az_rest) - 9.81) > 0.3):
        ok = False
    if n.ekf:
        ex, ey, ew = [], [], []
        for m in n.ekf:
            j = nearest(gt_t, ts(m.header), 0.011)
            if j is None:
                continue
            g = n.gt[j].twist.twist
            ex.append(m.twist.twist.linear.x - g.linear.x)
            ey.append(m.twist.twist.linear.y - g.linear.y)
            ew.append(m.twist.twist.angular.z - g.angular.z)
        perr = []
        for m in n.ekf:
            j = nearest(gt_t, ts(m.header), 0.011)
            if j is not None:
                g = n.gt[j].pose.pose.position
                perr.append(math.hypot(m.pose.pose.position.x - g.x, m.pose.pose.position.y - g.y))
        last = n.ekf[-1]
        j = nearest(gt_t, ts(last.header), 0.02)
        dist = sum(math.hypot(n.gt[k].pose.pose.position.x - n.gt[k - 1].pose.pose.position.x,
                              n.gt[k].pose.pose.position.y - n.gt[k - 1].pose.pose.position.y)
                   for k in range(1, len(n.gt)))
        print(f"EKF  : {len(n.ekf)} msgs; twist minus truth RMS: vx {rms(ex):.3f} m/s, "
              f"vy {rms(ey):.3f} m/s, wz {rms(ew):.3f} rad/s ({len(ex)} pairs)")
        if j is not None:
            g = n.gt[j].pose.pose
            p = last.pose.pose
            dxy = math.hypot(p.position.x - g.position.x, p.position.y - g.position.y)
            dyaw = math.degrees(wrap(rpy(p.orientation)[2] - rpy(g.orientation)[2]))
            print(f"       final position error {dxy:.3f} m after {dist:.2f} m driven "
                  f"({100 * dxy / dist if dist > 0 else 0:.1f} %), yaw error {dyaw:+.2f} deg")
        if perr:
            print(f"       position error over the run: RMS {rms(perr):.3f} m, max {max(perr):.3f} m")
    else:
        print("EKF  : no /odometry/filtered (is team_ekf.launch.py running?)")
        ok = False
    if n.fix:
        ok = check_gps(n, gt_t) and ok
    print("CHECK:", "OK" if ok else "FAIL")
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
