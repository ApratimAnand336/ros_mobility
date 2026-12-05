using RosMessageTypes.Geometry;
using RosMessageTypes.Nav;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

/// <summary>
/// The rover's IMU, modelled on the Gazebo rover (ROS2_Autonomous_2026_27,
/// rover_gazebo/urdf/rover_sensors.xacro) so the team's rover_ekf runs on Unity unchanged:
///
///   /imu/data  sensor_msgs/Imu, frame imu_link, 100 Hz of physics time.
///              Mounted on the chassis, centred, 0.20 m below the chassis origin
///              (0.52 m above the ground); axes = rover axes (x forward, y left, z up).
///              orientation (roll/pitch from gravity; yaw relative to Unity's world, the
///              EKF does not fuse it), angular_velocity, linear_acceleration (specific
///              force: reads +9.81 on z at rest). Gazebo's noise model: white noise plus a
///              constant per-axis bias drawn once (random sign), seeded.
///   /odom      nav_msgs/Odometry, ground truth (child base_footprint), like Gazebo's
///              OdometryPublisher: odom = the start position and heading, gravity-levelled,
///              so roll and pitch are absolute and x/y/yaw are relative to the start. A
///              reference to judge the EKF against; the EKF does not fuse it.
///   /unity/base_pose  geometry_msgs/PoseStamped, ground truth of base_footprint in Unity's
///              world (frame unity_world, ROS axes: x = Unity z, y = -Unity x, z = Unity y),
///              same rate. The raw truth the ROS-side GPS simulator (ros_mobility gps_sim)
///              turns into /gps/fix; datum, north, antenna and noise live in its gps.yaml.
///
/// Everything is converted to ROS conventions here (right-handed, x forward, y left,
/// z up). Rover axes come from RoverDriveController (worked out from the wheel positions),
/// not from the chassis transform, whose axes are the CAD export's (Y up).
/// Stamps use MobilityBridge.PhysicsTimeNow, the same clock as /unity/joint_states (and
/// ROS /clock in lockstep). Sampling is scheduled on physics time, so it is the same in
/// free-running and lockstep modes; repeated calls for the same physics state are ignored.
///
/// Covariances are published (Gazebo-like) but rover_ekf's covariance_relay overwrites
/// them, exactly as it does for Gazebo: /imu/data -> covariance_relay -> /imu_relay -> EKF.
/// Auto-attaches to every RoverDriveController at scene load (set autoAttach false to stop).
/// </summary>
public class RoverImu : MonoBehaviour
{
    public static bool autoAttach = true;

    [Header("IMU output (Gazebo: /imu/data, imu_link, 100 Hz)")]
    public bool publishImu = true;
    public string imuTopic = "/imu/data";
    public string imuFrame = "imu_link";
    public float rateHz = 100f;

    [Header("Mount, rover axes (x fwd, y left, z up) from the chassis origin, m")]
    [Tooltip("Gazebo: centred, 0.20 m below the chassis origin (0.52 m above the ground).")]
    public Vector3 mountFLU = new Vector3(0f, 0f, -0.2f);

    [Header("Noise (Gazebo rover_sensors.xacro values)")]
    public bool addNoise = true;
    public double gyroStd = 0.0002, gyroBiasMean = 0.00005, gyroBiasStd = 0.00001;     // rad/s
    public double accelStd = 0.017, accelBiasMean = 0.005, accelBiasStd = 0.001;      // m/s^2
    public int seed = 1;

    [Header("Ground truth (Gazebo: /odom from OdometryPublisher; not fused by the EKF)")]
    public bool publishGroundTruth = true;
    public string groundTruthTopic = "/odom";
    public string odomFrame = "odom";
    public string baseFrame = "base_footprint";
    [Tooltip("base_footprint lies this far below the chassis origin along rover up " +
             "(Gazebo base_joint: 0.7225 m).")]
    public float footprintBelowChassis = 0.7225f;

    [Header("World pose truth for the ROS-side GPS simulator (gps_sim)")]
    public bool publishWorldPose = true;
    public string worldPoseTopic = "/unity/base_pose";
    public string worldFrame = "unity_world";

    ROSConnection ros;
    RoverDriveController rc;
    MobilityBridge bridge;
    ArticulationBody chassis;
    System.Random rng;
    readonly double[] gyroBias = new double[3], accelBias = new double[3];

    double lastT = double.NaN, nextDue = double.NaN, prevSampleT = double.NaN;
    Vector3 prevImuVel;
    bool haveStart;
    double[,] r0 = new double[3, 3];     // odom frame: start heading about world up (levelled)
    double[] p0 = new double[3];         // start position of base_footprint, ROS-world
    int published;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void AttachToRovers()
    {
        if (!autoAttach) return;
        foreach (var r in FindObjectsByType<RoverDriveController>(FindObjectsSortMode.None))
            if (r.GetComponent<RoverImu>() == null) r.gameObject.AddComponent<RoverImu>();
    }

    void Start()
    {
        rc = GetComponent<RoverDriveController>();
        ros = ROSConnection.GetOrCreateInstance();
        if (publishImu) ros.RegisterPublisher<ImuMsg>(imuTopic);
        if (publishGroundTruth) ros.RegisterPublisher<OdometryMsg>(groundTruthTopic);
        if (publishWorldPose) ros.RegisterPublisher<PoseStampedMsg>(worldPoseTopic);
        rng = new System.Random(seed);
        for (int i = 0; i < 3; i++)
        {
            gyroBias[i] = Bias(gyroBiasMean, gyroBiasStd);
            accelBias[i] = Bias(accelBiasMean, accelBiasStd);
        }
        Debug.Log($"[RoverImu] {(publishImu ? imuTopic : "imu off")} ({imuFrame}, {rateHz:F0} Hz, " +
                  $"mount {mountFLU} m FLU from the chassis origin, noise {(addNoise ? "on" : "off")})" +
                  (publishGroundTruth ? $", ground truth on {groundTruthTopic}" : "") +
                  (publishWorldPose ? $", world pose on {worldPoseTopic}" : ""));
    }

    // Unity calls this before each automatic physics step; in lockstep MobilityBridge calls
    // it before each Physics.Simulate. Either way the state is the one at PhysicsTimeNow.
    void FixedUpdate() => Tick();

    public void Tick()
    {
        if (rc == null || ros == null) return;
        if (chassis == null) chassis = rc.chassis;
        if (chassis == null || rc.roverForward == Vector3.zero) return;   // not initialised yet
        if (bridge == null) bridge = GetComponent<MobilityBridge>();
        double t = bridge != null ? bridge.PhysicsTimeNow : Time.fixedTimeAsDouble;
        if (double.IsNaN(t)) return;
        if (!double.IsNaN(lastT) && t <= lastT + 1e-9)
        {
            if (t < lastT - 1e-6) { lastT = nextDue = prevSampleT = double.NaN; }   // clock reset
            else return;                                                            // same state
        }
        lastT = t;
        double period = 1.0 / Mathf.Max(1f, rateHz);
        if (double.IsNaN(nextDue)) nextDue = t;
        if (t + 1e-9 < nextDue) return;
        nextDue += period;
        if (nextDue <= t + 1e-9) nextDue = t + period;          // fell behind: restart the phase

        // Rover axes in Unity world coordinates (physical directions), orthonormalised.
        Transform ct = chassis.transform;
        Vector3 x = ct.TransformDirection(rc.roverForward).normalized;
        Vector3 z = ct.TransformDirection(rc.roverUp);
        z = (z - Vector3.Dot(z, x) * x).normalized;
        Vector3 y = -ct.TransformDirection(rc.roverRight);
        y = (y - Vector3.Dot(y, x) * x - Vector3.Dot(y, z) * z).normalized;

        Vector3 origin = ct.position;
        Vector3 imuPos = origin + x * mountFLU.x + y * mountFLU.y + z * mountFLU.z;
        Vector3 imuVel = chassis.GetPointVelocity(imuPos);
        // Unity is left-handed: the right-handed (ROS) rotation vector is the negative.
        Vector3 w = -chassis.angularVelocity;

        double[,] r = Basis(x, y, z);
        var stamp = MobilityBridge.ToTimeMsg(t);

        if (publishImu)
        {
            Vector3 acc = Vector3.zero;
            if (!double.IsNaN(prevSampleT) && t - prevSampleT > 1e-6)
                acc = (imuVel - prevImuVel) / (float)(t - prevSampleT);
            Vector3 f = acc - Physics.gravity;                    // specific force
            double[] gyro = { Vector3.Dot(w, x), Vector3.Dot(w, y), Vector3.Dot(w, z) };
            double[] accel = { Vector3.Dot(f, x), Vector3.Dot(f, y), Vector3.Dot(f, z) };
            if (addNoise)
                for (int i = 0; i < 3; i++)
                {
                    gyro[i] += gyroBias[i] + gyroStd * Gauss();
                    accel[i] += accelBias[i] + accelStd * Gauss();
                }
            double gv = gyroStd * gyroStd, av = accelStd * accelStd, ov = 1e-4;
            ros.Publish(imuTopic, new ImuMsg
            {
                header = new HeaderMsg { frame_id = imuFrame, stamp = stamp },
                orientation = Quat(r),
                orientation_covariance = new[] { ov, 0, 0, 0, ov, 0, 0, 0, ov },
                angular_velocity = new Vector3Msg(gyro[0], gyro[1], gyro[2]),
                angular_velocity_covariance = new[] { gv, 0, 0, 0, gv, 0, 0, 0, gv },
                linear_acceleration = new Vector3Msg(accel[0], accel[1], accel[2]),
                linear_acceleration_covariance = new[] { av, 0, 0, 0, av, 0, 0, 0, av },
            });
        }
        prevImuVel = imuVel;
        prevSampleT = t;

        Vector3 foot = origin - z * footprintBelowChassis;
        if (publishWorldPose)
        {
            double[] pw = Ros(foot);
            ros.Publish(worldPoseTopic, new PoseStampedMsg
            {
                header = new HeaderMsg { frame_id = worldFrame, stamp = stamp },
                pose = new PoseMsg { position = new PointMsg(pw[0], pw[1], pw[2]), orientation = Quat(r) },
            });
        }
        if (publishGroundTruth)
        {
            double[] p = Ros(foot);
            if (!haveStart)
            {
                double yaw0 = System.Math.Atan2(r[1, 0], r[0, 0]);    // heading of rover x
                double c = System.Math.Cos(yaw0), sn = System.Math.Sin(yaw0);
                r0 = new double[,] { { c, -sn, 0 }, { sn, c, 0 }, { 0, 0, 1 } };
                p0 = p; haveStart = true;
            }
            // Pose relative to the start pose: p_rel = R0^T (p - p0), R_rel = R0^T R.
            double[] d = { p[0] - p0[0], p[1] - p0[1], p[2] - p0[2] };
            double[] pr = new double[3];
            double[,] rr = new double[3, 3];
            for (int i = 0; i < 3; i++)
            {
                for (int k = 0; k < 3; k++) pr[i] += r0[k, i] * d[k];
                for (int j = 0; j < 3; j++)
                    for (int k = 0; k < 3; k++) rr[i, j] += r0[k, i] * r[k, j];
            }
            Vector3 fv = chassis.GetPointVelocity(foot);
            var odom = new OdometryMsg
            {
                header = new HeaderMsg { frame_id = odomFrame, stamp = stamp },
                child_frame_id = baseFrame,
            };
            odom.pose.pose.position = new PointMsg(pr[0], pr[1], pr[2]);
            odom.pose.pose.orientation = Quat(rr);
            odom.twist.twist.linear = new Vector3Msg(Vector3.Dot(fv, x), Vector3.Dot(fv, y), Vector3.Dot(fv, z));
            odom.twist.twist.angular = new Vector3Msg(Vector3.Dot(w, x), Vector3.Dot(w, y), Vector3.Dot(w, z));
            ros.Publish(groundTruthTopic, odom);
        }
        if (published++ == 0)
            Debug.Log($"[RoverImu] first sample at physics t {t:F3}; IMU {Vector3.Distance(imuPos, origin):F2} m " +
                      $"from the chassis origin");
    }

    // -- helpers -----------------------------------------------------------------------

    /// Unity world vector -> ROS world coordinates (x = Unity z, y = -Unity x, z = Unity y).
    static double[] Ros(Vector3 v) => new double[] { v.z, -v.x, v.y };

    /// Rotation matrix whose columns are the rover axes in ROS-world coordinates.
    static double[,] Basis(Vector3 x, Vector3 y, Vector3 z)
    {
        double[] a = Ros(x), b = Ros(y), c = Ros(z);
        return new double[,] { { a[0], b[0], c[0] }, { a[1], b[1], c[1] }, { a[2], b[2], c[2] } };
    }

    static QuaternionMsg Quat(double[,] m)
    {
        double tr = m[0, 0] + m[1, 1] + m[2, 2], qw, qx, qy, qz;
        if (tr > 0)
        {
            double s = System.Math.Sqrt(tr + 1.0) * 2;
            qw = 0.25 * s; qx = (m[2, 1] - m[1, 2]) / s; qy = (m[0, 2] - m[2, 0]) / s; qz = (m[1, 0] - m[0, 1]) / s;
        }
        else if (m[0, 0] > m[1, 1] && m[0, 0] > m[2, 2])
        {
            double s = System.Math.Sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2;
            qw = (m[2, 1] - m[1, 2]) / s; qx = 0.25 * s; qy = (m[0, 1] + m[1, 0]) / s; qz = (m[0, 2] + m[2, 0]) / s;
        }
        else if (m[1, 1] > m[2, 2])
        {
            double s = System.Math.Sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2;
            qw = (m[0, 2] - m[2, 0]) / s; qx = (m[0, 1] + m[1, 0]) / s; qy = 0.25 * s; qz = (m[1, 2] + m[2, 1]) / s;
        }
        else
        {
            double s = System.Math.Sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2;
            qw = (m[1, 0] - m[0, 1]) / s; qx = (m[0, 2] + m[2, 0]) / s; qy = (m[1, 2] + m[2, 1]) / s; qz = 0.25 * s;
        }
        double n = System.Math.Sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
        return new QuaternionMsg(qx / n, qy / n, qz / n, qw / n);
    }

    double Gauss()
    {
        double u1 = 1.0 - rng.NextDouble(), u2 = rng.NextDouble();
        return System.Math.Sqrt(-2.0 * System.Math.Log(u1)) * System.Math.Cos(2.0 * System.Math.PI * u2);
    }

    /// Gazebo's bias: drawn once from N(mean, std), random sign.
    double Bias(double mean, double std) => (rng.NextDouble() < 0.5 ? -1 : 1) * (mean + std * Gauss());
}
