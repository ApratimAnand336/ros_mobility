using UnityEngine;

/// ros_mobility TEST BED: emulated SAND for the drive wheels (Unity's rigid contact cannot
/// dig). Added to the rover root, so MobilityBridge runs its FixedUpdate before every
/// physics step in lockstep.
///
/// Over a road named TestBedSand_* (raycast down from each drive wheel) a wheel sinks while
/// it spins and climbs out while it rolls:
///   dz/dt = k_dig |slip| |w r| - z |v| / L_out          (z capped at z_max)
/// and the sand resists with a rolling-resistance torque on the wheel and a bulldozing
/// force on the wheel's hub, both opposing the motion (dissipative: they can stop the
/// rover, never push it):
///   tau = (c_rr + k_z z) N r,   F = (c_rr + k_z z) N
/// slip = (w r - v) / max(|v|, |w r|, 0.05), v = the hub's speed along the rolling
/// direction. A rover that spins in place therefore digs itself in, the way a real one does.
public class TestBedTerrainForces : MonoBehaviour
{
    public float wheelRadius = 0.14985f;
    public float cRR = 0.06f;          // rolling resistance in sand
    public float kZ = 3.0f;            // extra resistance per m of sinkage (x N)
    public float kDig = 0.25f;         // m of sinkage per m of slipped wheel travel
    public float lOut = 0.4f;          // m of rolling to climb out of a rut
    public float zMax = 0.12f;         // m
    public float[] sink = new float[4];
    public float[] slip = new float[4];

    RoverDriveController rc;
    float weightPerWheel;

    public void ResetSinkage() { for (int i = 0; i < 4; i++) { sink[i] = 0f; slip[i] = 0f; } }

    void FixedUpdate()
    {
        if (rc == null)
        {
            rc = GetComponentInChildren<RoverDriveController>();
            if (rc == null) return;
            float m = 0f;
            foreach (var ab in rc.transform.root.GetComponentsInChildren<ArticulationBody>()) m += ab.mass;
            weightPerWheel = m * 9.81f / 4f;
        }
        if (rc.chassis == null || rc.roverForward == Vector3.zero) return;
        float dt = Time.fixedDeltaTime;
        for (int i = 0; i < 4; i++)
        {
            var d = rc.DriveJoint(i);
            if (d == null) continue;
            Vector3 p = d.transform.position;
            bool onSand = Physics.Raycast(p + Vector3.up * 0.3f, Vector3.down, out var hit, 1.2f)
                          && hit.collider.name.StartsWith("TestBedSand");
            if (!onSand) { sink[i] = Mathf.Max(0f, sink[i] - dt * 0.5f); slip[i] = 0f; continue; }
            // rolling direction: the wheel's spin axis is the joint's X; rolling dir = axis x up
            Vector3 axis = d.transform.rotation * d.anchorRotation * Vector3.right;
            Vector3 roll = Vector3.Cross(axis, hit.normal).normalized;
            float w = d.jointVelocity[0] * rc.DriveSign(i);            // rad/s, ROS sense
            Vector3 vHub = d.linearVelocity;
            float v = Vector3.Dot(vHub, roll);
            // make v positive in the wheel's forward sense: compare with the spin's sense
            float wr = w * wheelRadius;
            if (Vector3.Dot(roll, rc.chassis.transform.TransformDirection(rc.roverForward)) < 0f) v = -v;
            float s = (wr - v) / Mathf.Max(0.05f, Mathf.Max(Mathf.Abs(v), Mathf.Abs(wr)));
            slip[i] = s;
            sink[i] += dt * (kDig * Mathf.Abs(s) * Mathf.Abs(wr) - sink[i] * Mathf.Abs(v) / lOut);
            sink[i] = Mathf.Clamp(sink[i], 0f, zMax);
            float res = (cRR + kZ * sink[i]) * weightPerWheel;
            // torque on the wheel opposing its spin (smoothed sign near 0)
            float tau = -res * wheelRadius * Mathf.Clamp(w / 0.3f, -1f, 1f) * rc.DriveSign(i);
            d.AddTorque(axis * tau);
            // bulldozing on the hub opposing its motion along the rolling direction
            Vector3 vAlong = Vector3.Dot(vHub, roll) * roll;
            float sp = vAlong.magnitude;
            if (sp > 1e-4f) d.AddForce(-vAlong / sp * res * Mathf.Clamp01(sp / 0.05f));
        }
    }
}
