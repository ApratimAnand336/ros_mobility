using System.Collections.Generic;
using UnityEngine;

/// Test-only terrain for the slope feedforward (ros_mobility docs/DYNAMIC_PID.md).
/// Builds, straight ahead of the rover's start position, a static mesh-collider road with
/// the same profile as tools/dynamic_slope_sim.py ("hill"): flat, ramp UP at `angleDeg`
/// from s = 3 m, plateau from ~8.3 m, ramp DOWN from 11 m, flat again after ~16.6 m
/// (s = distance along the rover's forward from its start centre). Transitions are
/// smoothstep blends over 0.6 m. Args: -slopeDeg <deg> (default 15), -slopeAxis forward|right
/// (right: the same road built towards the rover's right, for side-slope / crab tests),
/// -slipPatch s0,s1,mu (a low-friction stretch of the road, friction combine Minimum, so the
/// wheels spin there: for the slip detector), -wall s,h (a static box across the road at
/// distance s, h m high, 0.3 m thick: for the stall guard; a high one blocks the rover, a
/// low one is a curb that more push may climb; optional 3rd value mu: the wall face's
/// friction, combine Minimum: mu 0 = a face the wheels cannot climb, so the rover stalls
/// against it instead of climbing it).
public class SlopeRamp : MonoBehaviour
{
    public float angleDeg = 15f;
    public float width = 12f;
    public string axis = "forward";
    public float patchS0 = -1f, patchS1 = -1f, patchMu = 0.1f;
    public float wallS = -1f, wallH = 1f, wallMu = -1f;
    public float sStart = 2f, sEnd = 26f, ds = 0.05f;
    bool built;

    void Start()
    {
        var a = System.Environment.GetCommandLineArgs();
        for (int i = 0; i + 1 < a.Length; i++)
            if (a[i] == "-slopeDeg" && float.TryParse(a[i + 1], System.Globalization.NumberStyles.Float,
                    System.Globalization.CultureInfo.InvariantCulture, out var d)) angleDeg = d;
        for (int i = 0; i + 1 < a.Length; i++)
            if (a[i] == "-slopeAxis") axis = a[i + 1];
        for (int i = 0; i + 1 < a.Length; i++)
            if (a[i] == "-slipPatch")
            {
                var p = a[i + 1].Split(',');
                var ci = System.Globalization.CultureInfo.InvariantCulture;
                patchS0 = float.Parse(p[0], ci); patchS1 = float.Parse(p[1], ci);
                if (p.Length > 2) patchMu = float.Parse(p[2], ci);
            }
        for (int i = 0; i + 1 < a.Length; i++)
            if (a[i] == "-wall")
            {
                var p = a[i + 1].Split(',');
                var ci = System.Globalization.CultureInfo.InvariantCulture;
                wallS = float.Parse(p[0], ci);
                if (p.Length > 1) wallH = float.Parse(p[1], ci);
                if (p.Length > 2) wallMu = float.Parse(p[2], ci);
            }
    }

    static float Smooth(float s, float s0, float s1)
    {
        if (s <= s0) return 0f;
        if (s >= s1) return 1f;
        float x = (s - s0) / (s1 - s0);
        return x * x * (3f - 2f * x);
    }

    float SlopeAt(float s)   // rad, + = uphill along forward
    {
        float k = Mathf.Deg2Rad * angleDeg;
        return k * (Smooth(s, 3f, 3.6f) - Smooth(s, 8f, 8.6f) - Smooth(s, 11f, 11.6f) + Smooth(s, 16f, 16.6f));
    }

    void FixedUpdate()
    {
        if (built) return;
        var rc = FindFirstObjectByType<RoverDriveController>();
        if (rc == null || rc.chassis == null || rc.roverForward == Vector3.zero) return;
        built = true;
        Vector3 f = rc.chassis.transform.TransformDirection(rc.roverForward);
        f.y = 0f; f.Normalize();
        if (axis == "right") f = Vector3.Cross(Vector3.up, f).normalized;   // road to the right
        Vector3 right = Vector3.Cross(Vector3.up, f).normalized;
        Vector3 c0 = rc.chassis.transform.position; c0.y = 0f;

        float hEnd = 0f;
        if (patchS0 >= 0f && patchS1 > patchS0)
        {
            var slip = new PhysicsMaterial("SlopeRampSlip")
            {
                dynamicFriction = patchMu, staticFriction = patchMu,
                frictionCombine = PhysicsMaterialCombine.Minimum
            };
            hEnd = BuildRange(c0, f, right, sStart, patchS0, null, "SlopeRampRoadA");
            BuildRange(c0, f, right, patchS0, patchS1, slip, "SlopeRampSlipPatch");
            BuildRange(c0, f, right, patchS1, sEnd, null, "SlopeRampRoadB");
            Debug.Log($"[SlopeRamp] slip patch s {patchS0}-{patchS1} m, friction {patchMu}");
        }
        else hEnd = BuildRange(c0, f, right, sStart, sEnd, null, "SlopeRampRoad");
        float h = hEnd;
        if (wallS > 0f)
        {
            var wall = GameObject.CreatePrimitive(PrimitiveType.Cube);
            wall.name = "SlopeRampWall";
            float hw = 0f, sp = 0f;                    // road height at the wall
            for (float s = 0f; s <= wallS; s += ds) { if (s > 0f) hw += Mathf.Tan(SlopeAt(0.5f * (s + sp))) * (s - sp); sp = s; }
            wall.transform.position = c0 + f * (wallS + 0.15f) + Vector3.up * (hw + 0.5f * wallH);
            wall.transform.rotation = Quaternion.LookRotation(f, Vector3.up);
            wall.transform.localScale = new Vector3(width, wallH, 0.3f);
            if (wallMu >= 0f)
                wall.GetComponent<Collider>().sharedMaterial = new PhysicsMaterial("SlopeRampWallFace")
                {
                    dynamicFriction = wallMu, staticFriction = wallMu,
                    frictionCombine = PhysicsMaterialCombine.Minimum
                };
            Debug.Log($"[SlopeRamp] wall at s {wallS} m, {wallH} m high, face friction {(wallMu >= 0f ? wallMu.ToString() : "default")}");
        }
        Debug.Log($"[SlopeRamp] built: {angleDeg:F1} deg, axis {axis}, s {sStart}-{sEnd} m ahead, plateau height {h:F2} m " +
                  $"(end), forward {f}, start {c0}");
    }

    float BuildRange(Vector3 c0, Vector3 f, Vector3 right, float sa, float sb, PhysicsMaterial mat, string name)
    {
        var v = new List<Vector3>();
        var tri = new List<int>();
        float h = 0f, sPrev = 0f;
        for (float s = 0f; s <= sb + 1e-4f; s += ds)
        {
            if (s > 0f) h += Mathf.Tan(SlopeAt(0.5f * (s + sPrev))) * (s - sPrev);
            sPrev = s;
            if (s < sa - 1e-4f) continue;
            Vector3 p = c0 + f * s + Vector3.up * (h + 0.001f);
            v.Add(p - right * (0.5f * width));
            v.Add(p + right * (0.5f * width));
        }
        for (int i = 0; i + 3 < v.Count; i += 2)
        {
            int a = i, b = i + 1, c = i + 2, d = i + 3;
            Vector3 n = Vector3.Cross(v[b] - v[a], v[c] - v[a]);
            if (n.y >= 0f) tri.AddRange(new[] { a, b, c, b, d, c });
            else tri.AddRange(new[] { a, c, b, b, c, d });
        }
        var mesh = new Mesh { name = name + "Mesh" };
        mesh.indexFormat = UnityEngine.Rendering.IndexFormat.UInt32;
        mesh.SetVertices(v);
        mesh.SetTriangles(tri, 0);
        mesh.RecalculateNormals();
        mesh.RecalculateBounds();
        var go = new GameObject(name);
        go.AddComponent<MeshFilter>().sharedMesh = mesh;
        go.AddComponent<MeshRenderer>();
        var mc = go.AddComponent<MeshCollider>();
        mc.sharedMesh = mesh;
        if (mat != null) mc.sharedMaterial = mat;
        return h;
    }
}
