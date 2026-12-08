using System.Collections.Generic;
using UnityEngine;

/// ros_mobility TEST BED (tools/testbed, docs/TESTBED.md): one course with a lane per
/// test case, built at Play on the flat ground. Lane i starts at x = X0 + i * SPACING, its
/// road runs along world +Z. The rover is teleported to a lane by TestBedManager.
///
/// A lane = a road profile (piecewise slopes, smoothed over 0.6 m like tools/unity_slope)
/// plus optional features: a low-friction patch, a wall (height, face friction) and a sand
/// zone (TestBedTerrainForces: low grip + resistance that grows while the wheels spin).
/// "side" lanes are approached sideways: the rover faces -X, so the road is on its right
/// (scripted_drive slope_side crabs right).
public class TestBedCourse : MonoBehaviour
{
    public const float X0 = -175f, SPACING = 35f, WIDTH = 12f, DS = 0.05f, LEN = 30f;

    public class Lane
    {
        public string name, title, facing = "fwd";
        public List<(float s, float deg)> steps = new List<(float, float)>();  // slope changes
        public float patchS0 = -1, patchS1 = -1, patchMu = 0.08f;
        public float wallS = -1, wallH = 1, wallMu = -1;
        public float sandS0 = -1, sandS1 = -1;
        public int index;
        public Vector3 Origin => new Vector3(X0 + index * SPACING, 0f, 0f);
    }

    public static readonly List<Lane> Lanes = new List<Lane>();

    static Lane Hill(string name, string title, float deg, string facing = "fwd")
    {
        var l = new Lane { name = name, title = title, facing = facing };
        l.steps.Add((3f, deg)); l.steps.Add((8f, -deg)); l.steps.Add((11f, -deg)); l.steps.Add((16f, deg));
        return l;
    }

    static TestBedCourse()
    {
        Lanes.Add(new Lane { name = "flat", title = "Flat pad" });
        Lanes.Add(Hill("ramp15", "Ramp 15 deg (up, plateau, down)", 15f));
        Lanes.Add(Hill("ramp25", "Ramp 25 deg (up, plateau, down)", 25f));
        var r35 = new Lane { name = "ramp35", title = "Long 35 deg climb (beyond the motors)" };
        r35.steps.Add((3f, 35f)); r35.steps.Add((13f, -35f));
        Lanes.Add(r35);
        Lanes.Add(Hill("side15", "Side slope 15 deg (crab across)", 15f, "side"));
        Lanes.Add(Hill("side25", "Side slope 25 deg (crab across)", 25f, "side"));
        var slip = Hill("slip15", "Ramp 15 deg with an icy patch (mu 0.08, 4.5-6.5 m)", 15f);
        slip.patchS0 = 4.5f; slip.patchS1 = 6.5f; slip.patchMu = 0.08f;
        Lanes.Add(slip);
        var sand = new Lane { name = "sand", title = "Sand (3-15 m), with a 12 deg sandy rise at 9 m" };
        sand.steps.Add((9f, 12f)); sand.steps.Add((13f, -12f));
        sand.sandS0 = 3f; sand.sandS1 = 15f;
        Lanes.Add(sand);
        Lanes.Add(new Lane { name = "curb03", title = "0.3 m curb at 5 m", wallS = 5f, wallH = 0.3f });
        Lanes.Add(new Lane { name = "wall05", title = "0.5 m step at 5 m", wallS = 5f, wallH = 0.5f });
        Lanes.Add(new Lane { name = "wall10g", title = "1 m grippy wall at 5 m (tipping)", wallS = 5f, wallH = 1f, wallMu = 1.2f });
        Lanes.Add(new Lane { name = "wall10s", title = "1 m slippery wall at 5 m (stall)", wallS = 5f, wallH = 1f, wallMu = 0f });
        for (int i = 0; i < Lanes.Count; i++) Lanes[i].index = i;
    }

    public static Lane Find(string name) => Lanes.Find(l => l.name == name);

    static float Smooth(float s, float s0, float s1)
    {
        if (s <= s0) return 0f;
        if (s >= s1) return 1f;
        float x = (s - s0) / (s1 - s0);
        return x * x * (3f - 2f * x);
    }

    public static float SlopeAt(Lane l, float s)      // rad, + = uphill along the road
    {
        float a = 0f;
        foreach (var (s0, deg) in l.steps) a += Mathf.Deg2Rad * deg * Smooth(s, s0, s0 + 0.6f);
        return a;
    }

    public static float HeightAt(Lane l, float s)
    {
        float h = 0f, sp = 0f;
        for (float x = DS; x <= s + 1e-4f; x += DS) { h += Mathf.Tan(SlopeAt(l, 0.5f * (x + sp))) * (x - sp); sp = x; }
        return h;
    }

    void Start()
    {
        foreach (var l in Lanes) Build(l);
        Debug.Log($"[TestBed] course built: {Lanes.Count} lanes");
    }

    static readonly Color[] tint = { new Color(0.55f, 0.55f, 0.58f), new Color(0.62f, 0.6f, 0.55f) };

    void Build(Lane l)
    {
        Vector3 o = l.Origin, f = Vector3.forward, right = Vector3.right;
        bool road = l.steps.Count > 0 || l.patchS0 >= 0 || l.sandS0 >= 0;
        if (road)
        {
            if (l.patchS0 >= 0f)
            {
                var ice = new PhysicsMaterial("TestBedIce") { dynamicFriction = l.patchMu, staticFriction = l.patchMu, frictionCombine = PhysicsMaterialCombine.Minimum };
                Road(l, o, f, right, 1f, l.patchS0, null, Color.gray);
                Road(l, o, f, right, l.patchS0, l.patchS1, ice, new Color(0.7f, 0.85f, 1f));
                Road(l, o, f, right, l.patchS1, LEN, null, Color.gray);
            }
            else if (l.sandS0 >= 0f)
            {
                var sandMat = new PhysicsMaterial("TestBedSand") { dynamicFriction = 0.5f, staticFriction = 0.55f, frictionCombine = PhysicsMaterialCombine.Minimum };
                Road(l, o, f, right, 1f, l.sandS0, null, Color.gray);
                var go = Road(l, o, f, right, l.sandS0, l.sandS1, sandMat, new Color(0.86f, 0.74f, 0.47f));
                go.name = $"TestBedSand_{l.name}";
                Road(l, o, f, right, l.sandS1, LEN, null, Color.gray);
            }
            else Road(l, o, f, right, 1f, LEN, null, tint[l.index % 2]);
        }
        if (l.wallS > 0f)
        {
            var wall = GameObject.CreatePrimitive(PrimitiveType.Cube);
            wall.name = $"TestBedWall_{l.name}";
            wall.transform.position = o + f * (l.wallS + 0.15f) + Vector3.up * (HeightAt(l, l.wallS) + 0.5f * l.wallH);
            wall.transform.rotation = Quaternion.LookRotation(f, Vector3.up);
            wall.transform.localScale = new Vector3(WIDTH, l.wallH, 0.3f);
            wall.GetComponent<Renderer>().material.color = l.wallMu == 0f ? new Color(0.6f, 0.8f, 1f) : new Color(0.65f, 0.4f, 0.3f);
            if (l.wallMu >= 0f)
                wall.GetComponent<Collider>().sharedMaterial = new PhysicsMaterial("TestBedWallFace")
                { dynamicFriction = l.wallMu, staticFriction = l.wallMu, frictionCombine = l.wallMu == 0f ? PhysicsMaterialCombine.Minimum : PhysicsMaterialCombine.Maximum };
        }
        // lane markers: a start line and a sign post
        var line = GameObject.CreatePrimitive(PrimitiveType.Cube);
        Destroy(line.GetComponent<Collider>());
        line.transform.position = o + Vector3.up * 0.005f + (l.facing == "side" ? -right * 2.5f : -f * 1.2f);
        line.transform.localScale = l.facing == "side" ? new Vector3(0.1f, 0.01f, 3f) : new Vector3(3f, 0.01f, 0.1f);
        line.GetComponent<Renderer>().material.color = Color.white;
    }

    GameObject Road(Lane l, Vector3 o, Vector3 f, Vector3 right, float sa, float sb, PhysicsMaterial mat, Color c)
    {
        var v = new List<Vector3>();
        var tri = new List<int>();
        float h = 0f, sPrev = 0f;
        for (float s = 0f; s <= sb + 1e-4f; s += DS)
        {
            if (s > 0f) h += Mathf.Tan(SlopeAt(l, 0.5f * (s + sPrev))) * (s - sPrev);
            sPrev = s;
            if (s < sa - 1e-4f) continue;
            Vector3 p = o + f * s + Vector3.up * (h + 0.001f);
            v.Add(p - right * (0.5f * WIDTH)); v.Add(p + right * (0.5f * WIDTH));
        }
        for (int i = 0; i + 3 < v.Count; i += 2)
        {
            int a = i, b = i + 1, cc = i + 2, d = i + 3;
            Vector3 n = Vector3.Cross(v[b] - v[a], v[cc] - v[a]);
            if (n.y >= 0f) tri.AddRange(new[] { a, b, cc, b, d, cc });
            else tri.AddRange(new[] { a, cc, b, b, cc, d });
        }
        var mesh = new Mesh { name = $"TestBedRoad_{l.name}" };
        mesh.indexFormat = UnityEngine.Rendering.IndexFormat.UInt32;
        mesh.SetVertices(v); mesh.SetTriangles(tri, 0);
        mesh.RecalculateNormals(); mesh.RecalculateBounds();
        var go = new GameObject($"TestBedRoad_{l.name}_{sa:F0}");
        go.AddComponent<MeshFilter>().sharedMesh = mesh;
        var mr = go.AddComponent<MeshRenderer>();
        mr.material = new Material(Shader.Find("Universal Render Pipeline/Lit") ?? Shader.Find("Standard")) { color = c };
        var mc = go.AddComponent<MeshCollider>();
        mc.sharedMesh = mesh;
        if (mat != null) mc.sharedMaterial = mat;
        return go;
    }
}
