using System.Collections.Generic;
using System.Globalization;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

/// ros_mobility TEST BED: moves the rover between the lanes of TestBedCourse, sets up the
/// realistic steering (own motor + worm lock, via the test bed's patched MobilityBridge),
/// and shows an on-screen panel.
///
/// ROS (all std_msgs/String):
///   /testbed/goto    <- lane name: teleport the rover to that lane's start, stopped
///   /testbed/status  -> {"lane": .., "title": .., "t": ..} on every move (and every 2 s)
///   /testbed/hud     <- text lines from tools/testbed/testbed_monitor.py (live controller
///                       state), drawn in the panel
/// The lane buttons on the left do the same as /testbed/goto.
///
/// Command line (all optional): -steerMotor G,kt,ke,R,maxTorque (kt incl. gear
/// efficiency), -steerLock 0|1, -lane <name> (start lane).
public class TestBedManager : MonoBehaviour
{
    // Real steering (docs/DYNAMIC_PID.md section 11): PG36M555-19.2K + 30:1 worm = 576:1,
    // motor ke 0.0204 V s/rad, R 1.92 ohm (from the rated point), efficiency ~0.32
    // (planetary 0.8 x self-locking worm 0.4) folded into kt. -> ~47 N m stall, ~2 rad/s.
    public float steerGear = 576f, steerKt = 0.0204f * 0.32f, steerKe = 0.0204f, steerR = 1.92f, steerMaxT = 60f;
    public bool steerLock = true;
    public string startLane = "flat";

    RoverDriveController rc;
    MobilityBridge bridge;
    ROSConnection ros;
    bool setUp, bridgeSet;
    Vector3 spawnPos, spawnFwd, spawnRootPos;
    Quaternion spawnRot, spawnRootRot;
    ArticulationBody root;
    // spawn configuration of every part of the rover (several articulations + rigidbodies)
    readonly List<(ArticulationBody ab, Vector3 p, Quaternion r, float[] jp)> abSpawn = new List<(ArticulationBody, Vector3, Quaternion, float[])>();
    readonly List<(Rigidbody rb, Vector3 p, Quaternion r)> rbSpawn = new List<(Rigidbody, Vector3, Quaternion)>();
    string lane = "", hud = "(waiting for tools/testbed/testbed_monitor.py)";
    string pendingLane;
    float lastStatus;
    int statusCount;
    Vector2 scroll;

    void Awake()
    {
        var a = System.Environment.GetCommandLineArgs();
        var ci = CultureInfo.InvariantCulture;
        for (int i = 0; i + 1 < a.Length; i++)
        {
            if (a[i] == "-steerMotor")
            {
                var p = a[i + 1].Split(',');
                steerGear = float.Parse(p[0], ci); steerKt = float.Parse(p[1], ci);
                steerKe = float.Parse(p[2], ci); steerR = float.Parse(p[3], ci);
                if (p.Length > 4) steerMaxT = float.Parse(p[4], ci);
            }
            if (a[i] == "-steerLock") steerLock = a[i + 1] != "0";
            if (a[i] == "-lane") startLane = a[i + 1];
        }
    }

    void Update()
    {
        if (!setUp)
        {
            rc = FindFirstObjectByType<RoverDriveController>();
            if (rc == null || rc.chassis == null || rc.roverForward == Vector3.zero) return;
            spawnPos = rc.chassis.transform.position;
            spawnRot = rc.chassis.transform.rotation;
            spawnFwd = rc.chassis.transform.TransformDirection(rc.roverForward); spawnFwd.y = 0f; spawnFwd.Normalize();
            foreach (var ab in rc.transform.root.GetComponentsInChildren<ArticulationBody>())
                if (ab.isRoot) { root = ab; break; }
            if (root == null) root = rc.chassis;
            spawnRootPos = root.transform.position;
            spawnRootRot = root.transform.rotation;
            int roots = 0;
            foreach (var ab in rc.transform.root.GetComponentsInChildren<ArticulationBody>())
            {
                float[] jp = new float[ab.dofCount];
                for (int k = 0; k < ab.dofCount; k++) jp[k] = ab.jointPosition[k];
                abSpawn.Add((ab, ab.transform.position, ab.transform.rotation, jp));
                if (ab.isRoot) roots++;
            }
            foreach (var rb in rc.transform.root.GetComponentsInChildren<Rigidbody>())
                rbSpawn.Add((rb, rb.position, rb.rotation));
            Debug.Log($"[TestBed] rover: {abSpawn.Count} articulation bodies ({roots} roots), {rbSpawn.Count} rigidbodies");
            var rootGo = rc.transform.root.gameObject;
            if (rootGo.GetComponent<TestBedTerrainForces>() == null) rootGo.AddComponent<TestBedTerrainForces>();
            ros = ROSConnection.GetOrCreateInstance();
            ros.RegisterPublisher<StringMsg>("/testbed/status");
            ros.Subscribe<StringMsg>("/testbed/goto", m => pendingLane = m.data.Trim());
            ros.Subscribe<StringMsg>("/testbed/hud", m => hud = m.data);
            setUp = true;
            pendingLane = startLane;
            Debug.Log("[TestBed] manager ready");
        }
        if (!bridgeSet)
        {
            bridge = FindFirstObjectByType<MobilityBridge>();
            if (bridge != null)
            {
                bridge.steerGearRatio = steerGear; bridge.steerKt = steerKt; bridge.steerKe = steerKe;
                bridge.steerResistance = steerR; bridge.steerMaxTorque = steerMaxT;
                bridge.steerSelfLocking = steerLock;
                bridgeSet = true;
                float stall = steerGear * steerKt * bridge.busVoltage / steerR, w0 = bridge.busVoltage / (steerKe * steerGear);
                Debug.Log($"[TestBed] steering motor: gear {steerGear}, stall {stall:F1} N m, no-load {w0:F2} rad/s, " +
                          $"worm lock {(steerLock ? "ON" : "off")}");
            }
        }
        if (pendingLane != null) { var l = pendingLane; pendingLane = null; GoTo(l); }
        if (Time.realtimeSinceStartup - lastStatus > 2f) PublishStatus();
    }

    void PublishStatus()
    {
        lastStatus = Time.realtimeSinceStartup;
        if (ros == null || lane == "") return;
        var l = TestBedCourse.Find(lane);
        if (statusCount++ < 3) Debug.Log($"[TestBed] status -> lane {lane}");
        string tStr = Time.realtimeSinceStartupAsDouble.ToString("F2", CultureInfo.InvariantCulture);
        string title = l != null ? l.title.Replace("\"", "'") : "";
        ros.Publish("/testbed/status", new StringMsg("{\"lane\": \"" + lane + "\", \"title\": \"" + title + "\", \"t\": " + tStr + "}"));
    }

    public void GoTo(string name)
    {
        var l = TestBedCourse.Find(name);
        if (l == null) { Debug.LogWarning($"[TestBed] no lane {name}"); return; }
        Vector3 dir = l.facing == "side" ? Vector3.left : Vector3.forward;
        // Turn the whole rover about the chassis' spawn position by q (yaw only), then put
        // the chassis over the lane origin. The articulation ROOT is what TeleportRoot moves;
        // the chassis may be a child of it.
        // yaw only (FromToRotation picks an arbitrary axis for opposite vectors: it can
        // turn the rover upside down)
        Quaternion q = Quaternion.AngleAxis(Vector3.SignedAngle(spawnFwd, dir, Vector3.up), Vector3.up);
        Vector3 chassisAt = l.Origin + Vector3.up * (spawnPos.y + 0.03f);
        // every articulation: joints back to the spawn configuration, roots moved rigidly
        foreach (var (ab, p0, r0, jp) in abSpawn)
        {
            if (ab.dofCount == 1) ab.jointPosition = new ArticulationReducedSpace(jp[0]);
            else if (ab.dofCount == 2) ab.jointPosition = new ArticulationReducedSpace(jp[0], jp[1]);
            else if (ab.dofCount == 3) ab.jointPosition = new ArticulationReducedSpace(jp[0], jp[1], jp[2]);
            if (ab.isRoot) ab.TeleportRoot(chassisAt + q * (p0 - spawnPos), q * r0);
        }
        foreach (var (rb, p0, r0) in rbSpawn)
        {
            rb.position = chassisAt + q * (p0 - spawnPos);
            rb.rotation = q * r0;
            rb.linearVelocity = Vector3.zero;
            rb.angularVelocity = Vector3.zero;
        }
        foreach (var ab in rc.transform.root.GetComponentsInChildren<ArticulationBody>())
        {
            ab.linearVelocity = Vector3.zero;
            ab.angularVelocity = Vector3.zero;
            if (ab.dofCount == 1) ab.jointVelocity = new ArticulationReducedSpace(0f);
            else if (ab.dofCount == 2) ab.jointVelocity = new ArticulationReducedSpace(0f, 0f);
            else if (ab.dofCount == 3) ab.jointVelocity = new ArticulationReducedSpace(0f, 0f, 0f);
        }
        var terrain = rc.transform.root.GetComponent<TestBedTerrainForces>();
        if (terrain != null) terrain.ResetSinkage();
        lane = name;
        Debug.Log($"[TestBed] rover at lane {name}: {l.title}");
        PublishStatus();
    }

    // ---------------------------------------------------------------- on-screen panel
    GUIStyle box, txt, head;

    void OnGUI()
    {
        if (box == null)
        {
            box = new GUIStyle(GUI.skin.box) { alignment = TextAnchor.UpperLeft };
            txt = new GUIStyle(GUI.skin.label) { fontSize = 13, richText = true, wordWrap = false };
            txt.normal.textColor = Color.white;
            head = new GUIStyle(txt) { fontSize = 15, fontStyle = FontStyle.Bold };
        }
        // lanes
        GUILayout.BeginArea(new Rect(10, 10, 250, 30 + 26 * TestBedCourse.Lanes.Count), box);
        GUILayout.Label("Test bed lanes", head);
        foreach (var l in TestBedCourse.Lanes)
        {
            var label = (l.name == lane ? "> " : "") + l.name;
            if (GUILayout.Button(new GUIContent(label, l.title))) pendingLane = l.name;
        }
        GUILayout.EndArea();
        // live state
        float w = 560f;
        GUILayout.BeginArea(new Rect(Screen.width - w - 10, 10, w, Screen.height - 20), box);
        var cur = TestBedCourse.Find(lane);
        GUILayout.Label(cur != null ? $"{cur.name}: {cur.title}" : "no lane yet", head);
        if (rc != null && rc.chassis != null)
        {
            var e = rc.chassis.transform.eulerAngles;
            float pitch = Mathf.DeltaAngle(0f, e.x), roll = Mathf.DeltaAngle(0f, e.z);
            GUILayout.Label($"Unity truth: pitch {pitch:+0.0;-0.0} deg  roll {roll:+0.0;-0.0} deg  " +
                            $"speed {rc.chassis.linearVelocity.magnitude:0.00} m/s", txt);
        }
        scroll = GUILayout.BeginScrollView(scroll);
        GUILayout.Label(hud, txt);
        GUILayout.EndScrollView();
        GUILayout.EndArea();
        GUI.Label(new Rect(270, Screen.height - 28, 900, 24),
                  "Camera: right-drag orbit, wheel zoom, C cycles follow / free.  Drive: tools/testbed console (scripted) or the teleop window.", txt);
    }
}
