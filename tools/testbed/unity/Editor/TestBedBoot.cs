using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

/// ros_mobility TEST BED scene builder (tools/testbed, docs/TESTBED.md). Lives only in the
/// test bed project (~/mobility_testbed by default), never in ROS_unity.
///   Menu: Mobility Test Bed > Build scene and play
///   CLI:  -executeMethod TestBedBoot.Run   (headless checks add -runSeconds N -traceOut f)
public static class TestBedBoot
{
    [MenuItem("Mobility Test Bed/Build scene and play")]
    public static void BuildAndPlay() { Build(); EditorApplication.EnterPlaymode(); }

    [MenuItem("Mobility Test Bed/Build scene only")]
    public static void BuildOnly() => Build();

    public static void Run() { Build(); EditorApplication.EnterPlaymode(); }

    static void Build()
    {
        EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
        var ground = GameObject.CreatePrimitive(PrimitiveType.Cube);
        ground.name = "Ground";
        ground.transform.localScale = new Vector3(500f, 1f, 200f);
        ground.transform.position = new Vector3(0f, -0.5f, 30f);

        var prefab = AssetDatabase.LoadAssetAtPath<GameObject>("Assets/PreFabs/urdf_full_withdifferential_coupled.prefab");
        var rover = (GameObject)PrefabUtility.InstantiatePrefab(prefab);
        float minY = float.PositiveInfinity;
        foreach (var r in rover.GetComponentsInChildren<Renderer>()) minY = Mathf.Min(minY, r.bounds.min.y);
        rover.transform.position += Vector3.up * (0.01f - minY);

        var light = new GameObject("Sun").AddComponent<Light>();
        light.type = LightType.Directional;
        light.intensity = 1.2f;
        light.shadows = LightShadows.Soft;
        light.transform.rotation = Quaternion.Euler(50f, -30f, 0f);
        RenderSettings.ambientMode = UnityEngine.Rendering.AmbientMode.Flat;
        RenderSettings.ambientLight = new Color(0.45f, 0.47f, 0.5f);

        var cam = new GameObject("TestBedCamera");
        cam.tag = "MainCamera";
        cam.AddComponent<Camera>().farClipPlane = 600f;
        cam.AddComponent<AudioListener>();
        cam.AddComponent<TestBedCamera>();

        new GameObject("TestBedCourse").AddComponent<TestBedCourse>();
        new GameObject("TestBedManager").AddComponent<TestBedManager>();
        if (System.Array.IndexOf(System.Environment.GetCommandLineArgs(), "-runSeconds") >= 0)
            new GameObject("BridgeTestRunner").AddComponent<BridgeTestRunner>();
        System.IO.Directory.CreateDirectory("Assets/TestBed");
        EditorSceneManager.SaveScene(UnityEngine.SceneManagement.SceneManager.GetActiveScene(), "Assets/TestBed/TestBed.unity");
    }
}
