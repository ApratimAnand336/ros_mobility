using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

/// ros_mobility's slope-test variant of ROS_unity/Tools/MobilityBridgeTest/BridgeBoot.cs.
/// Copied into the THROWAWAY test project only (run_lockstep_test.sh with SLOPE_TEST=1);
/// never touches ROS_unity's Assets or any of its scenes. Same flat ground and rover as the
/// original, plus SlopeRamp, which builds the ramp at Play once the rover knows its forward
/// direction.
public static class BridgeBoot
{
    public static void Run()
    {
        EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
        var ground = GameObject.CreatePrimitive(PrimitiveType.Cube);
        ground.name = "Ground";
        ground.transform.localScale = new Vector3(400f, 1f, 400f);
        ground.transform.position = new Vector3(0f, -0.5f, 0f);

        var prefab = AssetDatabase.LoadAssetAtPath<GameObject>("Assets/PreFabs/urdf_full_withdifferential_coupled.prefab");
        var rover = (GameObject)PrefabUtility.InstantiatePrefab(prefab);
        float minY = float.PositiveInfinity;
        foreach (var r in rover.GetComponentsInChildren<Renderer>()) minY = Mathf.Min(minY, r.bounds.min.y);
        rover.transform.position += Vector3.up * (0.01f - minY);

        new GameObject("BridgeTestRunner").AddComponent<BridgeTestRunner>();
        new GameObject("SlopeRamp").AddComponent<SlopeRamp>();
        EditorSceneManager.SaveScene(UnityEngine.SceneManagement.SceneManager.GetActiveScene(), "Assets/Test/BridgeSlope.unity");
        EditorApplication.EnterPlaymode();
    }
}
