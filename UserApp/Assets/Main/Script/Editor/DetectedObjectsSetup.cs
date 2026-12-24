using UnityEditor;
using UnityEngine;
using UnityEngine.Rendering;

/// <summary>
/// メニュー: Tools > Detected Objects > 目印の Prefab を作ってシーンに置く
///  1. 半透明のマテリアル Assets/Main/Material/DetectedMarker.mat と、小さな箱の Prefab
///     Assets/Main/Prefabs/DetectedMarker.prefab (2.5 cm 角) を作る (もうあれば作らない。見た目は自由に変えてよい)
///  2. シーンに DetectedObjectsOverlay が無ければ UF_ROBOT (なければ新しい GameObject) に付け、Prefab を入れる
/// 実行中は、ROS (desk_objects.py → /scene/objects) から届いた箱の上にこの Prefab が浮かぶ。
/// </summary>
public static class DetectedObjectsSetup
{
    const string MaterialPath = "Assets/Main/Material/DetectedMarker.mat";
    const string PrefabPath = "Assets/Main/Prefabs/DetectedMarker.prefab";
    const float MarkerSize = 0.025f;

    [MenuItem("Tools/Detected Objects/目印の Prefab を作ってシーンに置く")]
    static void Setup()
    {
        var prefab = AssetDatabase.LoadAssetAtPath<GameObject>(PrefabPath) ?? CreatePrefab();

        var overlay = Object.FindAnyObjectByType<DetectedObjectsOverlay>();
        if (overlay == null)
        {
            var host = GameObject.Find("UF_ROBOT");
            if (host == null)
            {
                host = new GameObject("DetectedObjectsOverlay");
                Undo.RegisterCreatedObjectUndo(host, "Create DetectedObjectsOverlay");
            }
            overlay = Undo.AddComponent<DetectedObjectsOverlay>(host);
        }
        var so = new SerializedObject(overlay);
        so.FindProperty("markerPrefab").objectReferenceValue = prefab;
        so.ApplyModifiedProperties();

        if (Object.FindAnyObjectByType<PlanningSceneObjectsPublisher>() is PlanningSceneObjectsPublisher pub && pub.enabled)
        {
            Debug.LogWarning($"[DetectedObjectsSetup] {pub.gameObject.name} の PlanningSceneObjectsPublisher が有効。" +
                             "カメラの検出と同じトピックで上書きし合うので、カメラを使うときは無効にしてください");
        }
        Selection.activeGameObject = overlay.gameObject;
        UnityEditor.SceneManagement.EditorSceneManager.MarkSceneDirty(overlay.gameObject.scene);
        Debug.Log($"[DetectedObjectsSetup] {overlay.gameObject.name} の DetectedObjectsOverlay に {PrefabPath} を入れました。シーンを保存してください");
    }

    static GameObject CreatePrefab()
    {
        var mat = AssetDatabase.LoadAssetAtPath<Material>(MaterialPath);
        if (mat == null)
        {
            var shader = Shader.Find("Universal Render Pipeline/Unlit") ?? Shader.Find("Sprites/Default");
            mat = new Material(shader);
            var c = new Color(1f, 1f, 1f, 0.45f);   // 色は実行時に箱の色 (赤・緑・青) に変わる。透明度はこの値
            if (mat.HasProperty("_BaseColor")) mat.SetColor("_BaseColor", c);
            if (mat.HasProperty("_Color")) mat.SetColor("_Color", c);
            if (mat.HasProperty("_Surface"))
            {
                mat.SetFloat("_Surface", 1f);       // Transparent
                mat.SetFloat("_Blend", 0f);         // Alpha
                mat.SetFloat("_SrcBlend", (float)BlendMode.SrcAlpha);
                mat.SetFloat("_DstBlend", (float)BlendMode.OneMinusSrcAlpha);
                mat.SetFloat("_ZWrite", 0f);
                mat.EnableKeyword("_SURFACE_TYPE_TRANSPARENT");
                mat.renderQueue = (int)RenderQueue.Transparent;
            }
            AssetDatabase.CreateAsset(mat, MaterialPath);
        }

        var go = GameObject.CreatePrimitive(PrimitiveType.Cube);
        go.name = "DetectedMarker";
        Object.DestroyImmediate(go.GetComponent<Collider>());
        go.transform.localScale = Vector3.one * MarkerSize;
        var r = go.GetComponent<Renderer>();
        r.sharedMaterial = mat;
        r.shadowCastingMode = ShadowCastingMode.Off;
        var prefab = PrefabUtility.SaveAsPrefabAsset(go, PrefabPath);
        Object.DestroyImmediate(go);
        AssetDatabase.SaveAssets();
        Debug.Log($"[DetectedObjectsSetup] {PrefabPath} を作りました");
        return prefab;
    }
}
