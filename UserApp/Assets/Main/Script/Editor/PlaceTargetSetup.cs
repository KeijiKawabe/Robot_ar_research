using UnityEditor;
using UnityEngine;

/// <summary>
/// メニュー: Tools > Place Target > 選択したオブジェクトを置き場所にする
/// 選んだオブジェクトに PlaceTarget を付け (Target Id = 名前)、Place マテリアルを当て、
/// シーンに PlaceTargetsPublisher がなければ UF_ROBOT (なければ新しい GameObject) に付ける。
/// 置き場所の目印は衝突しないように、付いている Collider を Trigger にする。
/// </summary>
public static class PlaceTargetSetup
{
    const string MaterialPath = "Assets/Main/Material/Place.mat";

    [MenuItem("Tools/Place Target/選択したオブジェクトを置き場所にする")]
    static void SetupSelected()
    {
        var mat = AssetDatabase.LoadAssetAtPath<Material>(MaterialPath);
        if (mat == null) Debug.LogWarning($"[PlaceTargetSetup] {MaterialPath} が見つからない。マテリアルは変えずに進めます");

        int n = 0;
        foreach (var go in Selection.gameObjects)
        {
            if (EditorUtility.IsPersistent(go)) continue;  // プロジェクト内のアセットは対象外
            var target = go.GetComponent<PlaceTarget>();
            if (target == null) target = Undo.AddComponent<PlaceTarget>(go);

            var r = go.GetComponent<Renderer>();
            if (r != null && mat != null)
            {
                Undo.RecordObject(r, "Set Place material");
                var mats = r.sharedMaterials;
                for (int i = 0; i < mats.Length; i++) mats[i] = mat;
                r.sharedMaterials = mats;
                r.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
            }
            foreach (var col in go.GetComponents<Collider>())
            {
                Undo.RecordObject(col, "Place target collider to trigger");
                col.isTrigger = true;
            }
            EditorUtility.SetDirty(go);
            n++;
            Debug.Log($"[PlaceTargetSetup] {go.name} を置き場所にした (Target Id: {target.TargetId})");
        }

        if (Object.FindAnyObjectByType<PlaceTargetsPublisher>() == null)
        {
            var host = GameObject.Find("UF_ROBOT");
            if (host == null)
            {
                host = new GameObject("PlaceTargetsPublisher");
                Undo.RegisterCreatedObjectUndo(host, "Create PlaceTargetsPublisher");
            }
            Undo.AddComponent<PlaceTargetsPublisher>(host);
            Debug.Log($"[PlaceTargetSetup] {host.name} に PlaceTargetsPublisher を付けた");
        }

        if (n > 0) UnityEditor.SceneManagement.EditorSceneManager.MarkSceneDirty(Selection.activeGameObject.scene);
        Debug.Log($"[PlaceTargetSetup] {n} 個を置き場所にしました。シーンを保存してください");
    }

    /// <summary>
    /// メニュー: Tools > Place Target > A ボタンで置き場所を指定できるようにする
    /// UF_ROBOT (なければ新しい GameObject) に PlaceTargetSpawner を付け、Place マテリアルを入れる。
    /// 実行中に右コントローラーの A (エディタでは P) を押すと、手元の机の上に置き場所の板が出る。
    /// </summary>
    [MenuItem("Tools/Place Target/A ボタンで置き場所を指定できるようにする")]
    static void SetupSpawner()
    {
        var spawner = Object.FindAnyObjectByType<PlaceTargetSpawner>();
        if (spawner == null)
        {
            var host = GameObject.Find("UF_ROBOT");
            if (host == null)
            {
                host = new GameObject("PlaceTargetSpawner");
                Undo.RegisterCreatedObjectUndo(host, "Create PlaceTargetSpawner");
            }
            spawner = Undo.AddComponent<PlaceTargetSpawner>(host);
        }
        var mat = AssetDatabase.LoadAssetAtPath<Material>(MaterialPath);
        var so = new SerializedObject(spawner);
        if (mat != null) so.FindProperty("material").objectReferenceValue = mat;
        so.ApplyModifiedProperties();

        if (Object.FindAnyObjectByType<PlaceTargetsPublisher>() == null)
        {
            Undo.AddComponent<PlaceTargetsPublisher>(spawner.gameObject);
            Debug.Log($"[PlaceTargetSetup] {spawner.gameObject.name} に PlaceTargetsPublisher を付けた");
        }
        Selection.activeGameObject = spawner.gameObject;
        UnityEditor.SceneManagement.EditorSceneManager.MarkSceneDirty(spawner.gameObject.scene);
        Debug.Log($"[PlaceTargetSetup] {spawner.gameObject.name} に PlaceTargetSpawner を付けました。" +
                  "実行中に右コントローラーの A (エディタでは P) で置き場所を出せます。シーンを保存してください");
    }

    [MenuItem("Tools/Place Target/選択したオブジェクトを置き場所にする", true)]
    static bool Validate() => Selection.gameObjects.Length > 0;
}
