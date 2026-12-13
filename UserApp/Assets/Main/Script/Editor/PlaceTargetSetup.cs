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

    [MenuItem("Tools/Place Target/選択したオブジェクトを置き場所にする", true)]
    static bool Validate() => Selection.gameObjects.Length > 0;
}
