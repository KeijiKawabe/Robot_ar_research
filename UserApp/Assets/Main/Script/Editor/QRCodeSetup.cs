using System.Linq;
using Meta.XR.MRUtilityKit;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

/// <summary>
/// メニュー: Tools > QR Code > AR シーンに QR 読み取りをセットアップ
/// 今開いているシーンに次を行う (シーンファイルを直接書き換えないので Unity を開いたままでよい):
///  1. MRUK がなければ "MRUK" GameObject を作って付ける。QR Code Tracking をオン、
///     Load Scene On Startup をオフ (部屋のスキャンは使わず QR だけ使うため)
///  2. QRCodeBoxPlacer を同じ GameObject に付ける
///  3. Oculus Project Config: Scene Support = Required, Anchor Support = Enabled を確認 (違えば直す)
///     → ビルド時に USE_SCENE / USE_ANCHOR_API がマニフェストへ自動で入る
///  4. 今のシーンを Build Settings の先頭に入れる
/// 最後にシーンを保存してください。
/// </summary>
public static class QRCodeSetup
{
    [MenuItem("Tools/QR Code/AR シーンに QR 読み取りをセットアップ")]
    static void Setup()
    {
        var scene = EditorSceneManager.GetActiveScene();

        // 1. MRUK
        var mruk = Object.FindAnyObjectByType<MRUK>();
        if (mruk == null)
        {
            var go = new GameObject("MRUK");
            Undo.RegisterCreatedObjectUndo(go, "Create MRUK");
            mruk = Undo.AddComponent<MRUK>(go);
            Debug.Log("[QRCodeSetup] MRUK を作成");
        }
        Undo.RecordObject(mruk, "Enable QR tracking");
        mruk.SceneSettings ??= new MRUK.MRUKSettings();
        var cfg = mruk.SceneSettings.TrackerConfiguration;
        cfg.QRCodeTrackingEnabled = true;
        mruk.SceneSettings.TrackerConfiguration = cfg;
        mruk.SceneSettings.LoadSceneOnStartup = false;
        EditorUtility.SetDirty(mruk);

        // 2. QRCodeBoxPlacer
        var placer = Object.FindAnyObjectByType<QRCodeBoxPlacer>();
        if (placer == null)
        {
            Undo.AddComponent<QRCodeBoxPlacer>(mruk.gameObject);
            Debug.Log("[QRCodeSetup] QRCodeBoxPlacer を MRUK に付けた");
        }

        // 3. Project Config
        var pc = OVRProjectConfig.CachedProjectConfig;
        bool changed = false;
        if (pc.sceneSupport != OVRProjectConfig.FeatureSupport.Required)
        {
            pc.sceneSupport = OVRProjectConfig.FeatureSupport.Required; changed = true;
        }
        if (pc.anchorSupport != OVRProjectConfig.AnchorSupport.Enabled)
        {
            pc.anchorSupport = OVRProjectConfig.AnchorSupport.Enabled; changed = true;
        }
        if (changed)
        {
            OVRProjectConfig.CommitProjectConfig(pc);
            Debug.Log("[QRCodeSetup] Oculus Project Config: Scene Support=Required, Anchor Support=Enabled に変更");
        }

        if (Object.FindAnyObjectByType<OVRManager>() == null)
            Debug.LogWarning("[QRCodeSetup] OVRManager (Camera Rig) が見つからない。Building Blocks の Camera Rig と Passthrough を入れてください");

        // 4. Build Settings
        if (!string.IsNullOrEmpty(scene.path))
        {
            var list = EditorBuildSettings.scenes.Where(s => s.path != scene.path).ToList();
            list.Insert(0, new EditorBuildSettingsScene(scene.path, true));
            EditorBuildSettings.scenes = list.ToArray();
            Debug.Log($"[QRCodeSetup] {scene.path} を Build Settings の先頭に入れた");
        }

        EditorSceneManager.MarkSceneDirty(scene);
        Selection.activeGameObject = mruk.gameObject;
        Debug.Log("[QRCodeSetup] 完了。シーンを保存してください (Ctrl+S)");
    }
}
