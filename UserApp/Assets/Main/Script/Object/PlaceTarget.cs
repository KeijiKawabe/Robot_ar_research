using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// 箱を置く場所。机の上に置いた目印のオブジェクト (Place マテリアルの板や箱) に付ける。
///
/// Fit To Mesh = オン (既定): このオブジェクトのメッシュの大きさを置き場所の広さにし、
///   メッシュの底面の中心を「置いた箱の底面の中心が来る位置」にする。目印を動かす・拡大縮小するだけでよい。
/// Fit To Mesh = オフ: この Transform の位置 = 置いた箱の底面の中心、Area Size = 広さ (空の GameObject 用)。
/// どちらも、置くときの向きはこの Transform の Y 軸まわりの回転。
///
/// シーンにある <see cref="PlaceTargetsPublisher"/> が一覧を ROS に送る。エディタでは緑の枠で表示する。
/// </summary>
[DisallowMultipleComponent]
public class PlaceTarget : MonoBehaviour
{
    [Tooltip("指令で使う名前 (例: tray_left)。空ならこの GameObject の名前")]
    [SerializeField] string targetId = "";

    [Tooltip("LLM や人が呼ぶときの名前 (例: 左のトレー)")]
    public string label = "";

    [Tooltip("メッシュの大きさと底面から置き場所を決める")]
    public bool fitToMesh = true;

    [Tooltip("Fit To Mesh がオフのときの広さ [m] (x: 幅, y: 高さ, z: 奥行き)")]
    public Vector3 areaSize = new Vector3(0.15f, 0.1f, 0.15f);

    public Color gizmoColor = new Color(0.2f, 0.9f, 0.4f, 1f);

    static readonly List<PlaceTarget> all = new List<PlaceTarget>();
    public static IReadOnlyList<PlaceTarget> All => all;

    public string TargetId => string.IsNullOrEmpty(targetId) ? name : targetId;
    public void SetTargetId(string id) => targetId = id;

    void OnEnable() => all.Add(this);
    void OnDisable() => all.Remove(this);

    /// <summary>置くときの向き (Y 軸まわりだけ。傾きは無視する)</summary>
    public Quaternion PlaceRotation => Quaternion.Euler(0f, transform.eulerAngles.y, 0f);

    /// <summary>置いた箱の底面の中心が来る位置 (ワールド) と、置き場所の広さ (PlaceRotation の軸で, m)</summary>
    public void GetPlaceArea(out Vector3 bottomCenter, out Vector3 size)
    {
        var mf = fitToMesh ? GetComponent<MeshFilter>() : null;
        if (mf != null && mf.sharedMesh != null)
        {
            var b = mf.sharedMesh.bounds;
            bottomCenter = transform.TransformPoint(new Vector3(b.center.x, b.min.y, b.center.z));
            var s = transform.lossyScale;
            size = new Vector3(Mathf.Abs(b.size.x * s.x), Mathf.Abs(b.size.y * s.y), Mathf.Abs(b.size.z * s.z));
            // 板 (Plane / Quad) のように厚みがないときも表示できるように
            size.y = Mathf.Max(size.y, 0.01f);
            return;
        }
        bottomCenter = transform.position;
        size = areaSize;
    }

    void OnDrawGizmos()
    {
        GetPlaceArea(out var bottom, out var size);
        Gizmos.matrix = Matrix4x4.TRS(bottom, PlaceRotation, Vector3.one);
        var center = new Vector3(0f, size.y * 0.5f, 0f);
        Gizmos.color = gizmoColor;
        Gizmos.DrawWireCube(center, size);
        // 置く向き (前 = ローカル z)
        Gizmos.DrawLine(Vector3.zero, new Vector3(0f, 0f, size.z * 0.6f));
        Gizmos.matrix = Matrix4x4.identity;
#if UNITY_EDITOR
        UnityEditor.Handles.color = gizmoColor;
        UnityEditor.Handles.Label(bottom + Vector3.up * (size.y + 0.02f),
            string.IsNullOrEmpty(label) ? TargetId : $"{TargetId} ({label})");
#endif
    }
}
