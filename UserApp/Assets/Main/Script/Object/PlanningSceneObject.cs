using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// この物体を MoveIt の Planning Scene に箱として入れる目印。DetectedObject のルートに付ける。
/// 大きさと向きは子にある BoxCollider から取る (なければ Renderer の範囲)。
/// 実際に送るのはシーンにある <see cref="PlanningSceneObjectsPublisher"/>。
/// </summary>
[DisallowMultipleComponent]
public class PlanningSceneObject : MonoBehaviour
{
    [Tooltip("MoveIt 上の名前 (Planning Scene では unity/<id>)。空ならこの GameObject の名前を使う")]
    [SerializeField] string objectId = "";

    [Tooltip("人が呼ぶときの名前 (例: 赤い箱)。LLM が発話から箱を選ぶのに使う。空でもよい")]
    public string label = "";

    [Tooltip("大きさと向きを取る BoxCollider。空なら子から探す")]
    [SerializeField] BoxCollider box;

    [Tooltip("MoveIt に入れるか (把持中などで一時的に外したいときに切る)")]
    public bool includeInPlanningScene = true;

    static readonly List<PlanningSceneObject> all = new List<PlanningSceneObject>();
    public static IReadOnlyList<PlanningSceneObject> All => all;

    public string ObjectId => string.IsNullOrEmpty(objectId) ? name : objectId;
    public void SetObjectId(string id) => objectId = id;

    void OnEnable() => all.Add(this);
    void OnDisable() => all.Remove(this);

    void Awake()
    {
        if (box == null) box = GetComponentInChildren<BoxCollider>(true);
    }

    /// <summary>
    /// Unity のワールド座標で、箱の中心・向き・各辺の長さ (向きのローカル軸で) を返す。
    /// </summary>
    public bool TryGetWorldBox(out Vector3 center, out Quaternion rotation, out Vector3 size)
    {
        if (box != null)
        {
            var t = box.transform;
            center = t.TransformPoint(box.center);
            rotation = t.rotation;
            var s = t.lossyScale;
            size = new Vector3(Mathf.Abs(box.size.x * s.x), Mathf.Abs(box.size.y * s.y), Mathf.Abs(box.size.z * s.z));
            return true;
        }

        var renderers = GetComponentsInChildren<Renderer>();
        if (renderers.Length == 0)
        {
            center = default; rotation = default; size = default;
            return false;
        }
        var b = renderers[0].bounds;
        for (int i = 1; i < renderers.Length; i++) b.Encapsulate(renderers[i].bounds);
        center = b.center;
        rotation = Quaternion.identity;
        size = b.size;
        return true;
    }
}
