using System;
using System.Collections.Generic;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

/// <summary>
/// ROS 側のカメラ (RealSense) が見つけた箱を、実物の箱に重ねて表示する。
///
/// ROS の desk_objects.py が /scene/objects (std_msgs/String, JSON) に、机の座標 (QR A・B 基準) で箱の一覧を送る。
/// Quest も同じ QR A・B から机の原点 (<see cref="DeskQrReference.deskOrigin"/>) を作っているので、
/// 受け取った位置を机の原点の子として置くだけで実物に重なる。ロボットの位置合わせは要らない。
///
/// ROS の机の座標 (x: A→B, y: 上から見て x の左, z: 上) → Unity の机の座標は (x, z, y)。
/// 向きは z 軸まわりの yaw_deg (反時計回り) → Unity では Y 軸まわりに -yaw_deg。
///
/// 表示のしかた:
///  - markerPrefab あり (おすすめ): 見つかった箱の上に、その Prefab (小さな半透明の箱) を浮かせて出す。大きさは Prefab のまま
///  - markerPrefab なし: 箱と同じ大きさの半透明の立方体を、実物に重ねて出す
/// Prefab は メニュー Tools > Detected Objects > 目印の Prefab を作ってシーンに置く で作れる。
///
/// シーンのどこかに 1 つ付ける。箱は表示するだけで、MoveIt には送らない
/// (同じシーンで PlanningSceneObjectsPublisher を動かすと、カメラの検出と上書きし合うので止めておく)。
/// </summary>
public class DetectedObjectsOverlay : MonoBehaviour
{
    [SerializeField] string topic = "/scene/objects";

    [Tooltip("机の基準。空ならシーンから探す")]
    [SerializeField] DeskQrReference desk;

    [Tooltip("見つかった箱の上に出す目印 (小さな半透明の箱の Prefab)。空なら箱と同じ大きさの立方体を重ねる")]
    [SerializeField] GameObject markerPrefab;

    [Tooltip("目印を箱の上面からどれだけ上に浮かせるか [m] (目印の中心まで)")]
    [SerializeField] float hoverHeight = 0.04f;

    [Tooltip("目印の色を箱の色 (color の red / green / blue) に合わせる")]
    [SerializeField] bool tintMarker = true;

    [Tooltip("箱の見た目に使うマテリアル (半透明のものを入れる)。空なら色だけ付けた簡単なものを作る")]
    [SerializeField] Material material;

    [Tooltip("実物より少し大きく描く量 [m] (実物の面と重なってちらつくのを防ぐ)")]
    [SerializeField] float padding = 0.004f;

    [Tooltip("重ねる箱の不透明度 (material が空のとき)")]
    [Range(0.05f, 1f)] [SerializeField] float alpha = 0.35f;

    [Tooltip("この秒数だけ一覧が届かなければ、箱を消す (ROS が止まった)")]
    [SerializeField] float timeout = 3f;

    [Serializable] class ObjectJson { public string id; public string label; public string color; public float[] size; public float[] position; public float yaw_deg; }
    [Serializable] class BaseJson { public float[] position; public float yaw_deg; }
    [Serializable] class SceneJson { public string frame_id; public BaseJson robot_base; public List<ObjectJson> objects = new List<ObjectJson>(); }

    /// <summary>机から見たロボットの根元 (link_base)。まだ届いていなければ null。仮想のロボットを置くのに使える。</summary>
    public Pose? RobotBaseOnDesk { get; private set; }

    readonly Dictionary<string, GameObject> boxes = new Dictionary<string, GameObject>();
    readonly HashSet<string> seen = new HashSet<string>();
    float lastReceived = -1f;

    public bool HasFreshBase => RobotBaseOnDesk.HasValue && lastReceived >= 0 && Time.time - lastReceived < timeout;

    void Start()
    {
        if (!GetComponent<GhostPreview>()) gameObject.AddComponent<GhostPreview>();
        if (!GetComponent<ObstacleOverlay>()) gameObject.AddComponent<ObstacleOverlay>();
        if (desk == null) desk = FindFirstObjectByType<DeskQrReference>();
        if (desk == null) Debug.LogWarning("[DetectedObjectsOverlay] DeskQrReference が見つからない。desk を設定してください");
        ROSConnection.GetOrCreateInstance().Subscribe<StringMsg>(topic, OnObjects);
        Debug.Log($"[DetectedObjectsOverlay] {topic} を購読");
    }

    void Update()
    {
        // 机の基準がまだ決まっていない間 (QR を読めていない) と、ROS が止まっている間は見せない
        bool show = desk != null && desk.IsReady && lastReceived >= 0f && Time.time - lastReceived < timeout;
        foreach (var box in boxes.Values)
        {
            if (box.activeSelf != show) box.SetActive(show);
        }
    }

    // ROSConnection はメインスレッドでコールバックを呼ぶので、ここで直接触ってよい
    void OnObjects(StringMsg msg)
    {
        SceneJson scene;
        try { scene = JsonUtility.FromJson<SceneJson>(msg.data); }
        catch (ArgumentException e) { Debug.LogWarning($"[DetectedObjectsOverlay] JSON が読めない: {e.Message}"); return; }
        if (scene == null || scene.frame_id != "desk" || scene.objects == null || desk == null || desk.deskOrigin == null) return;
        lastReceived = Time.time;

        if (scene.robot_base != null && scene.robot_base.position != null && scene.robot_base.position.Length >= 3)
            RobotBaseOnDesk = new Pose(ToUnity(scene.robot_base.position), Quaternion.Euler(0f, -scene.robot_base.yaw_deg, 0f));

        seen.Clear();
        foreach (var o in scene.objects)
        {
            if (o == null || string.IsNullOrEmpty(o.id) || o.position == null || o.position.Length < 3 || o.size == null || o.size.Length < 3) continue;
            seen.Add(o.id);
            if (!boxes.TryGetValue(o.id, out var box))
            {
                box = CreateBox(o.id, string.IsNullOrEmpty(o.color) ? o.id : o.color);
                box.SetActive(desk.IsReady);
                boxes[o.id] = box;
            }
            box.transform.localRotation = Quaternion.Euler(0f, -o.yaw_deg, 0f);
            if (markerPrefab != null)
            {
                // 箱の上面 (中心 + 高さの半分) の上に浮かせる。大きさは Prefab のまま
                box.transform.localPosition = ToUnity(o.position) + Vector3.up * (o.size[2] * 0.5f + hoverHeight);
            }
            else
            {
                box.transform.localPosition = ToUnity(o.position);
                // 大きさも (x, y, z)_ROS -> (x, z, y)_Unity
                box.transform.localScale = new Vector3(o.size[0], o.size[2], o.size[1]) + Vector3.one * (2f * padding);
            }
        }

        // 一覧から消えた箱 (見失った・取り除いた) は消す
        var gone = new List<string>();
        foreach (var id in boxes.Keys)
        {
            if (!seen.Contains(id)) gone.Add(id);
        }
        foreach (var id in gone)
        {
            Destroy(boxes[id]);
            boxes.Remove(id);
        }
    }

    static Vector3 ToUnity(float[] p) => new Vector3(p[0], p[2], p[1]);

    GameObject CreateBox(string id, string colorName)
    {
        if (markerPrefab != null)
        {
            var marker = Instantiate(markerPrefab, desk.deskOrigin, false);
            marker.name = $"Detected_{id}";
            foreach (var c in marker.GetComponentsInChildren<Collider>()) Destroy(c);   // 表示だけ
            if (tintMarker)
            {
                var color = ColorOf(colorName);
                foreach (var r in marker.GetComponentsInChildren<Renderer>())
                {
                    // Prefab のマテリアルの透明度は残して色だけ変える (r.material は複製されるので Prefab は変わらない)
                    var m = r.material;
                    color.a = m.HasProperty("_BaseColor") ? m.GetColor("_BaseColor").a : m.HasProperty("_Color") ? m.GetColor("_Color").a : alpha;
                    SetColor(m, color);
                }
            }
            return marker;
        }
        var box = GameObject.CreatePrimitive(PrimitiveType.Cube);
        box.name = $"Detected_{id}";
        Destroy(box.GetComponent<Collider>());     // 表示だけ。物理にも手の当たり判定にも入れない
        box.transform.SetParent(desk.deskOrigin, false);
        var renderer = box.GetComponent<Renderer>();
        renderer.material = material != null ? new Material(material) : MakeMaterial();
        SetColor(renderer.material, ColorOf(colorName));
        return box;
    }

    // 旧形式は id (box_red など) から色を選ぶ。
    Color ColorOf(string colorName)
    {
        Color c = Color.white;
        if (colorName.Contains("red")) c = new Color(1f, 0.2f, 0.2f);
        else if (colorName.Contains("green")) c = new Color(0.2f, 1f, 0.3f);
        else if (colorName.Contains("blue")) c = new Color(0.25f, 0.5f, 1f);
        c.a = alpha;
        return c;
    }

    static void SetColor(Material m, Color c)
    {
        if (m.HasProperty("_BaseColor")) m.SetColor("_BaseColor", c);
        if (m.HasProperty("_Color")) m.SetColor("_Color", c);
    }

    // URP の Unlit を半透明にしたもの。シェーダーがビルドに入っていなければ既定のマテリアルのまま (不透明)
    static Material MakeMaterial()
    {
        var shader = Shader.Find("Universal Render Pipeline/Unlit");
        if (shader == null) return new Material(Shader.Find("Sprites/Default"));
        var m = new Material(shader);
        m.SetFloat("_Surface", 1f);      // Transparent
        m.SetFloat("_Blend", 0f);        // Alpha
        m.SetInt("_SrcBlend", (int)UnityEngine.Rendering.BlendMode.SrcAlpha);
        m.SetInt("_DstBlend", (int)UnityEngine.Rendering.BlendMode.OneMinusSrcAlpha);
        m.SetInt("_ZWrite", 0);
        m.EnableKeyword("_SURFACE_TYPE_TRANSPARENT");
        m.renderQueue = (int)UnityEngine.Rendering.RenderQueue.Transparent;
        return m;
    }
}
