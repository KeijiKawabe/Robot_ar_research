using UnityEngine;

/// <summary>
/// 右コントローラーの A ボタンで、置き場所 (平らな板) を手元に出す。もう一度押すと、その板を手元へ動かす。
/// 板の中心 (底面の中心) が置き場所になり、<see cref="PlaceTargetsPublisher"/> が ROS に送る
/// (ROS の place_targets.py → /scene/place_targets と RViz の緑の箱。Pick の place_id に targetId を使う)。
///
/// 机の QR A・B が読めていれば (<see cref="DeskQrReference"/>)、板の高さは机の面に合わせ、傾きは無視する。
/// エディタではキーボード (既定 P) でも出せる (メインカメラの 40 cm 前)。
///
/// メニュー: Tools > Place Target > A ボタンで置き場所を指定できるようにする
/// </summary>
public class PlaceTargetSpawner : MonoBehaviour
{
    [Tooltip("板を出す位置にする手 (右コントローラー)。空なら RightControllerAnchor → RightHandAnchor の順に探す")]
    [SerializeField] Transform hand;

    [Tooltip("置き場所の名前 (Pick の place_id)")]
    [SerializeField] string targetId = "place_a";

    [Tooltip("LLM や人が呼ぶときの名前")]
    [SerializeField] string label = "指定した置き場所";

    [Tooltip("板の大きさ [m] (幅, 厚み, 奥行き)")]
    [SerializeField] Vector3 size = new Vector3(0.15f, 0.01f, 0.15f);

    [Tooltip("板のマテリアル (Assets/Main/Material/Place.mat)。空なら半透明の緑を作る")]
    [SerializeField] Material material;

    [Tooltip("机の基準。空ならシーンから探す")]
    [SerializeField] DeskQrReference desk;

    [Tooltip("押すたびに新しい置き場所を増やす (place_a_2, place_a_3 …)。オフなら 1 枚を動かす")]
    [SerializeField] bool allowMultiple = false;

    [SerializeField] OVRInput.RawButton button = OVRInput.RawButton.A;
    [Tooltip("エディタ用のキー")]
    [SerializeField] KeyCode editorKey = KeyCode.P;

    PlaceTarget current;
    int count;

    void Start()
    {
        if (hand == null) hand = FindByName("RightControllerAnchor") ?? FindByName("RightHandAnchor");
        if (desk == null) desk = FindFirstObjectByType<DeskQrReference>();
        // 置き場所を ROS に送る役がいなければ付ける
        if (FindFirstObjectByType<PlaceTargetsPublisher>() == null) gameObject.AddComponent<PlaceTargetsPublisher>();
    }

    void Update()
    {
        if (OVRInput.GetDown(button) || Input.GetKeyDown(editorKey)) Place();
    }

    /// <summary>手元に置き場所を出す (または動かす)</summary>
    public void Place()
    {
        Vector3 pos;
        float yaw;
        if (hand != null && hand.gameObject.activeInHierarchy)
        {
            pos = hand.position;
            yaw = hand.eulerAngles.y;
        }
        else if (Camera.main != null)
        {
            var cam = Camera.main.transform;
            var fwd = Vector3.ProjectOnPlane(cam.forward, Vector3.up).normalized;
            pos = cam.position + fwd * 0.4f + Vector3.down * 0.3f;
            yaw = cam.eulerAngles.y;
        }
        else return;

        // 机の面に置く (板の底面 = 机の面)。向きは机の座標に対する Y 軸まわりだけ
        bool onDesk = desk != null && desk.IsReady && desk.deskOrigin != null;
        if (onDesk) pos.y = desk.deskOrigin.position.y;

        if (current == null || allowMultiple)
        {
            current = Create(count == 0 ? targetId : $"{targetId}_{count + 1}");
            count++;
        }
        current.transform.SetPositionAndRotation(pos + Vector3.up * (size.y * 0.5f), Quaternion.Euler(0f, yaw, 0f));
        Debug.Log($"[PlaceTargetSpawner] 置き場所 {current.TargetId} を {(onDesk ? "机の上" : "手元 (机の QR が未読)")} の " +
                  $"{pos} に置いた");
    }

    PlaceTarget Create(string id)
    {
        var go = GameObject.CreatePrimitive(PrimitiveType.Cube);
        go.name = id;
        var col = go.GetComponent<Collider>();
        if (col != null) col.isTrigger = true;           // 手や箱とぶつからないように
        go.transform.localScale = size;
        var r = go.GetComponent<Renderer>();
        r.sharedMaterial = material != null ? material : MakeMaterial();
        r.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
        var target = go.AddComponent<PlaceTarget>();      // メッシュ (板) の底面の中心が置き場所になる
        target.SetTargetId(id);
        target.label = label;
        return target;
    }

    static Transform FindByName(string name)
    {
        foreach (var t in FindObjectsByType<Transform>(FindObjectsSortMode.None))
        {
            if (t.name == name) return t;
        }
        return null;
    }

    static Material MakeMaterial()
    {
        var shader = Shader.Find("Universal Render Pipeline/Unlit");
        var m = new Material(shader != null ? shader : Shader.Find("Sprites/Default"));
        var c = new Color(0.2f, 0.9f, 0.4f, 0.5f);
        if (m.HasProperty("_BaseColor")) m.SetColor("_BaseColor", c);
        if (m.HasProperty("_Color")) m.SetColor("_Color", c);
        if (shader != null)
        {
            m.SetFloat("_Surface", 1f);
            m.SetInt("_SrcBlend", (int)UnityEngine.Rendering.BlendMode.SrcAlpha);
            m.SetInt("_DstBlend", (int)UnityEngine.Rendering.BlendMode.OneMinusSrcAlpha);
            m.SetInt("_ZWrite", 0);
            m.EnableKeyword("_SURFACE_TYPE_TRANSPARENT");
            m.renderQueue = (int)UnityEngine.Rendering.RenderQueue.Transparent;
        }
        return m;
    }
}
