using System;
using UnityEngine;

/// <summary>
/// 机の上に貼った 2 枚の QR コード (中身が "A" と "B") から、机の基準座標を決める。
/// QR の読み取り自体は <see cref="QRCodeBoxPlacer"/> (MRUK の QR Code Tracking) が行い、ここはその姿勢を使うだけ。
///
/// 机の座標系 (<see cref="deskOrigin"/> に確定時に書き込む):
///  - 原点 : QR A の中心
///  - +X   : A から B へ向かう向き (机の面に沿わせる)
///  - +Y   : 机の面の法線 (上)。<see cref="keepLevel"/> がオンならワールドの真上
///  - +Z   : X と Y に直交 (Unity の左手系)
///
/// 安定した QR A は左トリガー、QR B は右トリガーで固定する。順序は自由。
/// 机に置きたいものは DeskOrigin の子にすればよい。
/// </summary>
public class DeskQrReference : MonoBehaviour
{
    [Tooltip("QR を読むコンポーネント。空ならシーンから探す")]
    public QRCodeBoxPlacer qr;

    [Tooltip("机の原点になる QR の中身")]
    public string payloadA = "A";

    [Tooltip("机の X 軸の向きを決める QR の中身")]
    public string payloadB = "B";

    [Tooltip("机の基準座標を書き込む Transform。空なら子に DeskOrigin を作る")]
    public Transform deskOrigin;

    [Tooltip("机は水平とみなし、上向きをワールドの真上に固定する。オフなら QR の面の法線を使う")]
    public bool keepLevel = true;

    [Tooltip("A-B を結ぶ線と、机の原点の XYZ 軸 (赤緑青) を表示する")]
    public bool showGuide = true;

    [Tooltip("A/B が見つかったとき・机の基準が決まったときにログを出す")]
    public bool verboseLog = true;

    /// <summary>机の基準が決まった/動いたときに呼ばれる (ワールド姿勢)。</summary>
    public event Action<Pose> DeskUpdated;

    /// <summary>A・B の安定性と間隔を確認して机の基準を固定済み。</summary>
    public bool IsReady { get; private set; }

    public bool HasA { get; private set; }
    public bool HasB { get; private set; }

    /// <summary>机の基準のワールド姿勢。<see cref="IsReady"/> が false の間は意味がない。</summary>
    public Pose DeskPose { get; private set; }

    /// <summary>A と B の中心の距離 [m]。印刷した位置と合っているかの確認用。</summary>
    public float DistanceAB { get; private set; }

    Pose _a, _b;
    Transform _guide, _abLine;

    void Awake()
    {
        if (deskOrigin == null)
        {
            deskOrigin = new GameObject("DeskOrigin").transform;
            deskOrigin.SetParent(transform, false);
        }
    }

    void Start()
    {
        if (qr == null) qr = FindAnyObjectByType<QRCodeBoxPlacer>();
        if (qr == null)
        {
            Debug.LogError("[DeskQrReference] シーンに QRCodeBoxPlacer がありません");
            enabled = false;
            return;
        }
        if (payloadA.Trim() == payloadB.Trim())
            Debug.LogError($"[DeskQrReference] payloadA と payloadB が同じ (\"{payloadA}\") です。別の中身の QR にしてください");
    }

    [Tooltip("desk_calib.yaml の distance_ab [m]")]
    [SerializeField] float expectedDistance = 0.2327f;
    [SerializeField] float distanceTolerance = 0.025f;
    [SerializeField] float heightTolerance = 0.02f;

    sealed class Marker
    {
        public Pose pose;
        public Transform panel;
        public Renderer face;
        public TextMesh label;
        public readonly string title;
        string status;

        public Marker(string title) => this.title = title;

        public void Show(QRCodeBoxPlacer qr, string state, Color color)
        {
            if (status == state) return;
            status = state;
            label.text = title + "\n" + state;
            qr.Tint(face, color);
        }

        int count;
        float lastTime;

        public void Clear()
        {
            count = 0;
            if (panel != null) panel.gameObject.SetActive(false);
        }

        // Keep the displayed pose until tracking breaks or moves outside the stability window.
        public bool Observe(Pose current, float now)
        {
            if (now - lastTime > 0.3f || Vector3.Distance(pose.position, current.position) > 0.012f)
                count = 0;
            if (count == 4)
            {
                lastTime = now;
                return true;
            }
            if (count > 0 && now - lastTime < 0.1f) return false;
            lastTime = now;
            pose.position = Vector3.Lerp(pose.position, current.position, 1f / ++count);
            pose.rotation = current.rotation;
            return count == 4;
        }
    }

    readonly Marker markerA = new("A   LEFT"), markerB = new("B   RIGHT");
    float resetHold;
    float errorUntil;
    Transform fixedMarkers;

    void Update()
    {
        if (OVRInput.Get(OVRInput.RawButton.X) || Input.GetKey(KeyCode.R))
        {
            float previous = resetHold;
            resetHold += Time.unscaledDeltaTime;
            if (previous < 1f && resetHold >= 1f) ResetCalibration();
            return;
        }
        resetHold = 0f;
        if (IsReady) return;

        bool left = OVRInput.GetDown(OVRInput.RawButton.LIndexTrigger);
        bool right = OVRInput.GetDown(OVRInput.RawButton.RIndexTrigger);
#if UNITY_EDITOR
        left |= Input.GetKeyDown(KeyCode.LeftArrow);
        right |= Input.GetKeyDown(KeyCode.RightArrow);
#endif
        bool readyA = !HasA && Preview(markerA, payloadA);
        bool readyB = !HasB && Preview(markerB, payloadB);
        if (left && !HasA) Confirm(markerA, payloadA, readyA);
        if (right && !HasB) Confirm(markerB, payloadB, readyB);
    }

    void Confirm(Marker selected, string payload, bool ready)
    {
        if (!ready)
        {
            if (verboseLog)
                Debug.LogWarning($"[DeskQrReference] {payload} 未固定。追跡中に READY を確認して再度押してください");
            return;
        }

        bool second = HasA || HasB;
        Pose desk = default;
        if (second && !TryGetDeskPose(markerA.pose, markerB.pose, out desk))
        {
            errorUntil = Time.unscaledTime + 0.8f;
            selected.Show(qr, "RETRY", Color.red);
            return;
        }

        // Keep each confirmed marker independent of live tracking and of DeskOrigin.
        if (fixedMarkers == null)
        {
            fixedMarkers = new GameObject("FixedQR").transform;
            fixedMarkers.SetParent(transform, false);
        }
        var box = MakeBar("Fixed" + payload.Trim(), Color.cyan, Vector3.zero,
            Vector3.one * qr.boxSize, fixedMarkers);
        box.position = selected.pose.position + Vector3.up * (qr.boxSize * 0.5f);
        if (selected == markerA) HasA = true;
        else HasB = true;
        qr.HideLiveMarker(payload.Trim(), true);
        selected.Show(qr, "LOCKED", Color.cyan);
        if (verboseLog) Debug.Log($"[DeskQrReference] {payload} LOCKED pos={selected.pose.position:F3}");
        if (second) Commit(desk);
    }

    void LateUpdate()
    {
        if (IsReady) return;
        var cam = Camera.main;
        if (cam == null) return;
        if (markerA.panel != null) markerA.panel.rotation = cam.transform.rotation;
        if (markerB.panel != null) markerB.panel.rotation = cam.transform.rotation;
    }

    bool Preview(Marker marker, string payload)
    {
        if (!qr.TryGetQrPose(payload.Trim(), out var current, out bool tracked) || !tracked)
        {
            marker.Clear();
            return false;
        }
        bool stable = marker.Observe(current, Time.unscaledTime);
        if (marker.panel == null)
        {
            marker.panel = new GameObject("Confirm " + payload).transform;
            marker.panel.SetParent(transform, false);
            marker.face = MakeBar("Background", Color.yellow, Vector3.zero,
                new Vector3(0.11f, 0.05f, 0.003f), marker.panel).GetComponent<Renderer>();
            var label = new GameObject("Status").AddComponent<TextMesh>();
            marker.label = label;
            label.transform.SetParent(marker.panel, false);
            label.transform.localPosition = Vector3.back * 0.002f;
            label.font = Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");
            label.GetComponent<MeshRenderer>().sharedMaterial = label.font.material;
            label.anchor = TextAnchor.MiddleCenter;
            label.alignment = TextAlignment.Center;
            label.fontSize = 64;
            label.characterSize = 0.0028f;
            label.color = Color.black;
        }
        marker.panel.gameObject.SetActive(true);
        marker.panel.position = marker.pose.position + Vector3.up * (qr.boxSize + 0.04f);
        if (Time.unscaledTime < errorUntil) return false;
        if (stable) marker.Show(qr, "READY", Color.green);
        else marker.Show(qr, "WAIT", Color.yellow);
        return stable;
    }

    public void ResetCalibration()
    {
        IsReady = HasA = HasB = false;
        errorUntil = 0f;
        markerA.Clear();
        markerB.Clear();
        DistanceAB = 0f;
        if (_guide != null) _guide.gameObject.SetActive(false);
        if (fixedMarkers != null)
        {
            fixedMarkers.gameObject.SetActive(false);
            Destroy(fixedMarkers.gameObject);
            fixedMarkers = null;
        }
        qr.HideLiveMarker(payloadA.Trim(), false);
        qr.HideLiveMarker(payloadB.Trim(), false);
        if (verboseLog) Debug.Log("[DeskQrReference] 机の固定を解除。A・B を再計測します");
    }

    bool TryGetDeskPose(Pose a, Pose b, out Pose pose)
    {
        pose = default;
        // 上向き。QRCodeBoxPlacer の rotation は forward = カメラ側を向いた QR の法線
        Vector3 up = Vector3.up;
        if (!keepLevel)
        {
            up = (a.rotation * Vector3.forward + b.rotation * Vector3.forward).normalized;
            if (up.sqrMagnitude < 0.5f) up = Vector3.up;
        }

        Vector3 ab = b.position - a.position;
        DistanceAB = ab.magnitude;
        Vector3 x = Vector3.ProjectOnPlane(ab, up);
        if (Mathf.Abs(x.magnitude - expectedDistance) > distanceTolerance ||
            Mathf.Abs(Vector3.Dot(ab, up)) > heightTolerance || x.sqrMagnitude < 1e-6f)
        {
            if (verboseLog) Debug.LogWarning($"[DeskQrReference] 再計測中 A-B={x.magnitude:F3}m 高低差={Vector3.Dot(ab, up):F3}m");
            return false;
        }
        x.Normalize();

        // 左手系: forward = right × up
        // A is the measured origin. The nominal spacing is only a validation constraint.
        pose = new Pose(a.position, Quaternion.LookRotation(Vector3.Cross(x, up), up));
        return true;
    }

    void Commit(Pose pose)
    {
        markerA.Clear();
        markerB.Clear();
        IsReady = true;
        DeskPose = pose;
        deskOrigin.SetPositionAndRotation(pose.position, pose.rotation);

        if (showGuide) UpdateGuide();
        if (verboseLog)
            Debug.Log($"[DeskQrReference] 机の基準が決まった。原点={pose.position:F3} 向き={pose.rotation.eulerAngles:F1} A-B 間={DistanceAB:F3}m");

        DeskUpdated?.Invoke(pose);
    }

    /// <summary>机の座標 (原点 A, +X が B の向き, +Y が上) の点をワールド座標にする。</summary>
    public Vector3 DeskToWorld(Vector3 deskPoint) => DeskPose.position + DeskPose.rotation * deskPoint;

    /// <summary>ワールド座標の点を机の座標にする。</summary>
    public Vector3 WorldToDesk(Vector3 worldPoint) => Quaternion.Inverse(DeskPose.rotation) * (worldPoint - DeskPose.position);

    /// <summary>A-B の線と机の軸を見せるか。実行中に切り替えられる。</summary>
    public bool GuideVisible
    {
        get => showGuide;
        set
        {
            showGuide = value;
            if (value && IsReady) UpdateGuide();
            if (_guide != null) _guide.gameObject.SetActive(value && IsReady);
        }
    }

    void UpdateGuide()
    {
        const float w = 0.003f;      // 線の太さ [m]
        const float axisLen = 0.05f; // 軸の長さ [m]

        if (_guide == null)
        {
            _guide = new GameObject("DeskGuide").transform;
            _guide.SetParent(transform, false);
            MakeBar("AxisX", Color.red, new Vector3(axisLen * 0.5f, 0f, 0f), new Vector3(axisLen, w, w));
            MakeBar("AxisY", Color.green, new Vector3(0f, axisLen * 0.5f, 0f), new Vector3(w, axisLen, w));
            MakeBar("AxisZ", Color.blue, new Vector3(0f, 0f, axisLen * 0.5f), new Vector3(w, w, axisLen));
            _abLine = MakeBar("LineAB", Color.yellow, Vector3.zero, Vector3.one);
        }
        _guide.gameObject.SetActive(true);
        _guide.SetPositionAndRotation(DeskPose.position, DeskPose.rotation);

        var ab = markerB.pose.position - markerA.pose.position;
        _abLine.position = markerA.pose.position + ab * 0.5f;
        _abLine.rotation = Quaternion.FromToRotation(Vector3.right, ab);
        _abLine.localScale = new Vector3(ab.magnitude, w * 0.5f, w * 0.5f);
    }

    Transform MakeBar(string barName, Color color, Vector3 localPos, Vector3 localScale, Transform parent = null)
    {
        var bar = GameObject.CreatePrimitive(PrimitiveType.Cube);
        Destroy(bar.GetComponent<Collider>());   // ロボット側の物理と干渉しないように
        bar.name = barName;
        bar.transform.SetParent(parent != null ? parent : _guide, false);
        bar.transform.localPosition = localPos;
        bar.transform.localScale = localScale;
        var r = bar.GetComponent<Renderer>();
        qr.Tint(r, color);
        r.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
        return bar.transform;
    }
}
