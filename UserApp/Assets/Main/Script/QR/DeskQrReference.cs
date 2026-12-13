using System;
using UnityEngine;

/// <summary>
/// 机の上に貼った 2 枚の QR コード (中身が "A" と "B") から、机の基準座標を決める。
/// QR の読み取り自体は <see cref="QRCodeBoxPlacer"/> (MRUK の QR Code Tracking) が行い、ここはその姿勢を使うだけ。
///
/// 机の座標系 (<see cref="deskOrigin"/> に毎回書き込む):
///  - 原点 : QR A の中心
///  - +X   : A から B へ向かう向き (机の面に沿わせる)
///  - +Y   : 机の面の法線 (上)。<see cref="keepLevel"/> がオンならワールドの真上
///  - +Z   : X と Y に直交 (Unity の左手系)
///
/// 一度読めた QR は、見えなくなっても最後の位置を覚えておく (机は動かない前提)。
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

    /// <summary>A と B の両方を一度は読めて、机の基準が決まっている。</summary>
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

    void Update()
    {
        bool changed = false;

        // 追跡中のときだけ取り込む。見失っている間は最後の姿勢のまま
        if (Read(payloadA, ref _a))
        {
            if (!HasA && verboseLog) Debug.Log($"[DeskQrReference] QR A (\"{payloadA}\") を検出 pos={_a.position:F3}");
            HasA = true;
            changed = true;
        }
        if (Read(payloadB, ref _b))
        {
            if (!HasB && verboseLog) Debug.Log($"[DeskQrReference] QR B (\"{payloadB}\") を検出 pos={_b.position:F3}");
            HasB = true;
            changed = true;
        }

        if (changed && HasA && HasB) Recompute();
    }

    /// <summary>追跡中で、前回から動いていれば pose を更新して true。</summary>
    bool Read(string payload, ref Pose pose)
    {
        if (!qr.TryGetQrPose(payload.Trim(), out var p, out bool tracked) || !tracked) return false;
        if ((p.position - pose.position).sqrMagnitude < 1e-8f && Quaternion.Angle(p.rotation, pose.rotation) < 0.05f) return false;
        pose = p;
        return true;
    }

    void Recompute()
    {
        // 上向き。QRCodeBoxPlacer の rotation は forward = カメラ側を向いた QR の法線
        Vector3 up = Vector3.up;
        if (!keepLevel)
        {
            up = (_a.rotation * Vector3.forward + _b.rotation * Vector3.forward).normalized;
            if (up.sqrMagnitude < 0.5f) up = Vector3.up;
        }

        Vector3 ab = _b.position - _a.position;
        DistanceAB = ab.magnitude;
        Vector3 x = Vector3.ProjectOnPlane(ab, up);
        if (x.sqrMagnitude < 1e-6f)
        {
            Debug.LogWarning("[DeskQrReference] A と B が近すぎて向きを決められない。離して貼ってください");
            return;
        }
        x.Normalize();

        // 左手系: forward = right × up
        var pose = new Pose(_a.position, Quaternion.LookRotation(Vector3.Cross(x, up), up));
        bool first = !IsReady;
        IsReady = true;
        DeskPose = pose;
        deskOrigin.SetPositionAndRotation(pose.position, pose.rotation);

        if (showGuide) UpdateGuide();
        if (first && verboseLog)
            Debug.Log($"[DeskQrReference] 机の基準が決まった。原点={pose.position:F3} 向き={pose.rotation.eulerAngles:F1} A-B 間={DistanceAB:F3}m");

        DeskUpdated?.Invoke(pose);
    }

    /// <summary>机の座標 (原点 A, +X が B の向き, +Y が上) の点をワールド座標にする。</summary>
    public Vector3 DeskToWorld(Vector3 deskPoint) => DeskPose.position + DeskPose.rotation * deskPoint;

    /// <summary>ワールド座標の点を机の座標にする。</summary>
    public Vector3 WorldToDesk(Vector3 worldPoint) => Quaternion.Inverse(DeskPose.rotation) * (worldPoint - DeskPose.position);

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
        _guide.SetPositionAndRotation(DeskPose.position, DeskPose.rotation);

        // A-B を結ぶ線 (B が A と違う高さでもそのまま結ぶ)
        Vector3 ab = _b.position - _a.position;
        _abLine.SetPositionAndRotation(_a.position + ab * 0.5f, Quaternion.FromToRotation(Vector3.right, ab));
        _abLine.localScale = new Vector3(ab.magnitude, w * 0.5f, w * 0.5f);
    }

    Transform MakeBar(string barName, Color color, Vector3 localPos, Vector3 localScale)
    {
        var bar = GameObject.CreatePrimitive(PrimitiveType.Cube);
        Destroy(bar.GetComponent<Collider>());   // ロボット側の物理と干渉しないように
        bar.name = barName;
        bar.transform.SetParent(_guide, false);
        bar.transform.localPosition = localPos;
        bar.transform.localScale = localScale;
        var r = bar.GetComponent<Renderer>();
        r.material.color = color;
        r.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
        return bar.transform;
    }
}
