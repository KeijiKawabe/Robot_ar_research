using System;
using System.Collections.Generic;
using Meta.XR.MRUtilityKit;
using UnityEngine;

/// <summary>
/// Quest 3 のヘッドセットで QR コードを読み取り (Meta MR Utility Kit の QR Code Tracking)、
/// 見つけた QR の上に小さいボックスを置く。
///
/// 使い方: シーンに MRUK コンポーネントがあること (メニュー Tools > QR Code > ... で自動セットアップ)。
/// - QR の姿勢: MRUK が作る MRUKTrackable の Transform。QR の面はローカル XY、法線はローカル Z。
///   法線の向き (表/裏) は公式ドキュメントに書かれていないので、ボックスは「カメラ側」に積む。
/// - 中身: payload 文字列。<see cref="payloadFilter"/> が空でなければ、それを含む QR だけ扱う。
/// - 後で机の基準点に使えるよう、<see cref="TryGetQrPose"/> と <see cref="QrUpdated"/> で姿勢を取れる。
/// </summary>
public class QRCodeBoxPlacer : MonoBehaviour
{
    [Tooltip("この文字列を含む QR だけ扱う。空ならすべて")]
    public string payloadFilter = "";

    [Tooltip("置くボックスの一辺 [m]")]
    public float boxSize = 0.03f;

    [Tooltip("置くもの。空なら Cube を作る")]
    public GameObject boxPrefab;

    public Color trackedColor = new Color(0.2f, 0.9f, 0.4f, 1f);
    public Color untrackedColor = new Color(0.6f, 0.6f, 0.6f, 1f);

    [Tooltip("QR の面の大きさに合わせた枠 (薄い板) も出す")]
    public bool showQrOutline = true;

    [Tooltip("読み取り結果をログに出す")]
    public bool verboseLog = true;

    /// <summary>QR が見つかった/動いたときに呼ばれる (payload, QR 中心のワールド姿勢。rotation の forward = カメラ側を向いた法線)。</summary>
    public event Action<string, Pose> QrUpdated;

    /// <summary>QR が見えなくなって MRUK から消されたときに呼ばれる (payload)。</summary>
    public event Action<string> QrRemoved;

    class Entry
    {
        public MRUKTrackable trackable;
        public string payload;
        public Transform root;      // QR 中心。forward がカメラ側の法線
        public Transform box;
        public Transform outline;
        public Renderer boxRenderer;
        public Vector3 lastPos;
        public Quaternion lastRot;
        public bool lastTracked;
    }

    readonly Dictionary<MRUKTrackable, Entry> _entries = new();
    const string ScenePermission = "com.oculus.permission.USE_SCENE";
    bool _subscribed;

    void Start()
    {
        if (MRUK.Instance == null)
        {
            Debug.LogError("[QRCodeBoxPlacer] シーンに MRUK がありません。Tools > QR Code > AR シーンに QR 読み取りをセットアップ を実行してください");
            enabled = false;
            return;
        }

        RequestScenePermission();

        // インスペクタで付け忘れても動くように、コードでも QR トラッキングをオンにする
        var config = MRUK.Instance.SceneSettings.TrackerConfiguration;
        if (!config.QRCodeTrackingEnabled)
        {
            config.QRCodeTrackingEnabled = true;
            MRUK.Instance.SceneSettings.TrackerConfiguration = config;
        }

        MRUK.Instance.SceneSettings.TrackableAdded.AddListener(OnTrackableAdded);
        MRUK.Instance.SceneSettings.TrackableRemoved.AddListener(OnTrackableRemoved);
        _subscribed = true;

        // Start 前に見つかっていた分も拾う
        var existing = new List<MRUKTrackable>();
        MRUK.Instance.GetTrackables(existing);
        foreach (var t in existing) OnTrackableAdded(t);

        Debug.Log($"[QRCodeBoxPlacer] 開始。QR 対応={MRUK.Instance.QRCodeTrackingSupported}");
    }

    void OnDestroy()
    {
        if (_subscribed && MRUK.Instance != null)
        {
            MRUK.Instance.SceneSettings.TrackableAdded.RemoveListener(OnTrackableAdded);
            MRUK.Instance.SceneSettings.TrackableRemoved.RemoveListener(OnTrackableRemoved);
        }
    }

    static void RequestScenePermission()
    {
#if UNITY_ANDROID && !UNITY_EDITOR
        if (UnityEngine.Android.Permission.HasUserAuthorizedPermission(ScenePermission)) return;
        var cb = new UnityEngine.Android.PermissionCallbacks();
        cb.PermissionGranted += p => Debug.Log($"[QRCodeBoxPlacer] {p} 許可された");
        cb.PermissionDenied += p => Debug.LogError(
            $"[QRCodeBoxPlacer] {p} が拒否された。Quest の 設定 > プライバシーとセーフティ > アプリの権限 > 空間データ で許可してください");
        UnityEngine.Android.Permission.RequestUserPermission(ScenePermission, cb);
#endif
    }

    void OnTrackableAdded(MRUKTrackable trackable)
    {
        if (trackable == null || trackable.TrackableType != OVRAnchor.TrackableType.QRCode) return;
        if (_entries.ContainsKey(trackable)) return;

        var payload = PayloadText(trackable);
        if (!string.IsNullOrEmpty(payloadFilter) && !payload.Contains(payloadFilter))
        {
            if (verboseLog) Debug.Log($"[QRCodeBoxPlacer] フィルタ対象外の QR: \"{payload}\"");
            return;
        }

        var e = new Entry { trackable = trackable, payload = payload };

        e.root = new GameObject($"QR [{payload}]").transform;
        e.root.SetParent(trackable.transform, false);

        // ボックス
        GameObject boxGo;
        if (boxPrefab != null)
        {
            boxGo = Instantiate(boxPrefab, e.root);
        }
        else
        {
            boxGo = GameObject.CreatePrimitive(PrimitiveType.Cube);
            Destroy(boxGo.GetComponent<Collider>());   // ロボット側の物理と干渉しないように
            boxGo.transform.SetParent(e.root, false);
        }
        boxGo.name = "QRBox";
        e.box = boxGo.transform;
        e.box.localRotation = Quaternion.identity;
        e.box.localScale = Vector3.one * boxSize;
        e.box.localPosition = new Vector3(0f, 0f, boxSize * 0.5f);   // QR の面にボックスの底を合わせる
        e.boxRenderer = boxGo.GetComponentInChildren<Renderer>();

        // QR の外周の枠 (読み取った大きさの確認用)。細い棒 4 本
        if (showQrOutline)
        {
            e.outline = new GameObject("QROutline").transform;
            e.outline.SetParent(e.root, false);
            for (int i = 0; i < 4; i++)
            {
                var bar = GameObject.CreatePrimitive(PrimitiveType.Cube);
                Destroy(bar.GetComponent<Collider>());
                bar.name = "Edge" + i;
                bar.transform.SetParent(e.outline, false);
                var r = bar.GetComponent<Renderer>();
                r.material.color = Color.white;
                r.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
            }
        }

        _entries[trackable] = e;
        UpdateEntry(e, force: true);

        Debug.Log($"[QRCodeBoxPlacer] QR 検出: \"{payload}\" pos={e.root.position:F3} size={QrSize(trackable):F3}m");
    }

    void OnTrackableRemoved(MRUKTrackable trackable)
    {
        if (trackable == null || !_entries.TryGetValue(trackable, out var e)) return;
        _entries.Remove(trackable);
        if (e.root != null) Destroy(e.root.gameObject);
        if (verboseLog) Debug.Log($"[QRCodeBoxPlacer] QR 消失: \"{e.payload}\"");
        QrRemoved?.Invoke(e.payload);
    }

    void Update()
    {
        // MRUK は 1Hz 程度で Transform を更新する。毎フレーム表裏と色を合わせる
        List<MRUKTrackable> dead = null;
        foreach (var kv in _entries)
        {
            if (kv.Key == null) { (dead ??= new()).Add(kv.Key); continue; }
            UpdateEntry(kv.Value, force: false);
        }
        if (dead != null) foreach (var k in dead) _entries.Remove(k);
    }

    void UpdateEntry(Entry e, bool force)
    {
        var t = e.trackable;
        var tr = t.transform;

        // QR の中心 (PlaneRect の中心。ふつうは原点)
        var center = Vector2.zero;
        var size = Vector2.one * 0.1f;
        if (t.PlaneRect.HasValue)
        {
            center = t.PlaneRect.Value.center;
            size = t.PlaneRect.Value.size;
        }
        e.root.localPosition = new Vector3(center.x, center.y, 0f);

        // 法線 (ローカル Z) をカメラ側に向ける。表裏の定義がドキュメントにないため
        var cam = Camera.main;
        bool flip = false;
        if (cam != null)
        {
            var toCam = cam.transform.position - tr.TransformPoint(e.root.localPosition);
            flip = Vector3.Dot(tr.forward, toCam) < 0f;
        }
        e.root.localRotation = flip ? Quaternion.Euler(0f, 180f, 0f) : Quaternion.identity;

        if (e.outline != null)
        {
            const float w = 0.002f;   // 枠の太さ [m]
            for (int i = 0; i < e.outline.childCount; i++)
            {
                var bar = e.outline.GetChild(i);
                bool horizontal = i < 2;
                float sign = (i % 2 == 0) ? 1f : -1f;
                bar.localPosition = horizontal
                    ? new Vector3(0f, sign * size.y * 0.5f, w * 0.5f)
                    : new Vector3(sign * size.x * 0.5f, 0f, w * 0.5f);
                bar.localScale = horizontal
                    ? new Vector3(size.x + w, w, w)
                    : new Vector3(w, size.y + w, w);
            }
        }

        bool tracked = t.IsTracked;
        if (e.boxRenderer != null && (force || tracked != e.lastTracked))
            e.boxRenderer.material.color = tracked ? trackedColor : untrackedColor;

        var pos = e.root.position;
        var rot = e.root.rotation;
        bool moved = force || (pos - e.lastPos).sqrMagnitude > 1e-6f || Quaternion.Angle(rot, e.lastRot) > 0.2f;
        if (moved || tracked != e.lastTracked)
        {
            e.lastPos = pos;
            e.lastRot = rot;
            e.lastTracked = tracked;
            QrUpdated?.Invoke(e.payload, new Pose(pos, rot));
        }
    }

    /// <summary>payload が一致する QR の、中心のワールド姿勢 (forward = カメラ側の法線) を返す。</summary>
    public bool TryGetQrPose(string payload, out Pose pose, out bool isTracked)
    {
        foreach (var e in _entries.Values)
        {
            if (e.trackable != null && e.payload == payload)
            {
                pose = new Pose(e.root.position, e.root.rotation);
                isTracked = e.trackable.IsTracked;
                return true;
            }
        }
        pose = default;
        isTracked = false;
        return false;
    }

    /// <summary>今見つかっている QR の payload 一覧。</summary>
    public IEnumerable<string> Payloads
    {
        get { foreach (var e in _entries.Values) yield return e.payload; }
    }

    static string PayloadText(MRUKTrackable t)
    {
        if (!string.IsNullOrEmpty(t.MarkerPayloadString)) return t.MarkerPayloadString;
        if (t.MarkerPayloadBytes is { Length: > 0 } b) return "bin:" + BitConverter.ToString(b).Replace("-", "");
        return "(no payload)";
    }

    static float QrSize(MRUKTrackable t) => t.PlaneRect.HasValue ? t.PlaneRect.Value.width : 0f;
}
