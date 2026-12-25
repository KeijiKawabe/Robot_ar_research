using System;
using System.Collections.Generic;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;
using UnityEngine.UI;

/// <summary>Play a single server-owned plan in the calibrated desk frame. No real joint publisher.</summary>
public sealed class GhostPreview : MonoBehaviour
{
    const string Preview = "/ghost/preview", Decision = "/ghost/decision";
    const float AnswerTime = 180; // 通り道の答えを待って、衝突の場面を残す秒数
    [Serializable] class Frame { public float t; public float[] q; public bool held; }
    [Serializable] class Box { public float[] position, size; public float yaw; }
    [Serializable] class Plan
    {
        public string token, id;
        public bool real, done;
        public Frame[] frames;
        public Box box;
        public string pattern;  // 空でなければ、障害物に当たる所で終わる動き。漫符を出し、承認はさせない
        public float[] contact; // 当たった点 (link_base)
        public bool Blocked => !string.IsNullOrEmpty(pattern);
    }
    [Serializable] class Reply { public string token, action; }

    ROSConnection ros;
    DetectedObjectsOverlay overlay;
    DeskQrReference desk;
    Plan plan;
    Transform arm, cube, tcp;
    GameObject manpu;
    Material cyan, gold;
    Text label;
    float elapsed, hold, expiry;
    int cursor;
    bool attached, armed;
    readonly List<(Transform link, Quaternion rest, Vector3 axis, int index)> joints = new();

    void Start()
    {
        overlay = GetComponent<DetectedObjectsOverlay>();
        desk = FindFirstObjectByType<DeskQrReference>();
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<StringMsg>(Decision);
        ros.Subscribe<StringMsg>(Preview, Receive);
    }

    void Build()
    {
        arm = Instantiate(Resources.Load<GameObject>("GhostArm"), desk.deskOrigin, false).transform;
        cyan = new Material(arm.GetComponentInChildren<Renderer>().sharedMaterial);
        cyan.color = new Color(.08f, .84f, 1f, .43f);
        gold = new Material(cyan) { color = new Color(1f, .65f, .06f, .75f) };
        foreach (var r in arm.GetComponentsInChildren<Renderer>()) r.sharedMaterial = cyan;
        // Joint axes in the imported xArm7 link-local coordinate system.
        foreach (var t in arm.GetComponentsInChildren<Transform>())
        {
            if (t.name == "link_tcp") tcp = t;
            if (t.name.Length == 5 && t.name.StartsWith("link") && t.name[4] >= '1' && t.name[4] <= '7')
                joints.Add((t, t.localRotation, Vector3.down, t.name[4] - '1'));
            else if (t.name.EndsWith("_finger") || t.name.EndsWith("_knuckle"))
            {
                bool forward = t.name.StartsWith("right") != t.name.EndsWith("_finger");
                joints.Add((t, t.localRotation, forward ? Vector3.forward : Vector3.back, 7));
            }
        }
        cube = GameObject.CreatePrimitive(PrimitiveType.Cube).transform;
        Destroy(cube.GetComponent<Collider>());
        cube.name = "GhostBox";
        cube.GetComponent<Renderer>().sharedMaterial = gold;
        var panel = new GameObject("Ghost review", typeof(Canvas), typeof(Image));
        panel.transform.SetParent(Camera.main.transform, false);
        panel.GetComponent<Canvas>().renderMode = RenderMode.WorldSpace;
        panel.GetComponent<Image>().color = new Color(.02f,.04f,.08f,.92f);
        var rect = panel.GetComponent<RectTransform>();
        rect.localPosition = new Vector3(0,.26f,1.1f);
        rect.localScale = Vector3.one * .00075f;
        rect.sizeDelta = new Vector2(1060,120);
        label = new GameObject("Instructions", typeof(Text)).GetComponent<Text>();
        label.transform.SetParent(rect,false);
        label.rectTransform.sizeDelta = rect.sizeDelta;
        label.font = Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");
        label.fontSize = 34;
        label.supportRichText = false;
        label.alignment = TextAnchor.MiddleCenter;
    }

    void Receive(StringMsg msg)
    {
        var incoming = JsonUtility.FromJson<Plan>(msg.data);
        if (incoming == null || string.IsNullOrEmpty(incoming.token)) return;
        if (incoming.done)
        {
            if (plan?.token == incoming.token) Hide();
            return;
        }
        if (plan != null) Cancel();
        plan = incoming;
        if (!isActiveAndEnabled || !desk || !desk.IsReady || !overlay.HasFreshBase ||
            !Camera.main || plan.frames == null || plan.frames.Length < 2 ||
            plan.box?.position?.Length != 3 || plan.box.size?.Length != 3 ||
            Array.Exists(plan.frames, f => f?.q?.Length != 8) || (plan.Blocked && plan.contact?.Length != 3))
        {
            Cancel();
            return;
        }
        if (!arm) Build();
        var pose = overlay.RobotBaseOnDesk.Value;
        // URDF Importer uses FLU (-y,z,x), desk coordinates use (x,z,y).
        arm.localPosition = pose.position;
        arm.localRotation = pose.rotation * Quaternion.Euler(0,90,0);
        arm.gameObject.SetActive(true);
        label.transform.parent.gameObject.SetActive(true);
        expiry = Time.unscaledTime + plan.frames[^1].t + (plan.Blocked ? AnswerTime : 45);
        Replay();
    }

    void Replay()
    {
        elapsed = hold = 0;
        cursor = 0;
        armed = attached = false;
        if (manpu) Destroy(manpu);
        manpu = null;
        cube.SetParent(arm, false);
        var p = plan.box.position;
        var s = plan.box.size;
        cube.localPosition = new Vector3(-p[1],p[2],p[0]);
        cube.localScale = new Vector3(s[1],s[2],s[0]);
        cube.localRotation = Quaternion.Euler(0,-plan.box.yaw*Mathf.Rad2Deg,0);
        PoseAt(0);
    }

    void PoseAt(float time)
    {
        var frames = plan.frames;
        while (cursor+1 < frames.Length && frames[cursor+1].t <= time)
        {
            var key = frames[++cursor];
            if (key.held == attached) continue;
            SetAngles(key,key,0);
            attached = key.held;
            cube.SetParent(attached ? tcp : arm, true);
        }
        var a = frames[cursor];
        var b = frames[Math.Min(cursor+1, frames.Length-1)];
        SetAngles(a,b,Mathf.InverseLerp(a.t,b.t,time));
    }

    void SetAngles(Frame a, Frame b, float weight)
    {
        foreach (var j in joints)
        {
            float angle = Mathf.Lerp(a.q[j.index], b.q[j.index], weight);
            j.link.localRotation = j.rest * Quaternion.AngleAxis(angle*Mathf.Rad2Deg, j.axis);
        }
    }

    void Update()
    {
        if (plan == null) return;
        if (ros.HasConnectionError || !desk.IsReady || !overlay.HasFreshBase ||
            Time.unscaledTime >= expiry || OVRInput.GetDown(OVRInput.RawButton.LThumbstick))
        {
            Cancel();
            return;
        }
        if (OVRInput.GetDown(OVRInput.RawButton.Y)) Replay();
        float duration = plan.frames[^1].t;
        elapsed += Mathf.Min(.1f,Time.unscaledDeltaTime);
        PoseAt(elapsed);
        bool finished = elapsed >= duration;
        if (plan.Blocked)
        {
            if (finished && !manpu) ShowManpu();
            label.color = finished ? new Color(1,.45f,.35f) : Color.cyan;
            label.text = (finished ? "COLLISION    Say which way to go" : $"Preview  {elapsed:F1} / {duration:F1} s") +
                "\nY  Replay      Left stick click  Cancel";
            return;
        }
        bool pressed = OVRInput.Get(OVRInput.RawButton.A);
        if (finished && !pressed) armed = true;
        hold = armed && pressed ? hold+Mathf.Min(.1f,Time.unscaledDeltaTime) : 0;
        string mode = plan.real ? "REAL ARM" : "SIMULATION";
        string status = finished ? $"Hold A to confirm  {Mathf.FloorToInt(hold/1.5f*100)}%" :
            $"Preview  {elapsed:F1} / {duration:F1} s";
        label.color = plan.real ? new Color(1,.74f,.35f) : Color.cyan;
        label.text = $"{mode}   {plan.id}    {status}\nY  Replay      Left stick click  Cancel";
        if (hold >= 1.5f) ReplyAndHide("confirm");
    }

    void ShowManpu()
    {
        var prefab = Resources.Load<GameObject>("Manpu/" + plan.pattern);
        manpu = prefab ? Instantiate(prefab, arm, false) : new GameObject("Missing manpu");
        if (!prefab) Debug.LogError($"[GhostPreview] Resources/Manpu/{plan.pattern}.prefab がありません");
        var p = plan.contact;
        manpu.transform.SetParent(arm, false);
        manpu.transform.localPosition = new Vector3(-p[1],p[2],p[0]);
    }

    void Hide()
    {
        plan = null;
        if (manpu) Destroy(manpu);
        manpu = null;
        if (arm) arm.gameObject.SetActive(false);
        if (label) label.transform.parent.gameObject.SetActive(false);
    }

    void ReplyAndHide(string action)
    {
        var reply = new Reply { token = plan.token, action = action };
        Hide();
        if (ros && !ros.HasConnectionError)
            ros.Publish(Decision, new StringMsg(JsonUtility.ToJson(reply)));
    }

    void Cancel() { if (plan != null) ReplyAndHide("cancel"); }
    void OnApplicationPause(bool paused) { if (paused) Cancel(); }
    void OnApplicationFocus(bool focused) { if (!focused) Cancel(); }
    void OnDisable() => Cancel();
    void OnDestroy()
    {
        if (ros) ros.Unsubscribe(Preview);
        if (arm) Destroy(arm.gameObject);
        if (label) Destroy(label.transform.parent.gameObject);
        if (cyan) Destroy(cyan);
        if (gold) Destroy(gold);
    }
}
