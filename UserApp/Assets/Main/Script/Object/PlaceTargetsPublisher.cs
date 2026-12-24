using System;
using System.Collections.Generic;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;
using UnityEngine;

/// <summary>
/// シーンにある <see cref="PlaceTarget"/> (置き場所) を、xArm の link_base から見た位置として
/// /unity/scene/place_targets (std_msgs/String, JSON) に送る。ROS 側の place_targets.py が受け取り、
/// RViz にマーカーで出し、/scene/place_targets に最新の一覧を流す。
///
/// シーンのどこか (例: UF_ROBOT) に 1 つ付ける。robotBase が空なら link_base を探す。
///
/// 机の QR A・B (<see cref="DeskQrReference"/>) が読めているときは、机の座標 (frame_id "desk") で送る
/// (useDeskFrame)。ROS 側が desk_calib.yaml で link_base に直すので、Unity の仮想ロボットの置き場所が
/// 実物とずれていても、置き場所は実物の机の上の位置になる。机の座標: x = A→B, y = 上から見て x の左, z = 上。
/// 置き場所はほとんど動かないので、変わったときと interval 秒ごとに送る。
/// </summary>
public class PlaceTargetsPublisher : MonoBehaviour
{
    [SerializeField] string topic = "/unity/scene/place_targets";
    [Tooltip("ROS の link_base にあたる Transform")]
    [SerializeField] Transform robotBase;
    [SerializeField] string frameId = "link_base";
    [Tooltip("変わっていなくても送り直す間隔 [秒] (ROS 側を後から起動しても届くように)")]
    [SerializeField] float interval = 2f;
    [Tooltip("机の QR A・B が読めていれば、机の座標で送る (おすすめ)。読めていなければ link_base")]
    [SerializeField] bool useDeskFrame = true;
    [Tooltip("机の基準。空ならシーンから探す")]
    [SerializeField] DeskQrReference desk;

    [Serializable] class TargetJson { public string id; public string label; public float[] size; public float[] position; public float[] orientation; }
    [Serializable] class TargetsJson { public string frame_id; public List<TargetJson> targets = new List<TargetJson>(); }

    ROSConnection ros;
    float nextTime;
    string lastJson;
    readonly TargetsJson data = new TargetsJson();

    void Start()
    {
        if (robotBase == null)
        {
            foreach (var t in FindObjectsByType<Transform>(FindObjectsSortMode.None))
            {
                if (t.name == "link_base") { robotBase = t; break; }
            }
            if (robotBase == null) Debug.LogWarning("[PlaceTargetsPublisher] link_base が見つからない。robotBase を設定してください");
        }
        if (desk == null) desk = FindFirstObjectByType<DeskQrReference>();
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<StringMsg>(topic);
    }

    bool DeskReady => useDeskFrame && desk != null && desk.IsReady && desk.deskOrigin != null;

    void Update()
    {
        if (robotBase == null && !DeskReady) return;
        string json = BuildJson();
        if (json == lastJson && Time.time < nextTime) return;
        ros.Publish(topic, new StringMsg(json));
        lastJson = json;
        nextTime = Time.time + interval;
    }

    string BuildJson()
    {
        data.targets.Clear();
        if (DeskReady) return BuildDeskJson();
        data.frame_id = frameId;
        var invRot = Quaternion.Inverse(robotBase.rotation);
        foreach (var t in PlaceTarget.All)
        {
            t.GetPlaceArea(out var bottom, out var s);
            var p = robotBase.InverseTransformPoint(bottom).To<FLU>();
            var q = (invRot * t.PlaceRotation).To<FLU>();
            data.targets.Add(new TargetJson
            {
                id = t.TargetId,
                label = t.label,
                size = new[] { s.z, s.x, s.y },  // Unity (幅 x, 高さ y, 奥行き z) -> ROS (x 前, y 左, z 上)
                position = new[] { Round(p.x), Round(p.y), Round(p.z) },
                orientation = new[] { Round(q.x), Round(q.y), Round(q.z), Round(q.w) },
            });
        }
        return JsonUtility.ToJson(data);
    }

    // 机の座標: Unity の DeskOrigin (x = A→B, y = 上, z = x の左) -> ROS の机 (x, y = 左, z = 上) は (x, z, y)。
    // 向きは Unity の Y 軸まわり (上から見て時計回り) -> ROS の z 軸まわり (反時計回り) なので符号が逆
    string BuildDeskJson()
    {
        data.frame_id = "desk";
        var origin = desk.deskOrigin;
        foreach (var t in PlaceTarget.All)
        {
            t.GetPlaceArea(out var bottom, out var s);
            var p = origin.InverseTransformPoint(bottom);
            float yawUnity = (Quaternion.Inverse(origin.rotation) * t.PlaceRotation).eulerAngles.y;
            float yaw = -yawUnity * Mathf.Deg2Rad;
            data.targets.Add(new TargetJson
            {
                id = t.TargetId,
                label = t.label,
                size = new[] { s.x, s.z, s.y },  // 置き場所の軸 (幅 x, 奥行き z, 高さ y) -> (x, y, z)
                position = new[] { Round(p.x), Round(p.z), Round(p.y) },
                orientation = new[] { 0f, 0f, Round(Mathf.Sin(yaw / 2f)), Round(Mathf.Cos(yaw / 2f)) },
            });
        }
        return JsonUtility.ToJson(data);
    }

    // 浮動小数の細かい揺れで「変わった」と判定しないように 1mm 程度に丸める
    static float Round(float v) => Mathf.Round(v * 1000f) / 1000f;
}
