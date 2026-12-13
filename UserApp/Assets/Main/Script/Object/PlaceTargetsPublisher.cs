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
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<StringMsg>(topic);
    }

    void Update()
    {
        if (robotBase == null) return;
        string json = BuildJson();
        if (json == lastJson && Time.time < nextTime) return;
        ros.Publish(topic, new StringMsg(json));
        lastJson = json;
        nextTime = Time.time + interval;
    }

    string BuildJson()
    {
        data.frame_id = frameId;
        data.targets.Clear();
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

    // 浮動小数の細かい揺れで「変わった」と判定しないように 1mm 程度に丸める
    static float Round(float v) => Mathf.Round(v * 1000f) / 1000f;
}
