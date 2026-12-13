using System;
using System.Collections.Generic;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;
using UnityEngine;

/// <summary>
/// シーンにある <see cref="PlanningSceneObject"/> を、xArm の link_base から見た箱として
/// /unity/scene/objects (std_msgs/String, JSON) に送る。ROS 側の scene_sync.py が
/// MoveIt の Planning Scene に衝突物体として反映する (RViz にも出る)。
///
/// シーンのどこか (例: UF_ROBOT) に 1 つ付ける。robotBase には取り込んだ xArm の link_base を入れる
/// (空なら UF_ROBOT の下から link_base を探す)。
/// </summary>
public class PlanningSceneObjectsPublisher : MonoBehaviour
{
    [SerializeField] string topic = "/unity/scene/objects";
    [Tooltip("ROS の link_base にあたる Transform")]
    [SerializeField] Transform robotBase;
    [SerializeField] string frameId = "link_base";
    [Tooltip("送る周波数 [Hz]。ROS 側は変わった物体だけ MoveIt に送り直す")]
    [SerializeField] float rate = 5f;

    [Serializable] class ObjectJson { public string id; public string label; public float[] size; public float[] position; public float[] orientation; }
    [Serializable] class SceneJson { public string frame_id; public List<ObjectJson> objects = new List<ObjectJson>(); }

    ROSConnection ros;
    float nextTime;
    readonly SceneJson scene = new SceneJson();

    void Start()
    {
        if (robotBase == null)
        {
            foreach (var t in FindObjectsByType<Transform>(FindObjectsSortMode.None))
            {
                if (t.name == "link_base") { robotBase = t; break; }
            }
            if (robotBase == null) Debug.LogWarning("[PlanningSceneObjectsPublisher] link_base が見つからない。robotBase を設定してください");
        }
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<StringMsg>(topic);
    }

    void Update()
    {
        if (robotBase == null || Time.time < nextTime) return;
        nextTime = Time.time + 1f / Mathf.Max(0.1f, rate);
        ros.Publish(topic, new StringMsg(BuildJson()));
    }

    string BuildJson()
    {
        scene.frame_id = frameId;
        scene.objects.Clear();
        var invRot = Quaternion.Inverse(robotBase.rotation);
        foreach (var o in PlanningSceneObject.All)
        {
            if (!o.includeInPlanningScene || !o.TryGetWorldBox(out var c, out var r, out var s)) continue;

            // link_base から見た位置・向き (Unity の軸) -> ROS の軸 (FLU: x 前, y 左, z 上)
            var p = robotBase.InverseTransformPoint(c).To<FLU>();
            var q = (invRot * r).To<FLU>();
            // Unity のローカル軸 (x 右, y 上, z 前) の辺の長さを ROS の軸に並べ替える
            scene.objects.Add(new ObjectJson
            {
                id = o.ObjectId,
                label = o.label,
                size = new[] { s.z, s.x, s.y },
                position = new[] { p.x, p.y, p.z },
                orientation = new[] { q.x, q.y, q.z, q.w },
            });
        }
        return JsonUtility.ToJson(scene);
    }
}
