using System;
using System.Collections.Generic;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

/// <summary>
/// シナリオの仮想の障害物を、最初から半透明で机の上に出す。位置は ROS (ghost_pick.py) が決める。
/// PC の make scenario で切り替わると入れ替わり、シナリオなしなら何も出ない。DetectedObjectsOverlay が実行時に追加する。
/// </summary>
public sealed class ObstacleOverlay : MonoBehaviour
{
    const string Topic = "/scene/obstacles";
    const float Timeout = 4; // ROS は 1 秒ごとに送る
    [Serializable] class Obstacle { public string id; public float[] size, position; public float yaw; }
    [Serializable] class Message { public string frame_id; public Obstacle[] obstacles; }

    ROSConnection ros;
    DetectedObjectsOverlay overlay;
    DeskQrReference desk;
    Transform root;
    Material material;
    readonly Dictionary<string, Transform> cubes = new();
    readonly HashSet<string> seen = new();
    float receivedAt = float.NegativeInfinity;

    void Start()
    {
        overlay = GetComponent<DetectedObjectsOverlay>();
        desk = FindFirstObjectByType<DeskQrReference>();
        ros = ROSConnection.GetOrCreateInstance();
        ros.Subscribe<StringMsg>(Topic, Receive);
    }

    void Receive(StringMsg msg)
    {
        var data = JsonUtility.FromJson<Message>(msg.data);
        if (data?.frame_id != "link_base" || data.obstacles == null || !desk || !desk.deskOrigin) return;
        receivedAt = Time.unscaledTime;
        if (!root)
        {
            root = new GameObject("Obstacles").transform;
            root.SetParent(desk.deskOrigin, false);
            root.gameObject.SetActive(false);
            // Ghost の箱と同じ半透明のマテリアルを使う。
            material = new Material(Resources.Load<GameObject>("GhostArm").GetComponentInChildren<Renderer>(true).sharedMaterial)
                { color = new Color(.95f, .95f, 1f, .5f) };
        }
        seen.Clear();
        foreach (var o in data.obstacles)
        {
            if (o.size?.Length != 3 || o.position?.Length != 3) continue;
            seen.Add(o.id);
            if (!cubes.TryGetValue(o.id, out var cube))
            {
                cube = GameObject.CreatePrimitive(PrimitiveType.Cube).transform;
                Destroy(cube.GetComponent<Collider>());
                cube.name = o.id;
                cube.SetParent(root, false);
                cube.GetComponent<Renderer>().sharedMaterial = material;
                cubes[o.id] = cube;
            }
            // GhostPreview と同じ、ROS (x, y, z) -> アーム基準 (-y, z, x)
            cube.localPosition = new Vector3(-o.position[1], o.position[2], o.position[0]);
            cube.localScale = new Vector3(o.size[1], o.size[2], o.size[0]);
            cube.localRotation = Quaternion.Euler(0, -o.yaw * Mathf.Rad2Deg, 0);
        }
        // シナリオが切り替わったら、前の障害物を消す。
        foreach (var id in new List<string>(cubes.Keys))
        {
            if (seen.Contains(id)) continue;
            Destroy(cubes[id].gameObject);
            cubes.Remove(id);
        }
    }

    void Update()
    {
        if (!root) return;
        bool show = desk.IsReady && overlay.HasFreshBase && Time.unscaledTime - receivedAt < Timeout;
        if (root.gameObject.activeSelf != show) root.gameObject.SetActive(show);
        if (!show) return;
        var pose = overlay.RobotBaseOnDesk.Value;
        root.localPosition = pose.position;
        root.localRotation = pose.rotation * Quaternion.Euler(0, 90, 0);
    }

    void OnDestroy()
    {
        if (ros) ros.Unsubscribe(Topic);
        if (root) Destroy(root.gameObject);
        if (material) Destroy(material);
    }
}
