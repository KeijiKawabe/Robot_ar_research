using System.Collections.Generic;
using RosMessageTypes.Sensor;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

/// <summary>
/// ROS の /unity/joint_states を受け取り、URDF Importer で取り込んだ xArm7 (UF_ROBOT) の関節に反映する。
/// 取り込んだロボットのルート (UF_ROBOT) に付けるだけで動く。
///
/// ROS 側: Backend/ros2 で `make sim` (MoveIt + RViz + ROS-TCP-Endpoint + 関節角の中継) を起動しておく。
/// Unity 側: Robotics > ROS Settings で Protocol = ROS2、ROS IP = 127.0.0.1、Port = 10000。
///
/// 関節と GameObject の対応は xarm7.urdf のとおり (GameObject 名 = 子リンク名)。
///   joint1..7 -> link1..7
///   drive_joint -> left_outer_knuckle (グリッパーの開閉。0 = 開, 0.85 = 閉)
///   グリッパーのほかの 5 関節は URDF で drive_joint の mimic (倍率 1) なので、同じ値を入れる。
/// </summary>
public class XArmJointStateSubscriber : MonoBehaviour
{
    [SerializeField] string topic = "/unity/joint_states";

    [Header("関節ドライブ (目標値に素早く追従させる)")]
    [SerializeField] float stiffness = 100000f;
    [SerializeField] float damping = 1000f;
    [SerializeField] float forceLimit = 1e9f;

    [Tooltip("ルートの ArticulationBody を固定し、全リンクの重力を切る (collision がないので落ちないように)")]
    [SerializeField] bool freezeRootAndDisableGravity = true;

    [Tooltip("URDF Importer が付ける Controller (キーボード操作) を無効にする。付いていると関節の目標値を上書きしてくる")]
    [SerializeField] bool disableImporterController = true;

    // ROS の関節名 -> 動かすリンク (GameObject) 名
    static readonly Dictionary<string, string[]> jointToLinks = new Dictionary<string, string[]>
    {
        { "joint1", new[] { "link1" } },
        { "joint2", new[] { "link2" } },
        { "joint3", new[] { "link3" } },
        { "joint4", new[] { "link4" } },
        { "joint5", new[] { "link5" } },
        { "joint6", new[] { "link6" } },
        { "joint7", new[] { "link7" } },
        // グリッパー: ROS からは drive_joint だけが来る。mimic の関節にも同じ値を入れる
        { "drive_joint", new[] {
            "left_outer_knuckle", "left_finger", "left_inner_knuckle",
            "right_outer_knuckle", "right_finger", "right_inner_knuckle" } },
    };

    readonly Dictionary<string, ArticulationBody> bodyByName = new Dictionary<string, ArticulationBody>();
    readonly HashSet<string> warned = new HashSet<string>();

    void Start()
    {
        foreach (var body in GetComponentsInChildren<ArticulationBody>(true))
        {
            bodyByName[body.name] = body;
            if (freezeRootAndDisableGravity)
            {
                body.useGravity = false;
                if (body.isRoot) body.immovable = true;
            }
        }

        if (disableImporterController)
        {
            foreach (var mb in GetComponents<MonoBehaviour>())
            {
                if (mb != this && mb.GetType().Name == "Controller") mb.enabled = false;
            }
        }

        Debug.Log($"[XArmJointStateSubscriber] {bodyByName.Count} 個の ArticulationBody を登録。{topic} を購読");
        ROSConnection.GetOrCreateInstance().Subscribe<JointStateMsg>(topic, OnJointStates);
    }

    // ROSConnection はメインスレッドでコールバックを呼ぶので、ここで直接触ってよい
    void OnJointStates(JointStateMsg msg)
    {
        int n = Mathf.Min(msg.name.Length, msg.position.Length);
        for (int i = 0; i < n; i++)
        {
            if (!jointToLinks.TryGetValue(msg.name[i], out var links)) continue;
            float deg = (float)msg.position[i] * Mathf.Rad2Deg;  // xArm は全部回転関節
            foreach (var linkName in links)
            {
                if (!bodyByName.TryGetValue(linkName, out var body))
                {
                    if (warned.Add(linkName))
                        Debug.LogWarning($"[XArmJointStateSubscriber] {msg.name[i]} を反映する {linkName} が見つからない");
                    continue;
                }
                var drive = body.xDrive;
                drive.stiffness = stiffness;
                drive.damping = damping;
                drive.forceLimit = forceLimit;
                drive.target = deg;
                body.xDrive = drive;
            }
        }
    }
}
