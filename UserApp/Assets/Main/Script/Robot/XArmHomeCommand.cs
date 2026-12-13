using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;
using UnityEngine.InputSystem;

/// <summary>
/// キー (既定 S) を押すと /unity/go_home (std_msgs/Empty) を送り、xArm7 を初期位置 (全関節 0) に戻す。
/// 実際の移動は ROS 側の unity_command_bridge.py が MoveIt で行い、
/// 結果は /unity/joint_states 経由で XArmJointStateSubscriber が Unity に反映する。
/// 適当な GameObject (UF_ROBOT など) に付けるだけで動く。
/// </summary>
public class XArmHomeCommand : MonoBehaviour
{
    [SerializeField] string topic = "/unity/go_home";
    [SerializeField] Key key = Key.S;

    ROSConnection ros;

    void Start()
    {
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<EmptyMsg>(topic);
    }

    void Update()
    {
        var keyboard = Keyboard.current;
        if (keyboard == null || !keyboard[key].wasPressedThisFrame) return;

        ros.Publish(topic, new EmptyMsg());
        Debug.Log($"[XArmHomeCommand] {topic} を送信 (初期位置へ移動)");
    }
}
