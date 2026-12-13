#!/usr/bin/env python3
"""/joint_states (ros2_control が 150Hz で出す) を間引いて /unity/joint_states に流す。

Unity (ROS-TCP-Connector) に 150Hz で送ると無駄が多いので、最新値だけを rate Hz で送り直す。
シミュレーション (fake) でも実機 (realmove) でも同じように使える。

  python3 joint_state_relay.py --ros-args -p rate:=30.0
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


class JointStateRelay(Node):
    def __init__(self):
        super().__init__('unity_joint_state_relay')
        rate = self.declare_parameter('rate', 30.0).value
        in_topic = self.declare_parameter('in_topic', '/joint_states').value
        out_topic = self.declare_parameter('out_topic', '/unity/joint_states').value
        self._latest = {}  # joint name -> (position, velocity, effort)
        self._sub = self.create_subscription(JointState, in_topic, self._on_msg, qos_profile_sensor_data)
        self._pub = self.create_publisher(JointState, out_topic, 10)
        self._timer = self.create_timer(1.0 / rate, self._on_timer)
        self.get_logger().info(f'{in_topic} -> {out_topic} @ {rate} Hz')

    def _on_msg(self, msg: JointState):
        # 腕とグリッパーが別々のメッセージで来ても、名前ごとに最新値を覚えてまとめて送る
        for i, name in enumerate(msg.name):
            pos = msg.position[i] if i < len(msg.position) else 0.0
            self._latest[name] = pos

    def _on_timer(self):
        if not self._latest:
            return
        out = JointState()
        out.header.stamp = self.get_clock().now().to_msg()
        out.name = list(self._latest.keys())
        out.position = [float(v) for v in self._latest.values()]
        self._pub.publish(out)


def main():
    rclpy.init()
    node = JointStateRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
