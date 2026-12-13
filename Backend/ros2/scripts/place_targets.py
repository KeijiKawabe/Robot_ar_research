#!/usr/bin/env python3
"""Unity で指定した置き場所 (PlaceTarget) を受け取り、ほかのノードと RViz に配る。

置き場所は衝突物体ではないので Planning Scene には入れない。

入力: /unity/scene/place_targets  std_msgs/String (JSON)
    {"frame_id": "link_base",
     "targets": [{"id": "tray_left",                 # 指令で使う名前
                  "label": "左のトレー",              # LLM や人が呼ぶ名前 (空でもよい)
                  "size": [x, y, z],                 # 置き場所の広さ [m] (x 前後, y 左右, z 高さ)
                  "position": [x, y, z],             # 置いた箱の底面の中心が来る位置 [m]
                  "orientation": [x, y, z, w]}]}     # 置くときの向き (z 軸まわりのみ)

出力:
  /scene/place_targets          std_msgs/String (JSON, transient_local = あとから購読しても最新が届く)
      入力と同じ形。中身が変わったときだけ出す。Pick & Place の指令側はこれを見て
      「箱 id -> 置き場所 id」を座標に直す。
  /scene/place_targets/markers  visualization_msgs/MarkerArray (transient_local)
      RViz 用。半透明の緑の箱 (置き場所の広さ) と名前の文字。

テスト (Unity なし):
  ros2 topic pub --once /unity/scene/place_targets std_msgs/String \\
    "{data: '{\\"targets\\": [{\\"id\\": \\"tray_left\\", \\"label\\": \\"left tray\\", \\"size\\": [0.15,0.15,0.1], \\"position\\": [0.35,0.25,0.0]}]}'}"
"""
import json

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


class PlaceTargets(Node):
    def __init__(self):
        super().__init__('unity_place_targets')
        self.default_frame = self.declare_parameter('default_frame', 'link_base').value
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub = self.create_publisher(String, '/scene/place_targets', latched)
        self._markers = self.create_publisher(MarkerArray, '/scene/place_targets/markers', latched)
        self._last = None
        self.create_subscription(String, '/unity/scene/place_targets', self._on_msg, 10)
        self.get_logger().info('/unity/scene/place_targets -> /scene/place_targets (+ markers)')

    def _on_msg(self, msg: String):
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError as e:
            self.get_logger().warn(f'JSON が読めない: {e}')
            return
        frame = data.get('frame_id') or self.default_frame
        targets = []
        for t in data.get('targets', []):
            try:
                targets.append({
                    'id': str(t['id']),
                    'label': str(t.get('label', '')),
                    'size': [float(v) for v in t.get('size', [0.1, 0.1, 0.1])],
                    'position': [float(v) for v in t['position']],
                    'orientation': [float(v) for v in t.get('orientation', [0.0, 0.0, 0.0, 1.0])],
                })
            except (KeyError, TypeError, ValueError) as e:
                self.get_logger().warn(f'置き場所の形式が違う: {t} ({e})')
        out = {'frame_id': frame, 'targets': targets}
        if out == self._last:
            return
        self._last = out
        self._pub.publish(String(data=json.dumps(out, ensure_ascii=False)))
        self._markers.publish(self._make_markers(frame, targets))
        self.get_logger().info('置き場所: ' + ', '.join(t['id'] for t in targets))

    def _make_markers(self, frame, targets):
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        now = self.get_clock().now().to_msg()
        for i, t in enumerate(targets):
            sx, sy, sz = t['size']
            px, py, pz = t['position']
            qx, qy, qz, qw = t['orientation']

            box = Marker()
            box.header.frame_id = frame
            box.header.stamp = now
            box.ns = 'place_area'
            box.id = i
            box.type = Marker.CUBE
            box.pose.position.x, box.pose.position.y, box.pose.position.z = px, py, pz + sz / 2.0
            box.pose.orientation.x, box.pose.orientation.y = qx, qy
            box.pose.orientation.z, box.pose.orientation.w = qz, qw
            box.scale.x, box.scale.y, box.scale.z = sx, sy, sz
            box.color.r, box.color.g, box.color.b, box.color.a = 0.2, 0.9, 0.4, 0.3
            arr.markers.append(box)

            text = Marker()
            text.header = box.header
            text.ns = 'place_label'
            text.id = i
            text.type = Marker.TEXT_VIEW_FACING
            text.pose.position.x, text.pose.position.y, text.pose.position.z = px, py, pz + sz + 0.03
            text.pose.orientation.w = 1.0
            text.scale.z = 0.03
            text.color.r = text.color.g = text.color.b = text.color.a = 1.0
            text.text = t['id'] + (f" ({t['label']})" if t['label'] else '')
            arr.markers.append(text)
        return arr


def main():
    rclpy.init()
    node = PlaceTargets()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
