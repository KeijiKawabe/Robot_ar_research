#!/usr/bin/env python3
"""Unity で指定した置き場所 (PlaceTarget) を受け取り、ほかのノードと RViz に配る。

置き場所は衝突物体ではないので Planning Scene には入れない。

config/place_targets.yaml (~fixed_file) に書いた「いつも使う置き場所」(link_base) は、Unity が無くても起動時から配る。
Unity から届いた置き場所とは合わせて配る (同じ id は Unity のものが優先)。

frame_id が "desk" (机の QR A・B 基準。Quest の DeskQrReference と同じ: x = A→B, y = 上から見て x の左, z = 上) なら、
desk_calib.yaml (~desk_calib) で link_base に直してから配る。Quest の机の基準と実機が QR でつながるので、
Unity の仮想ロボットの置き場所が実物とずれていても、置き場所は実物の机の上の位置になる。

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
import math
import os

import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


class PlaceTargets(Node):
    def __init__(self):
        super().__init__('unity_place_targets')
        self.default_frame = self.declare_parameter('default_frame', 'link_base').value
        here = os.path.dirname(os.path.abspath(__file__))
        self.desk_calib = self.declare_parameter('desk_calib', os.path.join(here, 'config', 'desk_calib.yaml')).value
        self._desk = None        # (原点 [x, y, z], yaw) link_base から見た机の座標。最初に desk が来たときに読む
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub = self.create_publisher(String, '/scene/place_targets', latched)
        self._markers = self.create_publisher(MarkerArray, '/scene/place_targets/markers', latched)
        self._last = None
        self._fixed = self._load_fixed(
            self.declare_parameter('fixed_file', os.path.join(here, 'config', 'place_targets.yaml')).value)
        self.create_subscription(String, '/unity/scene/place_targets', self._on_msg, 10)
        self.get_logger().info('/unity/scene/place_targets -> /scene/place_targets (+ markers)')
        if self._fixed:
            self._emit(self.default_frame, [])

    @staticmethod
    def _parse(t):
        return {'id': str(t['id']),
                'label': str(t.get('label', '')),
                'size': [float(v) for v in t.get('size', [0.1, 0.1, 0.1])],
                'position': [float(v) for v in t['position']],
                'orientation': [float(v) for v in t.get('orientation', [0.0, 0.0, 0.0, 1.0])]}

    def _load_fixed(self, path):
        """いつも使う置き場所 (link_base)。ファイルが無ければ空"""
        try:
            with open(path, encoding='utf-8') as f:
                data = yaml.safe_load(f) or {}
        except OSError:
            return []
        except yaml.YAMLError as e:
            self.get_logger().warn(f'{path} が読めない: {e}')
            return []
        if (data.get('frame_id') or 'link_base') != 'link_base':
            self.get_logger().warn(f'{path}: frame_id は link_base だけ使える。読み飛ばす')
            return []
        out = []
        for t in data.get('targets') or []:
            try:
                out.append(self._parse(t))
            except (KeyError, TypeError, ValueError) as e:
                self.get_logger().warn(f'{path}: 置き場所の形式が違う: {t} ({e})')
        return out

    def _emit(self, frame, targets):
        """いつも使う置き場所を合わせて配る (中身が変わったときだけ)"""
        if frame == 'link_base':
            ids = {t['id'] for t in targets}
            targets = [t for t in self._fixed if t['id'] not in ids] + targets
        out = {'frame_id': frame, 'targets': targets}
        if out == self._last:
            return
        self._last = out
        self._pub.publish(String(data=json.dumps(out, ensure_ascii=False)))
        self._markers.publish(self._make_markers(frame, targets))
        self.get_logger().info('置き場所: ' + ', '.join(t['id'] for t in targets))

    def _on_msg(self, msg: String):
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError as e:
            self.get_logger().warn(f'JSON が読めない: {e}')
            return
        frame = data.get('frame_id') or self.default_frame
        from_desk = frame == 'desk'
        if from_desk:
            if self._desk is None:
                try:
                    from desk_objects import desk_frame
                    self._desk = desk_frame(self.desk_calib)
                except (OSError, ValueError, KeyError, TypeError) as e:
                    self.get_logger().warn(f'机の座標の置き場所を直せない ({self.desk_calib}): {e}',
                                           throttle_duration_sec=10.0)
                    return
            frame = 'link_base'
        targets = []
        for t in data.get('targets', []):
            try:
                targets.append(self._parse(t))
            except (KeyError, TypeError, ValueError) as e:
                self.get_logger().warn(f'置き場所の形式が違う: {t} ({e})')
                continue
            if from_desk:
                self._desk_to_base(targets[-1])
        self._emit(frame, targets)

    def _desk_to_base(self, t):
        """机の座標の置き場所 -> link_base (位置と、z 軸まわりの向き)"""
        (ox, oy, oz), yaw = self._desk
        c, s = math.cos(yaw), math.sin(yaw)
        x, y, z = t['position']
        t['position'] = [round(ox + c * x - s * y, 4), round(oy + s * x + c * y, 4), round(oz + z, 4)]
        qx, qy, qz, qw = t['orientation']
        hz, hw = math.sin(yaw / 2.0), math.cos(yaw / 2.0)          # z 軸まわりに yaw 回す
        t['orientation'] = [round(v, 5) for v in (hw * qx - hz * qy, hw * qy + hz * qx, hw * qz + hz * qw, hw * qw - hz * qz)]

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
