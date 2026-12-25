#!/usr/bin/env python3
"""カメラで見つけた箱を、机の座標 (QR A・B 基準) に直して Unity (Quest) へ送る。

  /unity/scene/objects (link_base 基準。color_boxes.py が出す) -> /scene/objects (机の座標、std_msgs/String の JSON)

机の座標 (desk_calib.py・Quest の DeskQrReference.cs と同じ):
  原点 = QR A の中心 (机の面)、+X = A から B へ、+Z = 上、+Y = Z × X
Quest も同じ QR A・B から机の原点 (DeskOrigin) を作るので、Unity はこの位置を DeskOrigin の子として置くだけで
実物の箱に重なる。Unity の座標へは (x, y, z)_Unity = (x, z, y)_ROS、向きは Y 軸まわりに -yaw_deg。

JSON:
  {"frame_id": "desk", "stamp": 秒,
   "robot_base": {"position": [x, y, z], "yaw_deg": 度},        # 机から見た link_base (仮想のロボットを置く用)
   "objects": [{"id", "label", "color", "size": [x, y, z], "position": [x, y, z], "yaw_deg": 度}]}

  python3 desk_objects.py --ros-args -p desk_calib:=config/desk_calib.yaml
"""
import json
import math
import os

import rclpy
import yaml
from rclpy.node import Node
from std_msgs.msg import String


def desk_frame(path):
    """desk_calib.yaml -> (原点 [x, y, z], yaw [rad])。link_base から見た机の座標"""
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    points, desk = data.get('points') or {}, data.get('desk') or {}
    if 'A' not in points or 'B' not in points:
        raise ValueError(f'{path}: QR A・B の位置がまだ無い (desk_calib.py record A / record B / solve)')
    a, b = points['A']['position'], points['B']['position']
    return ([float(a[0]), float(a[1]), float(desk.get('table_z', 0.0))],
            math.atan2(float(b[1]) - float(a[1]), float(b[0]) - float(a[0])))


def to_desk(position, yaw, origin, desk_yaw):
    """link_base の位置と向き (z 軸まわり) -> 机の座標"""
    dx, dy, dz = (position[i] - origin[i] for i in range(3))
    c, s = math.cos(desk_yaw), math.sin(desk_yaw)
    out_yaw = (yaw - desk_yaw + math.pi) % (2.0 * math.pi) - math.pi
    return [c * dx + s * dy, -s * dx + c * dy, dz], out_yaw


class DeskObjects(Node):
    def __init__(self):
        super().__init__('desk_objects')
        here = os.path.dirname(os.path.abspath(__file__))
        path = self.declare_parameter('desk_calib', os.path.join(here, 'config', 'desk_calib.yaml')).value
        src = self.declare_parameter('input_topic', '/unity/scene/objects').value
        dst = self.declare_parameter('output_topic', '/scene/objects').value
        self.origin, self.yaw = desk_frame(path)
        base, base_yaw = to_desk([0.0, 0.0, 0.0], 0.0, self.origin, self.yaw)
        self.robot_base = {'position': [round(v, 4) for v in base], 'yaw_deg': round(math.degrees(base_yaw), 2)}
        self.pub = self.create_publisher(String, dst, 10)
        self.create_subscription(String, src, self.on_objects, 10)
        self.get_logger().info(f'{src} -> {dst} (机の座標)。机の原点 = link_base の {self.origin}, '
                               f'向き {math.degrees(self.yaw):.1f}°')

    def on_objects(self, msg):
        try:
            data = json.loads(msg.data)
            if data.get('frame_id', 'link_base') != 'link_base':
                raise ValueError('link_base 基準の箱が必要です')
            objects = []
            for o in data.get('objects', []):
                q = o.get('orientation') or [0.0, 0.0, 0.0, 1.0]
                pos, yaw = to_desk(o['position'], 2.0 * math.atan2(q[2], q[3]), self.origin, self.yaw)
                objects.append({'id': o['id'], 'label': o.get('label', ''), 'size': o['size'],
                                'color': o.get('color', ''),
                                'position': [round(v, 4) for v in pos], 'yaw_deg': round(math.degrees(yaw), 2)})
        except (ValueError, KeyError, TypeError, IndexError) as e:
            self.get_logger().warn(f'箱の一覧が読めない: {e}', throttle_duration_sec=5.0)
            return
        self.pub.publish(String(data=json.dumps({
            'frame_id': 'desk', 'stamp': self.get_clock().now().nanoseconds * 1e-9,
            'robot_base': self.robot_base, 'objects': objects}, ensure_ascii=False)))


def main():
    rclpy.init()
    try:
        node = DeskObjects()
    except (OSError, ValueError) as e:
        print(f'[desk_objects] 起動しない: {e}', flush=True)
        return
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
