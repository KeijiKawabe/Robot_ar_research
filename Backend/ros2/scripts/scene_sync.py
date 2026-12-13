#!/usr/bin/env python3
"""Unity (や検出ノード) から届く箱の一覧を、MoveIt の Planning Scene に衝突物体として反映する。

入力: /unity/scene/objects  std_msgs/String (JSON)
    {"frame_id": "link_base",                       # 省略時 link_base
     "objects": [{"id": "box_red",                  # 物体ごとに一意
                  "size": [x, y, z],                # 箱の各辺 [m] (frame_id の軸)
                  "position": [x, y, z],            # 箱の中心 [m]
                  "orientation": [x, y, z, w]}]}    # 省略時は回転なし
  一覧は「いまある物体すべて」。前回あって今回ない物体は Planning Scene から消す。
  位置・サイズが ~move_tolerance [m] / ~angle_tolerance [rad] 以上変わった物体だけ送り直す。

Planning Scene 上の id は "<prefix><id>" (既定 prefix "unity/")。prefix の付いた物体だけを管理するので、
ほかのノードが入れた物体には触らない。ロボットに attach された物体 (把持中) も上書きしない。

テスト (Unity なしで箱を 1 つ入れる):
  ros2 topic pub --once /unity/scene/objects std_msgs/String \
    "{data: '{\\"objects\\": [{\\"id\\": \\"box1\\", \\"size\\": [0.05,0.05,0.05], \\"position\\": [0.4,0.0,0.025]}]}'}"
"""
import json
import math

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import GetPlanningScene
from moveit_msgs.msg import PlanningSceneComponents
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String


def _angle_between(q1, q2):
    d = abs(sum(a * b for a, b in zip(q1, q2)))
    return 2.0 * math.acos(min(1.0, d))


class SceneSync(Node):
    def __init__(self):
        super().__init__('unity_scene_sync')
        self.prefix = self.declare_parameter('prefix', 'unity/').value
        self.default_frame = self.declare_parameter('default_frame', 'link_base').value
        self.move_tol = self.declare_parameter('move_tolerance', 0.005).value
        self.angle_tol = self.declare_parameter('angle_tolerance', 0.02).value
        topic = self.declare_parameter('topic', '/unity/scene/objects').value

        self._sent = {}  # id -> (frame, size, position, orientation)
        self._pub = self.create_publisher(PlanningScene, '/planning_scene', 10)
        self._get_scene = self.create_client(GetPlanningScene, '/get_planning_scene')
        self._attached = set()
        self._attached_timer = self.create_timer(1.0, self._refresh_attached)
        self._attached_pending = None
        self.create_subscription(String, topic, self._on_objects, 10)
        self.get_logger().info(f'{topic} -> Planning Scene (id prefix "{self.prefix}")')

    # 把持中 (attach 済み) の物体は上書きしない
    def _refresh_attached(self):
        if self._attached_pending is not None or not self._get_scene.service_is_ready():
            return
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
        self._attached_pending = self._get_scene.call_async(req)
        self._attached_pending.add_done_callback(self._on_attached)

    def _on_attached(self, fut):
        self._attached_pending = None
        try:
            res = fut.result()
        except Exception:  # noqa: BLE001
            return
        self._attached = {a.object.id for a in res.scene.robot_state.attached_collision_objects}

    def _on_objects(self, msg: String):
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError as e:
            self.get_logger().warn(f'JSON が読めない: {e}')
            return
        frame = data.get('frame_id') or self.default_frame
        incoming = {}
        for o in data.get('objects', []):
            try:
                oid = self.prefix + str(o['id'])
                size = [float(v) for v in o['size']]
                pos = [float(v) for v in o['position']]
                ori = [float(v) for v in o.get('orientation', [0.0, 0.0, 0.0, 1.0])]
            except (KeyError, TypeError, ValueError) as e:
                self.get_logger().warn(f'物体の形式が違う: {o} ({e})')
                continue
            incoming[oid] = (o.get('frame_id') or frame, size, pos, ori)

        objs = []
        for oid, val in incoming.items():
            if oid in self._attached:
                continue
            prev = self._sent.get(oid)
            if prev is not None and not self._changed(prev, val):
                continue
            objs.append(self._make(oid, val, CollisionObject.ADD))
            self._sent[oid] = val
        for oid in list(self._sent):
            if oid not in incoming and oid not in self._attached:
                co = CollisionObject()
                co.id = oid
                co.header.frame_id = self._sent[oid][0]
                co.operation = CollisionObject.REMOVE
                objs.append(co)
                del self._sent[oid]
        if not objs:
            return
        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = objs
        self._pub.publish(scene)

    def _changed(self, a, b):
        if a[0] != b[0]:
            return True
        if any(abs(x - y) > self.move_tol for x, y in zip(a[1], b[1])):
            return True
        if math.dist(a[2], b[2]) > self.move_tol:
            return True
        return _angle_between(a[3], b[3]) > self.angle_tol

    @staticmethod
    def _make(oid, val, op):
        frame, size, pos, ori = val
        co = CollisionObject()
        co.id = oid
        co.header.frame_id = frame
        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = size
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = pos
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = ori
        co.pose = pose  # 物体の基準姿勢 (Humble から使える)
        co.primitives = [box]
        co.primitive_poses = [Pose()]  # 物体の基準からの相対 (中心そのもの)
        co.primitive_poses[0].orientation.w = 1.0
        co.operation = op
        return co


def main():
    rclpy.init()
    node = SceneSync()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
