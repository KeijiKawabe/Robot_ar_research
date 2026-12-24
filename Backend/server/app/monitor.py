"""確認ページ (/real, /rviz) のために ROS から読むもの。RosBridge のノードに相乗りする。

  /real   カメラの確認: 検出結果を描いた画像 (color_boxes.py / aruco_boxes.py の ~/debug_image) と
          検出の状態 (color_boxes.py の ~/status)
  /rviz   MoveIt の確認: Planning Scene に入っている衝突物体 (/get_planning_scene) を link_base 基準で読み、
          カメラが出した箱 (/unity/scene/objects) と比べる。手先 (link_tcp) の位置も TF から読む

画像と Planning Scene は、ページが開かれている間だけ読む (閉じて数秒たつと購読をやめる)。
検出ノードは ~/debug_image を「購読されているときだけ」描くので、ページを閉じれば負荷も無くなる。
"""
from __future__ import annotations

import json
import math
import time
from typing import Optional

IMAGE_TOPICS = {
    # 表示の種類 -> 候補のトピック (先に届いたものを使う)
    'debug': ['/color_boxes/debug_image', '/aruco_boxes/debug_image'],
    'mask': ['/color_boxes/debug_mask'],
}
STATUS_TOPIC = '/color_boxes/status'
BASE_FRAME = 'link_base'
TCP_FRAMES = ('link_tcp', 'link_eef')
WATCH_SECONDS = 4.0          # 最後に要求されてからこの時間は読み続ける
JPEG_QUALITY = 80


def _quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def _rotate(q, v):
    x, y, z, w = q
    vx, vy, vz = v
    # v' = v + 2 w (q x v) + 2 q x (q x v)
    cx, cy, cz = y * vz - z * vy, z * vx - x * vz, x * vy - y * vx
    dx, dy, dz = y * cz - z * cy, z * cx - x * cz, x * cy - y * cx
    return (vx + 2.0 * (w * cx + dx), vy + 2.0 * (w * cy + dy), vz + 2.0 * (w * cz + dz))


def compose(p1, q1, p2, q2):
    """姿勢 (p1, q1) の座標系で表した姿勢 (p2, q2) を、親の座標系に直す。"""
    r = _rotate(q1, p2)
    return (p1[0] + r[0], p1[1] + r[1], p1[2] + r[2]), _quat_mul(q1, q2)


def _pose(msg):
    p, q = msg.position, msg.orientation
    if q.x == 0.0 and q.y == 0.0 and q.z == 0.0 and q.w == 0.0:     # 未設定の姿勢
        return (p.x, p.y, p.z), (0.0, 0.0, 0.0, 1.0)
    return (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)


class RosMonitor:
    def __init__(self, node):
        from moveit_msgs.srv import GetPlanningScene
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image
        from std_msgs.msg import String
        from tf2_ros import Buffer, TransformListener

        self._node = node
        self._Image = Image
        self._qos = qos_profile_sensor_data
        self._GetPlanningScene = GetPlanningScene
        # 画像: 種類 -> 状態
        self._views = {kind: {'until': 0.0, 'subs': [], 'jpeg': None, 'seq': 0, 'stamp': None, 'topic': None,
                              'error': None} for kind in IMAGE_TOPICS}
        self.status: Optional[dict] = None
        self._status_at: Optional[float] = None
        node.create_subscription(String, STATUS_TOPIC, self._on_status, 1)
        # Planning Scene
        self._scene_until = 0.0
        self._scene_pending = None
        self._planning: Optional[dict] = None
        self._client = node.create_client(GetPlanningScene, '/get_planning_scene')
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, node)
        node.create_timer(0.5, self._tick)

    # ---- ページ側から呼ぶ (別スレッド) ----------------------------------------
    def frame(self, kind: str):
        """最新の JPEG を返す: (連番, bytes | None)。呼ぶたびに「まだ見ている」ことになる。"""
        v = self._views[kind]
        v['until'] = time.monotonic() + WATCH_SECONDS
        return v['seq'], v['jpeg']

    def camera_state(self) -> dict:
        now = time.monotonic()
        views = {}
        for kind, v in self._views.items():
            age = None if v['stamp'] is None else round(now - v['stamp'], 2)
            views[kind] = {'topic': v['topic'], 'age': age, 'alive': age is not None and age < 2.0, 'error': v['error']}
        status_age = None if self._status_at is None else round(now - self._status_at, 2)
        return {'status': self.status if status_age is not None and status_age < 3.0 else None,
                'status_age': status_age, 'views': views}

    def planning_state(self) -> dict:
        self._scene_until = time.monotonic() + WATCH_SECONDS
        p = self._planning
        if p is not None and time.monotonic() - p['at'] > 3.0:
            p = None
        return {'service_ready': self._client.service_is_ready(),
                'objects': None if p is None else p['objects'],
                'age': None if p is None else round(time.monotonic() - p['at'], 2),
                'tcp': self._tcp()}

    # ---- ROS 側 (rclpy のスレッド) --------------------------------------------
    def _on_status(self, msg):
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if isinstance(data, dict):
            self.status, self._status_at = data, time.monotonic()

    def _tick(self):
        now = time.monotonic()
        for kind, v in self._views.items():
            if now < v['until'] and not v['subs']:
                for topic in IMAGE_TOPICS[kind]:
                    v['subs'].append(self._node.create_subscription(
                        self._Image, topic, lambda m, k=kind, t=topic: self._on_image(k, t, m), self._qos))
            elif now >= v['until'] and v['subs']:
                for sub in v['subs']:
                    self._node.destroy_subscription(sub)
                v.update(subs=[], jpeg=None, stamp=None, topic=None)
        if now < self._scene_until and self._scene_pending is None and self._client.service_is_ready():
            from moveit_msgs.msg import PlanningSceneComponents as C
            req = self._GetPlanningScene.Request()
            req.components.components = (C.WORLD_OBJECT_NAMES | C.WORLD_OBJECT_GEOMETRY
                                         | C.ROBOT_STATE_ATTACHED_OBJECTS)
            self._scene_pending = self._client.call_async(req)
            self._scene_pending.add_done_callback(self._on_scene)

    def _on_image(self, kind, topic, msg):
        v = self._views[kind]
        try:
            import cv2
            import numpy as np
            enc = msg.encoding.lower()
            ch = {'mono8': 1, '8uc1': 1, 'bgr8': 3, 'rgb8': 3}.get(enc)
            if ch is None:
                raise ValueError(f'画像の形式 {msg.encoding} には対応していない')
            buf = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch]
            img = np.ascontiguousarray(buf).reshape(msg.height, msg.width, ch) if ch > 1 else np.ascontiguousarray(buf)
            if enc == 'rgb8':
                img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            ok, jpeg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
            if not ok:
                raise ValueError('JPEG にできない')
        except Exception as e:  # noqa: BLE001  1 枚の失敗で止めない
            v['error'] = str(e)
            return
        v.update(jpeg=jpeg.tobytes(), seq=v['seq'] + 1, stamp=time.monotonic(), topic=topic, error=None)

    def _to_base(self, frame, pos, quat):
        """frame で表した姿勢を link_base に直す。TF が無ければ None。"""
        if frame in ('', BASE_FRAME):
            return pos, quat
        from rclpy.time import Time
        try:
            tf = self._tf.lookup_transform(BASE_FRAME, frame, Time())
        except Exception:  # noqa: BLE001
            # MoveIt の planning frame (world) は、xArm では link_base と同じ位置に固定されている
            return (pos, quat) if frame == 'world' else None
        t, q = tf.transform.translation, tf.transform.rotation
        return compose((t.x, t.y, t.z), (q.x, q.y, q.z, q.w), pos, quat)

    def _object(self, co, attached_to=None):
        pos, quat = _pose(co.pose)
        size = None
        if co.primitives:
            if co.primitive_poses:
                pos, quat = compose(pos, quat, *_pose(co.primitive_poses[0]))
            prim = co.primitives[0]
            if prim.type == prim.BOX and len(prim.dimensions) >= 3:
                size = [round(float(d), 4) for d in prim.dimensions[:3]]
        frame = co.header.frame_id
        base = self._to_base(frame, pos, quat)
        out = {'id': co.id, 'frame_id': frame, 'size': size, 'attached_to': attached_to,
               'position': None, 'orientation': None}
        if base is not None:
            out['position'] = [round(float(v), 4) for v in base[0]]
            out['orientation'] = [round(float(v), 5) for v in base[1]]
        return out

    def _on_scene(self, fut):
        self._scene_pending = None
        try:
            scene = fut.result().scene
        except Exception:  # noqa: BLE001
            return
        objects = [self._object(co) for co in scene.world.collision_objects]
        objects += [self._object(a.object, attached_to=a.link_name)
                    for a in scene.robot_state.attached_collision_objects]
        objects.sort(key=lambda o: o['id'])
        self._planning = {'objects': objects, 'at': time.monotonic()}

    def _tcp(self):
        from rclpy.time import Time
        for frame in TCP_FRAMES:
            try:
                tf = self._tf.lookup_transform(BASE_FRAME, frame, Time())
            except Exception:  # noqa: BLE001
                continue
            t, q = tf.transform.translation, tf.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            return {'frame': frame, 'position': [round(t.x, 4), round(t.y, 4), round(t.z, 4)],
                    'yaw_deg': round(math.degrees(yaw), 1)}
        return None
