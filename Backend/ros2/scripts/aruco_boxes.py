#!/usr/bin/env python3
"""環境カメラの画像から箱の ArUco マーカーを検出し、箱の一覧を Unity と同じ JSON で配信する。

Unity の PlanningSceneObjectsPublisher の代わり。scene_sync.py / pick_place.py / Web サーバーはそのまま使える
(同時に Unity 側からも /unity/scene/objects を出すと取り合いになるので、どちらか片方だけにする)。

入力:
  ~image_topic        sensor_msgs/Image       (既定 /camera/image_raw。bgr8 / rgb8 / mono8 / bgra8 / rgba8)
  ~camera_info_topic  sensor_msgs/CameraInfo  (既定 /camera/camera_info。内部パラメータ K と歪み D)
  TF  base_frame <- カメラの光学座標系 (画像の header.frame_id。~camera_frame で上書き可)
      カメラとロボットのキャリブレーション結果を静的 TF で出しておく。仮に手で測った値を入れるなら:
        ros2 run tf2_ros static_transform_publisher --x 0.4 --y -0.6 --z 0.8 \\
            --qx ... --qy ... --qz ... --qw ... --frame-id link_base --child-frame-id camera_optical_frame
      (光学座標系 = z が前、x が右、y が下)
  /pick/status          pick_place.py の進み具合。つかみに行っている箱の更新を止めるのに使う
  /get_planning_scene   ロボットに attach されている (つかんでいる) 箱を調べる

出力:
  ~output_topic         std_msgs/String (JSON)  (既定 /unity/scene/objects、publish_rate Hz)
      {"frame_id": "link_base", "objects": [{"id", "label"(あれば), "size", "position", "orientation"}]}
      position / orientation は箱の中心。画像が 1 枚も処理できていない間は何も出さない。
  ~/debug_image         sensor_msgs/Image (bgr8)  検出結果を描いた画像 (購読されているときだけ出す)

箱の定義 (マーカー ID -> 箱の id・大きさ・マーカーの貼り方) は ~config の YAML (既定 config/aruco_boxes.yaml)。

  python3 aruco_boxes.py --ros-args -p image_topic:=/camera/image_raw -p table_z:=0.0
  (パラメータの一覧は ArucoBoxes.__init__ の先頭)
"""
import json
import math
import os
import time

import cv2
import numpy as np
import rclpy
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from aruco_boxes_core import (BoxConfig, BoxTracker, MarkerDetector, box_pose, make_T,
                              marker_pose_candidates, matrix_from_quat, objects_message)

_CHANNELS = {'mono8': 1, '8uc1': 1, 'bgr8': 3, 'rgb8': 3, '8uc3': 3, 'bgra8': 4, 'rgba8': 4}
_TO_GRAY = {'bgr8': cv2.COLOR_BGR2GRAY, '8uc3': cv2.COLOR_BGR2GRAY, 'rgb8': cv2.COLOR_RGB2GRAY,
            'bgra8': cv2.COLOR_BGRA2GRAY, 'rgba8': cv2.COLOR_RGBA2GRAY}
_PICK_ACTIVE = ('accepted', 'planning', 'moving', 'grasping', 'lifting', 'placing')


def image_to_gray(msg):
    """sensor_msgs/Image -> グレースケールの numpy 配列 (cv_bridge を使わない)。"""
    enc = msg.encoding.lower()
    ch = _CHANNELS.get(enc)
    if ch is None:
        raise ValueError(f'画像の形式 {msg.encoding} には対応していない')
    buf = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch]
    if ch == 1:
        return np.ascontiguousarray(buf)
    return cv2.cvtColor(np.ascontiguousarray(buf).reshape(msg.height, msg.width, ch), _TO_GRAY[enc])


class ArucoBoxes(Node):
    def __init__(self):
        super().__init__('aruco_boxes')
        p = self.declare_parameter
        here = os.path.dirname(os.path.abspath(__file__))
        config_path = p('config', os.path.join(here, 'config', 'aruco_boxes.yaml')).value
        image_topic = p('image_topic', '/camera/image_raw').value
        info_topic = p('camera_info_topic', '/camera/camera_info').value
        output_topic = p('output_topic', '/unity/scene/objects').value
        self.base_frame = p('base_frame', 'link_base').value
        self.camera_frame = p('camera_frame', '').value            # 空なら画像の header.frame_id
        self.rectified = p('rectified', False).value               # 歪み補正済みの画像 (image_rect) なら true
        self.upright = p('upright', True).value                    # 箱は机に水平に置かれている前提にする
        # 机の上面の高さ [m] (link_base)。箱の高さが決まるので位置が正確になる。nan で無効 (PnP の奥行きを使う)
        table_z = p('table_z', 0.0).value
        self.table_z = None if math.isnan(table_z) else float(table_z)
        self.max_tilt = math.radians(p('max_tilt_deg', 40.0).value)
        self.min_period = 1.0 / max(0.1, p('max_rate', 15.0).value)  # 画像を処理する上限 [Hz]
        self.scene_prefix = p('scene_prefix', 'unity/').value      # Planning Scene 上の id の接頭辞
        self.pick_timeout = p('pick_timeout', 120.0).value         # /pick/status が途切れたとき停止を解く時間 [s]
        self.tracker = BoxTracker(alpha=p('smoothing', 0.3).value,
                                  jump_dist=p('jump_distance', 0.03).value,
                                  jump_angle=math.radians(p('jump_angle_deg', 20.0).value),
                                  lost_timeout=p('lost_timeout', 2.0).value,
                                  min_hits=p('min_hits', 3).value)

        self.config = BoxConfig.load(config_path)
        self.detector = MarkerDetector(self.config.dictionary)
        self.get_logger().info(f'箱の定義: {config_path} ({self.config.dictionary}, '
                               f'登録 {len(self.config.boxes)} 個, 未登録 = {self.config.unknown_markers})')

        self._K = self._D = None
        self._specs = {}            # 箱の id -> BoxSpec (一覧に出したことのあるもの)
        self._last_image = None     # 最後に処理した画像の時刻 [s]
        self._last_wall = 0.0
        self._picking = {}          # つかみに行っている箱の id -> 最後に /pick/status が来た時刻
        self._attached = set()      # ロボットに attach されている箱の id
        self._attached_pending = None
        self._warned = {}

        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        self._pub = self.create_publisher(String, output_topic, 10)
        self._debug = self.create_publisher(Image, '~/debug_image', 1)
        self._get_scene = self.create_client(GetPlanningScene, '/get_planning_scene')
        self.create_subscription(CameraInfo, info_topic, self._on_info, qos_profile_sensor_data)
        self.create_subscription(Image, image_topic, self._on_image, qos_profile_sensor_data)
        self.create_subscription(String, '/pick/status', self._on_pick_status, 10)
        self.create_timer(1.0 / max(0.1, p('publish_rate', 5.0).value), self._publish)
        self.create_timer(0.5, self._refresh_attached)
        self.get_logger().info(f'{image_topic} -> {output_topic} ({self.base_frame} 基準)')

    def _warn(self, key, text, period=5.0):
        now = time.monotonic()
        if now - self._warned.get(key, -1e9) > period:
            self._warned[key] = now
            self.get_logger().warn(text)

    # ---- カメラ ------------------------------------------------------------------
    def _on_info(self, msg: CameraInfo):
        K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        if K[0, 0] <= 0.0:
            self._warn('info', 'camera_info の K が空 (カメラのキャリブレーションがまだ)')
            return
        self._K = K
        self._D = np.zeros(5) if self.rectified or not len(msg.d) else np.array(msg.d, dtype=np.float64)

    def _base_from_camera(self, frame):
        try:
            tf = self._tf.lookup_transform(self.base_frame, frame, Time())
        except TransformException as e:
            self._warn('tf', f'TF {self.base_frame} <- {frame} が無い (カメラとロボットのキャリブレーション'
                             f'結果を静的 TF で出す): {e}')
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        return make_T(matrix_from_quat((q.x, q.y, q.z, q.w)), (t.x, t.y, t.z))

    def _on_image(self, msg: Image):
        wall = time.monotonic()
        if wall - self._last_wall < self.min_period:
            return
        if self._K is None:
            self._warn('noinfo', 'camera_info がまだ届いていない')
            return
        T_base_cam = self._base_from_camera(self.camera_frame or msg.header.frame_id)
        if T_base_cam is None:
            return
        try:
            gray = image_to_gray(msg)
        except ValueError as e:
            self._warn('enc', str(e))
            return
        self._last_wall = wall
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        now = stamp if stamp > 0.0 else wall
        if self._last_image is not None and now < self._last_image - 1.0:
            self.get_logger().warn('画像の時刻が戻ったので追跡をやり直す')
            self.tracker = BoxTracker(self.tracker.alpha, self.tracker.jump_dist, self.tracker.jump_angle,
                                      self.tracker.lost_timeout, self.tracker.min_hits)

        self.tracker.set_frozen(self._frozen_ids(), now)
        detections = self.detector.detect(gray)
        drawn = []
        for marker_id, corners in detections:
            spec = self.config.spec_for(marker_id)
            if spec is None:
                continue
            cands = marker_pose_candidates(corners, spec.marker_size, self._K, self._D)
            pose = box_pose(spec, cands, T_base_cam, self.upright, self.table_z, self.max_tilt)
            if pose is None:
                self._warn(f'tilt{marker_id}', f'マーカー {marker_id} ({spec.id}) が傾きすぎているので無視')
                continue
            self._specs[spec.id] = spec
            self.tracker.update(spec.id, pose[0], pose[1], now)
            drawn.append((spec, corners, pose[0]))
        for key in self.tracker.prune(now):
            self.get_logger().info(f'{key} を見失った')
        self._last_image = now
        if self._debug.get_subscription_count() > 0:
            self._publish_debug(msg, gray, drawn)

    # ---- 把持中の箱は更新を止める ------------------------------------------------
    def _on_pick_status(self, msg: String):
        try:
            st = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        object_id = st.get('object_id')
        if not object_id:
            return
        if st.get('state') in _PICK_ACTIVE:
            self._picking[str(object_id)] = time.monotonic()
        else:                                   # succeeded / failed。まだ持っていれば attach 側で止まり続ける
            self._picking.pop(str(object_id), None)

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
        n = len(self.scene_prefix)
        self._attached = {a.object.id[n:] for a in res.scene.robot_state.attached_collision_objects
                          if a.object.id.startswith(self.scene_prefix)}

    def _frozen_ids(self):
        wall = time.monotonic()
        for key, t in list(self._picking.items()):
            if wall - t > self.pick_timeout:
                del self._picking[key]
        return set(self._picking) | self._attached

    # ---- 出力 --------------------------------------------------------------------
    def _publish(self):
        if self._last_image is None:
            return
        out = objects_message(self._specs, self.tracker.poses(), self.base_frame)
        out['image_stamp'] = self._last_image
        out['observed_ids'] = self.tracker.observed_ids(self._last_image)
        self._pub.publish(String(data=json.dumps(out, ensure_ascii=False)))

    def _publish_debug(self, msg, gray, drawn):
        img = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        frozen = self.tracker.frozen
        for spec, corners, pos in drawn:
            color = (0, 165, 255) if spec.id in frozen else (0, 255, 0)
            pts = corners.astype(np.int32).reshape(-1, 1, 2)
            cv2.polylines(img, [pts], True, color, 2)
            x, y = int(corners[:, 0].min()), int(corners[:, 1].min()) - 8
            text = f'{spec.id} ({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f})' + (' HOLD' if spec.id in frozen else '')
            cv2.putText(img, text, (x, max(12, y)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)
        out = Image()
        out.header = msg.header
        out.height, out.width = img.shape[:2]
        out.encoding = 'bgr8'
        out.step = img.shape[1] * 3
        out.data = img.tobytes()
        self._debug.publish(out)


def main():
    rclpy.init()
    node = ArucoBoxes()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
