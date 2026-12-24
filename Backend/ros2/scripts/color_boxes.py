#!/usr/bin/env python3
"""環境カメラの画像から赤・緑・青などの色の箱を見つけ、箱の一覧を Unity と同じ JSON で配信する。

箱の見つけ方 (~detector):
  color (既定)  色 (HSV の範囲) だけで見つける (color_boxes_core.py)
  yolo          YOLO-World で箱の候補の枠を出し、枠の中の色で 赤 / 緑 / 青 を決める (yolo_boxes_core.py)。
                リボンや光沢で色の領域が切れる箱、色の付いた別の物がある机に強い。CPU で 1 枚 0.3 秒ほど
どちらも位置は「箱の輪郭を机の面に写して、設定の大きさの箱を当てはめる」方法で求める。
画像に写った QR コードも読み (~read_qr)、映像と ~/status に出す。QR コードはカメラの位置の基準にも使える。

aruco_boxes.py (マーカー) の色版。scene_sync.py / pick_place.py / Web サーバーはそのまま使える
(同時に Unity 側からも /unity/scene/objects を出すと取り合いになるので、どちらか片方だけにする)。

入力:
  ~image_topic        sensor_msgs/Image       (既定 /camera/image_raw。bgr8 / rgb8 / bgra8 / rgba8)
  ~camera_info_topic  sensor_msgs/CameraInfo  (既定 /camera/camera_info)。K が空 (キャリブレーションしていない)
                      なら ~hfov_deg (水平画角) からの概算を使う。位置の精度が要るならキャリブレーションする
  カメラの位置 (link_base <- カメラ) は ~extrinsics で選ぶ:
    auto (既定)       ~hand_eye の YAML (config/hand_eye.yaml) があれば hand_eye、無ければ reference
    hand_eye          Eye-to-Hand キャリブレーションの結果 (hand_eye.py import で作る) を固定で使う。
                      カメラ (光学座標系) は動かない前提。基準マーカーは要らない
    reference (既定)  机の決まった位置に平らに置いた基準マーカー (~reference_*) から求める。
                      ~reference_type:=desk は机に貼った QR コード A・B の 2 枚 (位置は desk_calib.py で実機から
                      測った ~desk_calib の YAML。QR の大きさと向きは画像から逆算する。desk_qr_core.py)。
                      ~reference_type:=auto (既定) は、その YAML に A・B があれば desk、無ければ aruco。
                      ~reference_type:=aruco は ArUco (DICT_4X4_50 の ~reference_id)、
                      qr は QR コード (中身が ~reference_qr_text のもの。空ならどの QR でも)。
                      ~reference_size は黒い部分の一辺、~reference_position は中心 (link_base) [m]、
                      ~reference_yaw_deg はマーカーを正しい向きで見たときの右方向 (link_base の +x から反時計回り)。
                      求めた位置は TF (link_base -> カメラの frame、~camera_root_frame があればそちら) でも出すので
                    RViz でカメラの位置を確かめられる。
                      基準マーカーが隠れても最後の位置を使い続ける (カメラは固定の前提)
    tf                静的 TF で出しておく (aruco_boxes.py と同じ)
  /pick/status, /get_planning_scene  つかみに行っている・つかんでいる箱の更新を止めるのに使う

出力:
  ~output_topic       std_msgs/String (JSON)  (既定 /unity/scene/objects、publish_rate Hz)
      {"frame_id": "link_base", "objects": [{"id", "label", "size", "position", "orientation"}]}
  ~/debug_image       sensor_msgs/Image (bgr8)  検出結果を描いた画像 (購読されているときだけ出す。カメラの位置が
                      まだ分からないときも、その旨を描いて出す)
  ~/debug_mask        sensor_msgs/Image (mono8)  全色の色の領域 (HSV の範囲を合わせるとき用。購読されているときだけ)

  ~/status            std_msgs/String (JSON, 2 Hz)  カメラと検出の状態 (Web の /real ページが読む)。
                      画像が届いているか、基準マーカーが見えているか、カメラの位置、見つけた箱、はじいた領域と理由

箱の定義 (色 -> 箱の id・大きさ・HSV の範囲) は ~config の YAML (既定 config/color_boxes.yaml)。

  python3 color_boxes.py --ros-args -p image_topic:=/camera/image_raw -p table_z:=0.0 \\
      -p reference_position:="[0.30, -0.25, 0.0]"
"""
import json
import math
import os
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from aruco_boxes_core import BoxTracker, MarkerDetector, make_T, matrix_from_quat, objects_message, quat_from_matrix
from color_boxes_core import (ColorBoxDetector, ColorConfig, ReferenceCamera, ReferenceMarker,
                              approx_camera_matrix)
from desk_qr_core import DeskQrCamera, default_calib_path, load_desk_calib, save_qr_layout
from hand_eye import DEFAULT_FILE as HAND_EYE_FILE, load_hand_eye
from yolo_boxes_core import QrReader

_CHANNELS = {'bgr8': 3, 'rgb8': 3, '8uc3': 3, 'bgra8': 4, 'rgba8': 4}
_TO_BGR = {'rgb8': cv2.COLOR_RGB2BGR, 'bgra8': cv2.COLOR_BGRA2BGR, 'rgba8': cv2.COLOR_RGBA2BGR}
_PICK_ACTIVE = ('accepted', 'planning', 'moving', 'grasping', 'lifting', 'placing')
_DRAW = {'red': (0, 0, 255), 'green': (0, 200, 0), 'blue': (255, 80, 0)}


def _label(img, text, org, color):
    """黒い縁取りつきの文字 (明るい背景でも読めるように)。"""
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 1, cv2.LINE_AA)


def image_to_bgr(msg):
    """sensor_msgs/Image -> BGR の numpy 配列 (cv_bridge を使わない)。"""
    enc = msg.encoding.lower()
    ch = _CHANNELS.get(enc)
    if ch is None:
        raise ValueError(f'画像の形式 {msg.encoding} には対応していない (カラー画像が要る)')
    buf = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch]
    img = np.ascontiguousarray(buf).reshape(msg.height, msg.width, ch)
    return cv2.cvtColor(img, _TO_BGR[enc]) if enc in _TO_BGR else img


class ColorBoxes(Node):
    def __init__(self):
        super().__init__('color_boxes')
        p = self.declare_parameter
        here = os.path.dirname(os.path.abspath(__file__))
        config_path = p('config', os.path.join(here, 'config', 'color_boxes.yaml')).value
        image_topic = p('image_topic', '/camera/image_raw').value
        info_topic = p('camera_info_topic', '/camera/camera_info').value
        output_topic = p('output_topic', '/unity/scene/objects').value
        self.base_frame = p('base_frame', 'link_base').value
        self.camera_frame = p('camera_frame', '').value            # 空なら画像の header.frame_id
        self.rectified = p('rectified', False).value               # 歪み補正済みの画像なら true
        self.hfov = p('hfov_deg', 65.0).value                      # camera_info の K が空のときの水平画角
        self.table_z = float(p('table_z', 0.0).value)              # 机の上面の高さ [m] (link_base)
        self.method = p('detector', 'color').value                 # color / yolo
        if self.method not in ('color', 'yolo'):
            raise ValueError('detector は color か yolo')
        self.min_period = 1.0 / max(0.1, p('max_rate', 10.0 if self.method == 'color' else 4.0).value)
        yolo_model = p('yolo_model', '').value                     # 空なら yolo_boxes_core.DEFAULT_MODEL
        yolo_prompts = p('yolo_prompts', '').value                 # カンマ区切り。空なら DEFAULT_PROMPTS
        yolo_conf = float(p('yolo_conf', 0.02).value)
        yolo_imgsz = int(p('yolo_imgsz', 1280).value)
        self.read_qr = p('read_qr', True).value                    # 画像の QR コードを読む
        self.scene_prefix = p('scene_prefix', 'unity/').value
        self.pick_timeout = p('pick_timeout', 120.0).value
        self.extrinsics = p('extrinsics', 'auto').value            # auto / hand_eye / reference / tf
        if self.extrinsics not in ('auto', 'hand_eye', 'reference', 'tf'):
            raise ValueError('extrinsics は auto / hand_eye / reference / tf')
        self.hand_eye_path = p('hand_eye', HAND_EYE_FILE).value
        self.T_hand_eye = None
        if self.extrinsics in ('auto', 'hand_eye'):
            try:
                self.T_hand_eye, he = load_hand_eye(self.hand_eye_path)
                self.extrinsics = 'hand_eye'
                c, f = self.T_hand_eye[:3, 3], self.T_hand_eye[:3, 2]
                self.get_logger().info(
                    f'カメラの位置は Eye-to-Hand キャリブレーション ({self.hand_eye_path}) を使う: '
                    f'({c[0]:.3f}, {c[1]:.3f}, {c[2]:.3f}) m、光軸 ({f[0]:.2f}, {f[1]:.2f}, {f[2]:.2f})、'
                    f'marker_offset {[round(v * 1000, 1) for v in he.get("marker_offset") or [0, 0, 0]]} mm')
            except (OSError, ValueError, KeyError, TypeError) as e:
                if self.extrinsics == 'hand_eye':
                    raise
                self.extrinsics = 'reference'
                if not isinstance(e, FileNotFoundError):
                    self.get_logger().warn(f'{self.hand_eye_path} を読めないので基準マーカーを使う: {e}')
        ref_pos = [float(v) for v in p('reference_position', [0.30, -0.25, 0.0]).value]
        self.reference_type = p('reference_type', 'auto').value    # auto / desk / aruco / qr
        if self.reference_type not in ('auto', 'desk', 'aruco', 'qr'):
            raise ValueError('reference_type は auto / desk / aruco / qr')
        self.desk_calib_path = p('desk_calib', default_calib_path()).value
        self.desk = None
        if self.reference_type in ('auto', 'desk'):
            if self.extrinsics == 'reference':
                try:
                    self.desk = DeskQrCamera(load_desk_calib(self.desk_calib_path))
                except (OSError, ValueError, KeyError, TypeError) as e:
                    if self.reference_type == 'desk':
                        raise
                    self.get_logger().info(f'机の QR の測定値が無いので ArUco の基準マーカーを使う ({e})')
            self.reference_type = 'desk' if self.desk is not None else 'aruco'
            if self.desk is not None:
                self.table_z = self.desk.table_z
        self.reference_qr_text = p('reference_qr_text', '').value  # 基準にする QR コードの中身 (空ならどれでも)
        self.reference = ReferenceMarker(id=int(p('reference_id', 49).value),
                                         size=float(p('reference_size', 0.08).value),
                                         position=tuple(ref_pos),
                                         yaw=math.radians(float(p('reference_yaw_deg', 0.0).value)))
        self.publish_tf = p('publish_camera_tf', True).value
        # カメラのドライバーが「本体 -> 光学座標系」の TF を出している場合 (RealSense の camera_link など) は、
        # その本体の frame を書く。link_base -> 本体 を出す (光学座標系に親が 2 つできないように)
        self.camera_root_frame = p('camera_root_frame', '').value
        self.tracker = BoxTracker(alpha=p('smoothing', 0.3).value,
                                  jump_dist=p('jump_distance', 0.03).value,
                                  jump_angle=math.radians(p('jump_angle_deg', 20.0).value),
                                  lost_timeout=p('lost_timeout', 2.0).value,
                                  min_hits=p('min_hits', 3).value)

        self.config = ColorConfig.load(config_path)
        if self.method == 'yolo':
            from yolo_boxes_core import DEFAULT_MODEL, DEFAULT_PROMPTS, YoloBoxDetector
            prompts = [t.strip() for t in yolo_prompts.split(',') if t.strip()] or list(DEFAULT_PROMPTS)
            self.get_logger().info(f'YOLO を読み込む: {yolo_model or DEFAULT_MODEL} (言葉: {", ".join(prompts)})')
            self.detector = YoloBoxDetector(self.config, model=yolo_model or DEFAULT_MODEL, prompts=prompts,
                                            conf=yolo_conf, imgsz=yolo_imgsz)
        else:
            self.detector = ColorBoxDetector(self.config)
        self.qr_reader = QrReader() if (self.read_qr or self.reference_type in ('qr', 'desk')) else None
        self.get_logger().info(f'箱の見つけ方: {self.method}。箱の定義: {config_path} ('
                               + ', '.join(f'{c.name}={c.box.id}' for c in self.config.colors) + ')')
        self.ref_cam = None
        self.ref_detector = None
        if self.desk is not None:
            self.ref_cam = self.desk
            d = self.desk
            self.get_logger().info(
                f'カメラの位置は机の QR A・B から求める ({self.desk_calib_path})。A = {d.pos["A"]}, B = {d.pos["B"]} [m], '
                f'机の高さ {d.table_z} m。' + ('QR の大きさと向きは保存済み' if d.ready else
                                             'QR の大きさと向きは、A と B が両方写った画像から逆算する'))
        elif self.extrinsics == 'reference':
            self.ref_cam = ReferenceCamera(self.reference)
            self.ref_detector = MarkerDetector('DICT_4X4_50') if self.reference_type == 'aruco' else None
            r = self.reference
            self.get_logger().info(f'カメラの位置は基準マーカー ({self._reference_name()}, {r.size*100:.1f} cm) から求める。'
                                   f'置き場所 {r.position} [m], 向き {math.degrees(r.yaw):.1f}°')

        self._K = self._D = None
        self._info_ok = False
        self._specs = {}
        self._last_image = None
        self._last_wall = 0.0
        self._picking = {}
        self._attached = set()
        self._attached_pending = None
        self._warned = {}
        self._image_topic = image_topic
        self._ref_corners = None      # 最後の画像での基準マーカーの 4 隅 (写っていなければ None)
        self._ref_seen = None         # 基準マーカーが最後に見えた時刻 (monotonic)
        self._T_base_cam = None
        self._qrs = []                # 最後の画像で読めた QR コード [(中身, 4 隅)]
        self._dets2d = []             # YOLO の候補 (detect2d の結果)
        self._stats = {'wall': None, 'fps': 0.0, 'width': 0, 'height': 0, 'encoding': '', 'found': [], 'rejected': []}

        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        self._tf_pub = TransformBroadcaster(self)
        self._pub = self.create_publisher(String, output_topic, 10)
        self._debug = self.create_publisher(Image, '~/debug_image', 1)
        self._debug_mask = self.create_publisher(Image, '~/debug_mask', 1)
        self._status = self.create_publisher(String, '~/status', 1)
        self._get_scene = self.create_client(GetPlanningScene, '/get_planning_scene')
        self.create_subscription(CameraInfo, info_topic, self._on_info, qos_profile_sensor_data)
        self.create_subscription(Image, image_topic, self._on_image, qos_profile_sensor_data)
        self.create_subscription(String, '/pick/status', self._on_pick_status, 10)
        self.create_timer(1.0 / max(0.1, p('publish_rate', 5.0).value), self._publish)
        self.create_timer(0.5, self._refresh_attached)
        self.create_timer(0.5, self._publish_status)
        self.get_logger().info(f'{image_topic} -> {output_topic} ({self.base_frame} 基準)')

    def _reference_name(self):
        if self.reference_type == 'desk':
            return 'QR A / B'
        if self.reference_type == 'qr':
            return f'QR "{self.reference_qr_text}"' if self.reference_qr_text else 'QR'
        return f'ArUco ID {self.reference.id}'

    def _warn(self, key, text, period=5.0):
        now = time.monotonic()
        if now - self._warned.get(key, -1e9) > period:
            self._warned[key] = now
            self.get_logger().warn(text)

    # ---- カメラ ------------------------------------------------------------------
    def _on_info(self, msg: CameraInfo):
        K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        if K[0, 0] <= 0.0:
            self._info_ok = False
            return
        self._info_ok = True
        self._K = K
        self._D = np.zeros(5) if self.rectified or not len(msg.d) else np.array(msg.d, dtype=np.float64)

    def _intrinsics(self, width, height):
        if self._info_ok:
            return self._K, self._D
        self._warn('noinfo', f'camera_info が無いか K が空なので、水平画角 {self.hfov}° からの概算で計算する '
                             '(位置が数 cm ずれることがある。カメラのキャリブレーションを推奨)', 30.0)
        return approx_camera_matrix(width, height, self.hfov), np.zeros(5)

    def _camera_pose(self, bgr, frame, K, D, stamp):
        if self.extrinsics == 'hand_eye':
            if self.publish_tf:
                self._send_camera_tf(self.T_hand_eye, frame, stamp)
            return self.T_hand_eye
        if self.extrinsics == 'tf':
            try:
                tf = self._tf.lookup_transform(self.base_frame, frame, Time())
            except TransformException as e:
                self._warn('tf', f'TF {self.base_frame} <- {frame} が無い (カメラの位置を静的 TF で出す): {e}')
                return None
            t, q = tf.transform.translation, tf.transform.rotation
            return make_T(matrix_from_quat((q.x, q.y, q.z, q.w)), (t.x, t.y, t.z))
        if self.desk is not None:
            return self._desk_pose(K, D, frame, stamp)
        if self.reference_type == 'qr':
            # 中身が読めた QR だけ使う (読めないときは 4 隅の順番が当てにならない)
            corners = next((c for text, c in self._qrs
                            if text and (not self.reference_qr_text or text == self.reference_qr_text)), None)
        else:
            gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            corners = next((c for mid, c in self.ref_detector.detect(gray) if mid == self.reference.id), None)
        self._ref_corners = corners
        if corners is not None:
            self._ref_seen = time.monotonic()
            first = self.ref_cam.T_base_cam is None
            T = self.ref_cam.update(corners, K, D)
            if first and T is not None:
                p = T[:3, 3]
                self.get_logger().info(f'基準マーカーからカメラの位置を求めた: ({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f}) m')
        elif self.ref_cam.T_base_cam is None:
            self._warn('noref', f'基準マーカー ({self._reference_name()}) が写っていないので、カメラの位置が分からない')
        T = self.ref_cam.T_base_cam
        if T is not None and self.publish_tf:
            self._send_camera_tf(T, frame, stamp)
        return T

    def _desk_pose(self, K, D, frame, stamp):
        d = self.desk
        first = d.T_base_cam is None
        T = d.update(self._qrs, K, D)
        self._ref_corners = None
        if d.visible:
            self._ref_seen = time.monotonic()
        if d.new_layout:
            d.new_layout = False
            text = ', '.join(f'{n}: 一辺 {s * 1000:.1f} mm, 向き {math.degrees(y):.1f}°' for n, (s, y) in sorted(d.layout.items()))
            self.get_logger().info(f'QR の大きさと向きを画像から逆算した ({text})')
            try:
                save_qr_layout(self.desk_calib_path, d.layout)
            except OSError as e:
                self.get_logger().warn(f'{self.desk_calib_path} に保存できない: {e}')
        if T is None:
            self._warn('noref', 'QR A・B がまだ読めていないので、カメラの位置が分からない' if d.ready else
                       'QR の A と B が両方写るようにする (大きさと向きを逆算するため。腕で隠れていないか)')
        elif first:
            p = T[:3, 3]
            self.get_logger().info(f'机の QR からカメラの位置を求めた: ({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f}) m '
                                   f'(再投影誤差 {d.error_px:.1f} px)')
        if T is not None and self.publish_tf:
            self._send_camera_tf(T, frame, stamp)
        return T

    def _send_camera_tf(self, T_base_cam, frame, stamp):
        child, T = frame, T_base_cam
        if self.camera_root_frame:
            try:
                tf = self._tf.lookup_transform(self.camera_root_frame, frame, Time())
            except TransformException as e:
                self._warn('roottf', f'TF {self.camera_root_frame} <- {frame} がまだ無い: {e}')
                return
            t, q = tf.transform.translation, tf.transform.rotation
            T_root_cam = make_T(matrix_from_quat((q.x, q.y, q.z, q.w)), (t.x, t.y, t.z))
            child, T = self.camera_root_frame, T_base_cam @ np.linalg.inv(T_root_cam)
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = self.base_frame
        tf.child_frame_id = child
        tr, rot = tf.transform.translation, tf.transform.rotation
        tr.x, tr.y, tr.z = (float(v) for v in T[:3, 3])
        rot.x, rot.y, rot.z, rot.w = (float(v) for v in quat_from_matrix(T[:3, :3]))
        self._tf_pub.sendTransform(tf)

    def _on_image(self, msg: Image):
        wall = time.monotonic()
        if wall - self._last_wall < self.min_period:
            return
        try:
            bgr = image_to_bgr(msg)
        except ValueError as e:
            self._warn('enc', str(e))
            return
        self._last_wall = wall
        K, D = self._intrinsics(msg.width, msg.height)
        frame = self.camera_frame or msg.header.frame_id or 'camera_optical_frame'
        self._qrs = self.qr_reader.read(bgr) if self.qr_reader is not None else []
        T_base_cam = self._camera_pose(bgr, frame, K, D, msg.header.stamp)
        # YOLO は、カメラの位置が分からなくても枠だけは出す (映像で認識を確かめられるように)
        self._dets2d = (self.detector.detect2d(bgr, [c.mean(axis=0) for _, c in self._qrs])
                        if self.method == 'yolo' else [])
        st = self._stats
        if st['wall'] is not None and wall > st['wall']:
            st['fps'] += 0.2 * (1.0 / (wall - st['wall']) - st['fps'])
        st.update(wall=wall, width=msg.width, height=msg.height, encoding=msg.encoding, found=[], rejected=[])
        self._T_base_cam = T_base_cam
        self._K_now = K
        if T_base_cam is None:
            self._publish_views(msg, bgr, [], [])
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        now = stamp if stamp > 0.0 else wall
        if self._last_image is not None and now < self._last_image - 1.0:
            self.get_logger().warn('画像の時刻が戻ったので追跡をやり直す')
            self.tracker = BoxTracker(self.tracker.alpha, self.tracker.jump_dist, self.tracker.jump_angle,
                                      self.tracker.lost_timeout, self.tracker.min_hits)

        self.tracker.set_frozen(self._frozen_ids(), now)
        if self.method == 'yolo':
            found, rejected = self.detector.detect(bgr, K, D, T_base_cam, self.table_z, self._dets2d)
        else:
            found, rejected = self.detector.detect(bgr, K, D, T_base_cam, self.table_z)
        for key, spec, pos, quat, _ in found:
            self._specs[key] = spec
            self.tracker.update(key, pos, quat, now)
        for key in self.tracker.prune(now):
            self.get_logger().info(f'{key} を見失った')
        self._last_image = now
        st['found'] = [key for key, *_ in found]
        st['rejected'] = [{'color': name, 'reason': reason} for name, reason, _ in rejected]
        self._publish_views(msg, bgr, found, rejected)

    def _publish_views(self, msg, bgr, found, rejected):
        if self._debug.get_subscription_count() > 0:
            self._publish_debug(msg, bgr, found, rejected)
        if self._debug_mask.get_subscription_count() > 0:
            mask = np.zeros(bgr.shape[:2], np.uint8)
            for c in self.config.colors:
                mask |= self.detector.mask(bgr, c)
            out = Image(header=msg.header, height=mask.shape[0], width=mask.shape[1], encoding='mono8',
                        step=mask.shape[1], data=mask.tobytes())
            self._debug_mask.publish(out)

    # ---- 把持中の箱は更新を止める (aruco_boxes.py と同じ) --------------------------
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
        else:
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
        if self._T_base_cam is not None:
            out['camera_to_base'] = self._T_base_cam[:3, :4].tolist()
        out['yaw_measured'] = self.config.fixed_yaw is None
        out['observed_ids'] = self.tracker.observed_ids(self._last_image)
        self._pub.publish(String(data=json.dumps(out, ensure_ascii=False)))

    def _publish_status(self):
        wall = time.monotonic()
        st = self._stats
        age = None if st['wall'] is None else wall - st['wall']
        alive = age is not None and age < 2.0
        T = self._T_base_cam if alive else None
        poses = self.tracker.poses()
        out = {
            'node': self.get_name(), 'method': self.method,
            'image': {'topic': self._image_topic, 'age': None if age is None else round(age, 2), 'alive': alive,
                      'width': st['width'], 'height': st['height'], 'encoding': st['encoding'],
                      'fps': round(st['fps'], 1) if alive else 0.0},
            'intrinsics': 'camera_info' if self._info_ok else f'hfov {self.hfov:g}°',
            'extrinsics': self.extrinsics,
            'reference': None if self.extrinsics != 'reference' else {
                'type': self.reference_type, 'name': self._reference_name(),
                'id': self.reference.id, 'size': self.reference.size, 'position': list(self.reference.position),
                'yaw_deg': round(math.degrees(self.reference.yaw), 1),
                'visible': alive and (self._ref_corners is not None or bool(self.desk and self.desk.visible)),
                'age': None if self._ref_seen is None else round(wall - self._ref_seen, 1),
                'markers': self._desk_markers(alive)},
            'camera': None if T is None else {'position': [round(float(v), 4) for v in T[:3, 3]],
                                              'forward': [round(float(v), 4) for v in T[:3, 2]]},
            'table_z': self.table_z,
            'colors': [{'name': c.name, 'id': c.box.id, 'label': c.box.label, 'size': list(c.box.size)}
                       for c in self.config.colors],
            'found': st['found'] if alive else [],
            'rejected': st['rejected'] if alive else [],
            'tracked': sorted(poses),
            'qr_codes': [{'text': text, 'center': [round(float(v)) for v in c.mean(axis=0)]}
                         for text, c in self._qrs] if alive else [],
            'candidates': [{'prompt': d['prompt'], 'conf': round(d['conf'], 3),
                            'color': d['color'].name if d['color'] else None}
                           for d in self._dets2d] if alive else [],
            'frozen': sorted(self.tracker.frozen),
        }
        self._status.publish(String(data=json.dumps(out, ensure_ascii=False)))

    def _desk_markers(self, alive):
        """机の QR A・B の一覧 (Web の上から見た図用)。desk でなければ None。"""
        d = self.desk
        if d is None:
            return None
        return [{'name': f'QR {n}', 'position': [d.pos[n][0], d.pos[n][1], d.table_z],
                 'size': round(d.layout[n][0], 4) if n in d.layout else None,
                 'yaw_deg': round(math.degrees(d.layout[n][1]), 1) if n in d.layout else None,
                 'visible': alive and n in d.visible} for n in ('A', 'B')]

    def _draw_robot_check(self, img):
        """ロボットの TCP (link_tcp, 指先) とフランジ (link_eef) を、いまのカメラの位置で画像に写して描く。
        印が実物の指先・フランジに重なっていれば、カメラの位置 (キャリブレーション) は合っている"""
        T_cam_base = np.linalg.inv(self._T_base_cam)
        for link, color, r in (('link_tcp', (0, 255, 255), 9), ('link_eef', (0, 165, 255), 14)):
            try:
                t = self._tf.lookup_transform(self.base_frame, link, Time()).transform.translation
            except TransformException:
                continue
            p = T_cam_base[:3, :3] @ np.array([t.x, t.y, t.z]) + T_cam_base[:3, 3]
            if p[2] <= 0.05:
                continue
            uv = self._K_now @ p
            u, v = int(round(uv[0] / uv[2])), int(round(uv[1] / uv[2]))
            if not (0 <= u < img.shape[1] and 0 <= v < img.shape[0]):
                continue
            cv2.circle(img, (u, v), r, (0, 0, 0), 4)
            cv2.circle(img, (u, v), r, color, 2)
            _label(img, 'TCP' if link == 'link_tcp' else 'flange', (u + r + 4, v + 5), color)

    def _publish_debug(self, msg, bgr, found, rejected):
        img = bgr.copy()
        frozen = self.tracker.frozen
        for name, reason, pts in rejected:
            cv2.polylines(img, [pts.astype(np.int32).reshape(-1, 1, 2)], True, (128, 128, 128), 1)
            x, y = int(pts[:, 0].min()), int(pts[:, 1].max()) + 14
            # 理由 (日本語) は cv2.putText で描けないので ~/status に出す
            cv2.putText(img, f'{name}: rejected', (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (128, 128, 128), 1,
                        cv2.LINE_AA)
        if self._ref_corners is not None:
            pts = self._ref_corners.astype(np.int32).reshape(-1, 1, 2)
            cv2.polylines(img, [pts], True, (255, 255, 0), 2)
            x, y = int(self._ref_corners[:, 0].min()), int(self._ref_corners[:, 1].min()) - 8
            _label(img, 'reference', (x, max(14, y)), (255, 255, 0))
        for text, c in self._qrs:
            cv2.polylines(img, [c.astype(np.int32).reshape(-1, 1, 2)], True, (255, 0, 255), 2)
            shown = text.encode('ascii', 'replace').decode()[:24] if text else '(unreadable)'
            _label(img, f'QR: {shown}', (int(c[:, 0].min()), int(c[:, 1].max()) + 18), (255, 0, 255))
        if self._T_base_cam is not None:
            self._draw_robot_check(img)
        if self._T_base_cam is None:
            for d in self._dets2d:      # カメラの位置が分からない間は、YOLO の候補と色だけ描く
                x1, y1, x2, y2 = d['bbox']
                if d['color'] is None:
                    continue
                color = _DRAW.get(d['color'].name, (255, 255, 255))
                cv2.rectangle(img, (x1, y1), (x2, y2), color, 2)
                _label(img, f"{d['color'].name} {d['conf']:.2f}", (x1, max(14, y1 - 6)), color)
        if self._T_base_cam is None:
            ref = (f'QR "{self.reference_qr_text}"' if self.reference_type == 'qr' else f'ArUco ID {self.reference.id}')
            what = ('QR A and B must both be visible once' if self.desk is not None
                    else f'reference marker ({ref}) not visible' if self.extrinsics == 'reference'
                    else f'no TF {self.base_frame} <- camera')
            for color, thick in (((0, 0, 0), 4), ((0, 200, 255), 2)):
                cv2.putText(img, f'CAMERA POSE UNKNOWN: {what}', (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color,
                            thick, cv2.LINE_AA)
        names = {c.box.id: c.name for c in self.config.colors}
        for key, spec, pos, _, pts in found:
            base_id = key if key in names else key.rsplit('_', 1)[0]      # 2 個目以降は box_red_2 など
            color = (0, 165, 255) if key in frozen else _DRAW.get(names.get(base_id), (255, 255, 255))
            cv2.polylines(img, [pts.astype(np.int32).reshape(-1, 1, 2)], True, color, 2)
            x, y = int(pts[:, 0].min()), int(pts[:, 1].min()) - 8
            text = f'{key} ({pos[0]:.3f}, {pos[1]:.3f})' + (' HOLD' if key in frozen else '')
            _label(img, text, (x, max(14, y)), color)
        out = Image(header=msg.header, height=img.shape[0], width=img.shape[1], encoding='bgr8',
                    step=img.shape[1] * 3, data=img.tobytes())
        self._debug.publish(out)


def main():
    rclpy.init()
    node = ColorBoxes()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
