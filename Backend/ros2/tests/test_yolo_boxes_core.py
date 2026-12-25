#!/usr/bin/env python3
"""yolo_boxes_core.py の QR コードまわりのテスト。カメラも ROS も YOLO も要らない (合成画像を使う)。

  python3 tests/test_yolo_boxes_core.py     # QR の中身まで読める OpenCV (4.8 以降の pip 版) が要る。
                                            # 古い OpenCV (Ubuntu 22.04 の apt 版) では中身を読めないので飛ばす
YOLO そのものは実画像でしか確かめられないので、ここでは試さない。
"""
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from aruco_boxes_core import make_T, rot_z  # noqa: E402
from color_boxes_core import ReferenceCamera, ReferenceMarker  # noqa: E402
from yolo_boxes_core import QrReader, qr_image  # noqa: E402

W, H = 1280, 720
K = np.array([[900.0, 0.0, W / 2], [0.0, 900.0, H / 2], [0.0, 0.0, 1.0]])


def look_at(eye, target):
    eye, target = np.array(eye, float), np.array(target, float)
    z = (target - eye) / np.linalg.norm(target - eye)
    x = np.cross(z, [0.0, 0.0, 1.0])
    x /= np.linalg.norm(x)
    return make_T(np.column_stack([x, np.cross(z, x), z]), eye)


def render_qr(T_base_cam, text, size, position, yaw):
    """机 (z=0) に置いた QR コード (黒い部分の一辺 size) の画像"""
    tex, ratio = qr_image(text, pixels=480)
    half = size / ratio / 2.0                       # 余白を含めた紙の半分の大きさ
    T = make_T(rot_z(yaw), position)
    corners = [(T @ np.array([x, y, 0.0, 1.0]))[:3] for x, y in ((-half, half), (half, half), (half, -half), (-half, -half))]
    T_cam_base = np.linalg.inv(T_base_cam)
    cam = (T_cam_base[:3, :3] @ np.array(corners).T).T + T_cam_base[:3, 3]
    uv = (K @ cam.T).T
    uv = uv[:, :2] / uv[:, 2:3]
    n = tex.shape[0]
    Hm = cv2.getPerspectiveTransform(np.float32([[0, 0], [n, 0], [n, n], [0, n]]), np.float32(uv))
    img = np.full((H, W), 120, np.uint8)
    warped = cv2.warpPerspective(tex, Hm, (W, H), flags=cv2.INTER_AREA)
    mask = cv2.warpPerspective(np.full_like(tex, 255), Hm, (W, H))
    img[mask > 127] = warped[mask > 127]
    return cv2.cvtColor(cv2.GaussianBlur(img, (3, 3), 0), cv2.COLOR_GRAY2BGR)


def test_qr_reference():
    T_true = look_at((0.40, -0.45, 0.45), (0.32, -0.10, 0.0))
    worst = 0.0
    for yaw in (0.0, 0.5, 2.0, -1.3):      # QR の向きを変えても同じカメラ位置になる (4 隅の順番が合っている)
        img = render_qr(T_true, 'A', 0.12, (0.30, -0.20, 0.0), yaw)
        found = QrReader().read(img)
        assert len(found) == 1, f'QR が {len(found)} 個'
        text, corners = found[0]
        if text == '':
            print('skip  この OpenCV は QR の中身を読めない (QUIRC なし)')
            return
        assert text == 'A', text
        cam = ReferenceCamera(ReferenceMarker(size=0.12, position=(0.30, -0.20, 0.0), yaw=yaw))
        T = cam.update(corners, K)
        worst = max(worst, float(np.linalg.norm(T[:3, 3] - T_true[:3, 3])))
    print(f'    カメラ位置の誤差 最大 {worst*1000:.1f} mm')
    assert worst < 0.02, worst
    print('ok  QR コードからカメラの位置')


if __name__ == '__main__':
    print(f'OpenCV {cv2.__version__}')
    test_qr_reference()
    print('all ok')
