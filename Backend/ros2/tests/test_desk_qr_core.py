#!/usr/bin/env python3
"""desk_qr_core のテスト (ROS 不要)。机の QR A・B を仮想カメラで写し、カメラの位置を求め直せるか確かめる。"""
import math
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from aruco_boxes_core import make_T                                     # noqa: E402
from desk_qr_core import DeskQrCamera, estimate_layout, qr_corners_on_desk   # noqa: E402

K = np.array([[920.0, 0.0, 640.0], [0.0, 920.0, 360.0], [0.0, 0.0, 1.0]])
A, B = (0.11, 0.226), (0.11, 0.458)
LAYOUT = {'A': (0.092, math.radians(88.0)), 'B': (0.085, math.radians(95.0))}


def look_at(eye, target):
    z = np.asarray(target, float) - np.asarray(eye, float)
    z /= np.linalg.norm(z)
    x = np.cross(z, [0.0, 0.0, 1.0])
    x /= np.linalg.norm(x)
    return make_T(np.column_stack([x, np.cross(z, x), z]), eye)


def project(T_base_cam, pts):
    p = (np.linalg.inv(T_base_cam) @ np.column_stack([pts, np.ones(len(pts))]).T).T[:, :3]
    uv = (K @ p.T).T
    return uv[:, :2] / uv[:, 2:]


def corners(T, name, noise=0.0, rng=None):
    uv = project(T, qr_corners_on_desk({'A': A, 'B': B}[name], *LAYOUT[name], 0.0))
    return uv + (rng.normal(0.0, noise, uv.shape) if noise else 0.0)


def test_layout():
    T = look_at((0.08, 0.48, 0.76), (0.30, 0.20, 0.0))
    layout, _ = estimate_layout(corners(T, 'A'), corners(T, 'B'), A, B, K)
    for n in 'AB':
        assert abs(layout[n][0] - LAYOUT[n][0]) < 5e-4, (n, layout[n])
        assert abs(layout[n][1] - LAYOUT[n][1]) < math.radians(0.3), (n, layout[n])


def test_camera():
    rng = np.random.default_rng(1)
    T = look_at((0.08, 0.48, 0.76), (0.30, 0.20, 0.0))
    cam = DeskQrCamera({'A': A, 'B': B, 'table_z': 0.0, 'qr': {}})
    out = None
    for _ in range(30):
        out = cam.update([('A', corners(T, 'A', 0.3, rng)), ('B', corners(T, 'B', 0.3, rng)), ('x', corners(T, 'A'))], K)
    assert cam.ready and out is not None
    assert np.linalg.norm(out[:3, 3] - T[:3, 3]) < 0.015, out[:3, 3]
    # 机の上の点 (箱のあたり) がどれだけずれるか
    p = np.array([[0.45, 0.0, 0.0], [0.45, -0.23, 0.0]])
    uv = project(T, p)
    ray = (out[:3, :3] @ np.linalg.inv(K) @ np.column_stack([uv, np.ones(2)]).T).T
    hit = out[:3, 3] - ray * (out[2, 3] / ray[:, 2:])
    assert np.abs(hit - p).max() < 0.006, hit
    # 片方が隠れても続けられる。両方隠れたら最後の値
    for _ in range(10):
        one = cam.update([('A', corners(T, 'A', 0.3, rng))], K)
    assert np.linalg.norm(one[:3, 3] - T[:3, 3]) < 0.03, one[:3, 3]
    assert cam.update([], K) is one and cam.visible == []


def test_needs_both_first():
    T = look_at((0.08, 0.48, 0.76), (0.30, 0.20, 0.0))
    cam = DeskQrCamera({'A': A, 'B': B, 'table_z': 0.0, 'qr': {}})
    assert cam.update([('A', corners(T, 'A'))], K) is None and not cam.ready
    cam = DeskQrCamera({'A': A, 'B': B, 'table_z': 0.0, 'qr': LAYOUT})      # 配置が保存済みなら 1 枚でよい
    out = cam.update([('B', corners(T, 'B'))], K)
    assert out is not None and np.linalg.norm(out[:3, 3] - T[:3, 3]) < 1e-3


if __name__ == '__main__':
    for name, fn in sorted(globals().items()):
        if name.startswith('test_'):
            fn()
            print('ok', name)
    print('all ok')
