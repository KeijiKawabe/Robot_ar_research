#!/usr/bin/env python3
"""color_boxes_core.py のテスト。カメラも ROS も要らない (直方体を描いた合成画像を使う)。

  python3 tests/test_color_boxes_core.py        # numpy と OpenCV (aruco 入り) と PyYAML があればよい
"""
import math
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from aruco_boxes_core import MarkerDetector, make_T, rot_z  # noqa: E402
from color_boxes_core import (ColorBoxDetector, ColorConfig, ReferenceCamera, ReferenceMarker,  # noqa: E402
                              fit_box_on_plane)
from make_aruco_markers import marker_image  # noqa: E402

W, H = 1280, 720
K = np.array([[900.0, 0.0, W / 2], [0.0, 900.0, H / 2], [0.0, 0.0, 1.0]])
HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, '..', 'scripts', 'config', 'color_boxes.yaml')


def look_at(eye, target):
    eye, target = np.array(eye, float), np.array(target, float)
    z = (target - eye) / np.linalg.norm(target - eye)
    x = np.cross(z, [0.0, 0.0, 1.0])
    x /= np.linalg.norm(x)
    return make_T(np.column_stack([x, np.cross(z, x), z]), eye)


def project(T_cam_base, pts):
    cam = (T_cam_base[:3, :3] @ np.asarray(pts, float).T).T + T_cam_base[:3, 3]
    uv = (K @ cam.T).T
    return uv[:, :2] / uv[:, 2:3]


def render(T_base_cam, boxes, ref=None, seed=0):
    """boxes: [(BGR, size, 中心 xy, yaw)] を机 (z=0) に置いた画像。ref: 基準マーカー (ReferenceMarker)"""
    rng = np.random.default_rng(seed)
    img = np.clip(rng.normal(120, 6, (H, W, 3)), 0, 255).astype(np.uint8)     # 灰色の机 (少しざらつき)
    T_cam_base = np.linalg.inv(T_base_cam)
    eye = T_base_cam[:3, 3]
    if ref is not None:
        px, border = 240, 40
        tex = np.full((px + 2 * border,) * 2, 255, np.uint8)
        tex[border:-border, border:-border] = marker_image(MarkerDetector('DICT_4X4_50').dictionary, ref.id, px)
        half = ref.size * (px + 2 * border) / px / 2.0
        T = ref.T_base_marker()
        corners = [(T @ np.array([x, y, 0.0, 1.0]))[:3] for x, y in ((-half, half), (half, half),
                                                                      (half, -half), (-half, -half))]
        uv = project(T_cam_base, corners)
        n = tex.shape[0]
        Hm = cv2.getPerspectiveTransform(np.float32([[0, 0], [n, 0], [n, n], [0, n]]), np.float32(uv))
        warped = cv2.warpPerspective(cv2.cvtColor(tex, cv2.COLOR_GRAY2BGR), Hm, (W, H), flags=cv2.INTER_AREA)
        mask = cv2.warpPerspective(np.full(tex.shape, 255, np.uint8), Hm, (W, H))
        img[mask > 127] = warped[mask > 127]
    # 遠い箱から描く
    for color, size, cxy, yaw in sorted(boxes, key=lambda b: -np.linalg.norm(np.r_[b[2], 0.0] - eye)):
        sx, sy, sz = size
        R = rot_z(yaw)
        c = np.array([cxy[0], cxy[1], sz / 2.0])
        corner = lambda dx, dy, dz: c + R @ np.array([dx * sx / 2, dy * sy / 2, dz * sz / 2])  # noqa: E731
        faces = [((0, 0, 1), [(-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1)], 1.0)]
        for nx, ny in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            if nx:
                quad = [(nx, -1, -1), (nx, 1, -1), (nx, 1, 1), (nx, -1, 1)]
            else:
                quad = [(-1, ny, -1), (1, ny, -1), (1, ny, 1), (-1, ny, 1)]
            faces.append(((nx, ny, 0), quad, 0.6))
        for normal, quad, shade in faces:
            n_base = R @ np.array(normal, float)
            center = c + R @ (np.array(normal, float) * np.array([sx, sy, sz]) / 2)
            if np.dot(n_base, eye - center) <= 0.0:
                continue
            uv = project(T_cam_base, [corner(*q) for q in quad])
            cv2.fillConvexPoly(img, np.round(uv * 16).astype(np.int32), tuple(int(v * shade) for v in color),
                               cv2.LINE_AA, shift=4)
    return cv2.GaussianBlur(img, (3, 3), 0)


def angle_diff_pi(a, b):
    """180° 回しても同じ向きとみなした角度の差"""
    return abs((a - b + math.pi / 2) % math.pi - math.pi / 2)


def test_fit_box_on_plane():
    # 真上から見た 6 x 4 cm の長方形 (側面のはみ出し無し)
    yaw = 0.4
    R = rot_z(yaw)[:2, :2]
    pts = np.array([R @ np.array([x, y]) for x, y in ((-0.03, -0.02), (0.03, -0.02), (0.03, 0.02), (-0.03, 0.02))])
    pts += [0.4, 0.1]
    center, fy, _ = fit_box_on_plane(pts, (0.06, 0.04), np.array([0.4, 0.1]))
    assert np.linalg.norm(center - [0.4, 0.1]) < 1e-6 and angle_diff_pi(fy, yaw) < 1e-6, (center, fy)
    # カメラ側 (-x) に 2 cm はみ出した領域 -> はみ出していない側に合わせる
    pts2 = np.array([[0.37, 0.08], [0.43, 0.08], [0.43, 0.12], [0.35, 0.12], [0.35, 0.08]])
    center, fy, _ = fit_box_on_plane(pts2, (0.06, 0.04), np.array([-0.2, 0.1]))
    assert np.linalg.norm(center - [0.40, 0.10]) < 1e-6, center
    print('ok  長方形の当てはめ')


def test_detect_boxes():
    cfg = ColorConfig.load(CONFIG)
    cfg.fixed_yaw = None      # ここでは向きも画像から求める
    by_name = {c.name: c for c in cfg.colors}
    assert set(by_name) >= {'red', 'green', 'blue'}
    T_base_cam = look_at((0.40, -0.60, 0.60), (0.40, 0.0, 0.0))
    truth = {
        'red': ((40, 40, 210), (0.35, -0.10), 0.3),
        'green': ((60, 180, 50), (0.50, 0.08), -1.0),
        'blue': ((200, 80, 30), (0.28, 0.15), 1.4),
    }
    boxes = [(bgr, by_name[n].box.size, xy, yaw) for n, (bgr, xy, yaw) in truth.items()]
    img = render(T_base_cam, boxes)
    found, rejected = ColorBoxDetector(cfg).detect(img, K, None, T_base_cam, 0.0)
    got = {key: (pos, quat) for key, _, pos, quat, _ in found}
    want = {by_name[n].box.id: v for n, v in truth.items()}
    assert set(got) == set(want), f'見つかった箱: {sorted(got)} / はじいた: {[r[:2] for r in rejected]}'
    for key, (_, xy, yaw) in want.items():
        pos, quat = got[key]
        size = next(c.box.size for c in cfg.colors if c.box.id == key)
        err = np.linalg.norm(pos[:2] - xy)
        yaw_err = angle_diff_pi(2.0 * math.atan2(quat[2], quat[3]), yaw)
        if abs(size[0] - size[1]) < 1e-6:     # 正方形の箱は 90° 回しても同じ
            yaw_err = min(yaw_err, angle_diff_pi(2.0 * math.atan2(quat[2], quat[3]) + math.pi / 2, yaw))
        print(f'    {key}: 位置の誤差 {err*1000:.1f} mm, 向きの誤差 {math.degrees(yaw_err):.1f}°')
        assert err < 0.006, f'{key}: 位置の誤差 {err*1000:.1f} mm'
        assert yaw_err < math.radians(4.0), f'{key}: 向きの誤差 {math.degrees(yaw_err):.1f}°'
        assert abs(pos[2] - size[2] / 2.0) < 1e-9
    print('ok  合成画像から赤・緑・青の箱の位置と向き')


def test_random_poses():
    cfg = ColorConfig.load(CONFIG)
    cfg.fixed_yaw = None      # ここでは向きも画像から求める
    by_name = {c.name: c for c in cfg.colors}
    det = ColorBoxDetector(cfg)
    rng = np.random.default_rng(1)
    worst_pos = worst_yaw = 0.0
    for i in range(12):
        eye = (rng.uniform(0.2, 0.6), rng.uniform(-0.75, -0.45), rng.uniform(0.4, 0.8))
        T_base_cam = look_at(eye, (0.40, 0.0, 0.0))
        xy = np.array([rng.uniform(0.28, 0.52), rng.uniform(-0.12, 0.15)])
        yaw = rng.uniform(-math.pi, math.pi)
        spec = by_name['red'].box
        img = render(T_base_cam, [((40, 40, 210), spec.size, xy, yaw)], seed=i)
        found, rejected = det.detect(img, K, None, T_base_cam, 0.0)
        assert len(found) == 1, (i, rejected)
        pos, quat = found[0][2], found[0][3]
        a = 2.0 * math.atan2(quat[2], quat[3])
        e_yaw = min(angle_diff_pi(a, yaw), angle_diff_pi(a + math.pi / 2, yaw))
        worst_pos, worst_yaw = max(worst_pos, np.linalg.norm(pos[:2] - xy)), max(worst_yaw, e_yaw)
    print(f'    12 通り: 位置の誤差 最大 {worst_pos*1000:.1f} mm, 向きの誤差 最大 {math.degrees(worst_yaw):.1f}°')
    assert worst_pos < 0.006 and worst_yaw < math.radians(4.0)
    print('ok  いろいろなカメラ位置と箱の置き方')


def test_ignores_wrong_size_and_gray():
    cfg = ColorConfig.load(CONFIG)
    cfg.fixed_yaw = None      # ここでは向きも画像から求める
    T_base_cam = look_at((0.40, -0.60, 0.60), (0.40, 0.0, 0.0))
    # 大きすぎる赤い板 (30 x 30 cm) と、灰色の箱 (どの色でもない)
    img = render(T_base_cam, [((40, 40, 210), (0.30, 0.30, 0.005), (0.40, 0.0), 0.0),
                              ((125, 125, 125), (0.05, 0.05, 0.05), (0.30, -0.15), 0.0)])
    found, rejected = ColorBoxDetector(cfg).detect(img, K, None, T_base_cam, 0.0)
    assert not found, [f[0] for f in found]
    assert any('大きさ' in r[1] for r in rejected), rejected
    print('ok  大きさの合わない物・色の無い物は出さない')


def test_reference_camera():
    ref = ReferenceMarker(id=49, size=0.08, position=(0.30, -0.25, 0.0), yaw=0.3)
    T_true = look_at((0.45, -0.70, 0.55), (0.40, 0.0, 0.0))
    cfg = ColorConfig.load(CONFIG)
    size = next(c.box.size for c in cfg.colors if c.box.id == 'box_red')
    img = render(T_true, [((40, 40, 210), size, (0.40, 0.0), 0.2)], ref=ref)
    det = MarkerDetector('DICT_4X4_50')
    corners = dict(det.detect(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)))[49]
    cam = ReferenceCamera(ref)
    T = cam.update(corners, K)
    err = np.linalg.norm(T[:3, 3] - T_true[:3, 3])
    print(f'    カメラ位置の誤差 {err*1000:.1f} mm')
    assert err < 0.02, err
    # その T_base_cam で箱を見つけても数 mm で合う
    cfg.fixed_yaw = None      # ここでは向きも画像から求める
    found, _ = ColorBoxDetector(cfg).detect(img, K, None, T, 0.0)
    red = next(f for f in found if f[0] == 'box_red')
    assert np.linalg.norm(red[2][:2] - [0.40, 0.0]) < 0.01, red[2]
    print('ok  基準マーカーからカメラの位置')


def test_config_errors():
    for bad in ({'colors': {'a': {'id': 'x', 'hsv': [[[0, 0, 0], [1, 1, 1]]]},
                            'b': {'id': 'x', 'hsv': [[[0, 0, 0], [1, 1, 1]]]}}},
                {'colors': {'a': {'id': 'x'}}}):
        try:
            ColorConfig.from_dict(bad)
        except ValueError:
            continue
        raise AssertionError(f'設定の誤りを検出できていない: {bad}')
    print('ok  設定ファイルの誤り')


def test_fixed_yaw():
    """fixed_yaw_deg: 0 (箱はロボットにまっすぐ向いている) なら、向きは常に 0 で、位置は合う"""
    cfg = ColorConfig.load(CONFIG)
    cfg.fixed_yaw = 0.0
    by_name = {c.name: c for c in cfg.colors}
    T_base_cam = look_at((0.10, 0.45, 0.75), (0.35, 0.05, 0.0))
    truth = {'red': ((40, 40, 210), (0.45, -0.20)), 'green': ((60, 180, 50), (0.30, 0.10)),
             'blue': ((200, 80, 30), (0.50, 0.15))}
    img = render(T_base_cam, [(bgr, by_name[n].box.size, xy, 0.0) for n, (bgr, xy) in truth.items()])
    found, rejected = ColorBoxDetector(cfg).detect(img, K, None, T_base_cam, 0.0)
    got = {key: (pos, quat) for key, _, pos, quat, _ in found}
    assert len(got) == 3, f'見つかった箱: {sorted(got)} / はじいた: {[r[:2] for r in rejected]}'
    for n, (_, xy) in truth.items():
        pos, quat = got[by_name[n].box.id]
        err = np.linalg.norm(pos[:2] - xy)
        print(f'    {by_name[n].box.id}: 位置の誤差 {err*1000:.1f} mm')
        assert err < 0.006, err
        assert abs(quat[2]) < 1e-12 and abs(quat[3] - 1.0) < 1e-12, quat
    print('ok  向きを決め打ちした箱の位置')


if __name__ == '__main__':
    print(f'OpenCV {cv2.__version__}')
    test_fit_box_on_plane()
    test_detect_boxes()
    test_random_poses()
    test_fixed_yaw()
    test_ignores_wrong_size_and_gray()
    test_reference_camera()
    test_config_errors()
    print('all ok')
