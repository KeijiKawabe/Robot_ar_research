#!/usr/bin/env python3
"""aruco_boxes_core.py のテスト。カメラも ROS も要らない (合成画像を使う)。

  python3 tests/test_aruco_boxes_core.py        # numpy と OpenCV (aruco 入り) だけあればよい
"""
import math
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from aruco_boxes_core import (BoxConfig, BoxTracker, MarkerDetector, box_pose, make_T,  # noqa: E402
                              marker_pose_candidates, objects_message, quat_from_matrix, rot_z)
from make_aruco_markers import marker_image  # noqa: E402

W, H = 1280, 720
K = np.array([[900.0, 0.0, W / 2], [0.0, 900.0, H / 2], [0.0, 0.0, 1.0]])


def look_at(eye, target):
    """link_base から見たカメラ (光学座標系: z 前, x 右, y 下) の姿勢 T_base_cam"""
    eye, target = np.array(eye, float), np.array(target, float)
    z = (target - eye) / np.linalg.norm(target - eye)
    x = np.cross(z, [0.0, 0.0, 1.0])
    x /= np.linalg.norm(x)
    return make_T(np.column_stack([x, np.cross(z, x), z]), eye)


def render(detector, T_base_cam, boxes):
    """boxes: [(marker_id, spec, 箱の中心, yaw)] を机の上に置いた画像を作る"""
    img = np.full((H, W), 110, np.uint8)
    T_cam_base = np.linalg.inv(T_base_cam)
    for marker_id, spec, center, yaw in boxes:
        px, border = 240, 40
        tex = np.full((px + 2 * border,) * 2, 255, np.uint8)
        tex[border:-border, border:-border] = marker_image(detector.dictionary, marker_id, px)
        half = spec.marker_size * (px + 2 * border) / px / 2.0
        T_cam_marker = T_cam_base @ make_T(rot_z(yaw), center) @ spec.T_box_marker()
        corners = np.array([[-half, half, 0, 1], [half, half, 0, 1], [half, -half, 0, 1], [-half, -half, 0, 1]])
        cam = (T_cam_marker @ corners.T).T[:, :3]
        uv = (K @ cam.T).T
        uv = uv[:, :2] / uv[:, 2:3]
        n = tex.shape[0]
        Hm = cv2.getPerspectiveTransform(np.float32([[0, 0], [n, 0], [n, n], [0, n]]), np.float32(uv))
        warped = cv2.warpPerspective(tex, Hm, (W, H), flags=cv2.INTER_AREA)
        mask = cv2.warpPerspective(np.full_like(tex, 255), Hm, (W, H))
        img[mask > 127] = warped[mask > 127]
    return cv2.GaussianBlur(img, (3, 3), 0)


def yaw_of(q):
    return 2.0 * math.atan2(q[2], q[3])


def angle_diff(a, b):
    return abs((a - b + math.pi) % (2 * math.pi) - math.pi)


def test_box_pose_from_image():
    cfg = BoxConfig.from_dict({
        'default': {'size': [0.05, 0.05, 0.05], 'marker_size': 0.04},
        'boxes': {
            0: {'id': 'box_a'},
            1: {'id': 'box_b', 'label': '赤い箱', 'size': [0.08, 0.04, 0.06], 'marker_size': 0.03,
                'marker_offset': [0.02, 0.0], 'marker_yaw_deg': 90},
            7: {'id': 'box_c', 'size': [0.05, 0.05, 0.10], 'marker_thickness': 0.003},
        }})
    detector = MarkerDetector(cfg.dictionary)
    T_base_cam = look_at((0.45, -0.55, 0.65), (0.40, 0.05, 0.0))
    truth = {0: ((0.35, -0.10, 0.025), 0.3), 1: ((0.50, 0.05, 0.03), -1.1), 7: ((0.30, 0.15, 0.05), 2.0)}
    img = render(detector, T_base_cam, [(i, cfg.boxes[i], c, y) for i, (c, y) in truth.items()])
    found = dict(detector.detect(img))
    assert set(found) == set(truth), f'検出できたマーカー: {sorted(found)}'
    errs = []
    for marker_id, (center, yaw) in truth.items():
        spec = cfg.boxes[marker_id]
        cands = marker_pose_candidates(found[marker_id], spec.marker_size, K)
        # 机の高さが分かっている場合 (既定): 直線と水平面の交点で決めるので mm 単位で合う
        pos, quat = box_pose(spec, cands, T_base_cam, table_z=0.0)
        err = np.linalg.norm(pos - center)
        assert err < 0.002, f'{spec.id}: 位置の誤差 {err * 1000:.1f} mm'
        assert angle_diff(yaw_of(quat), yaw) < math.radians(2.0), f'{spec.id}: 向き {yaw_of(quat)} != {yaw}'
        assert abs(quat[0]) < 1e-9 and abs(quat[1]) < 1e-9
        # 机の高さなし: 奥行きを PnP に頼るので、50 画素ほどのマーカーでは cm 単位の誤差が出る
        pos2, _ = box_pose(spec, cands, T_base_cam)
        assert np.linalg.norm(pos2 - center) < 0.03, f'{spec.id}: PnP 位置 {pos2}'
        # 6DoF のまま (upright=False): 傾きの誤差が箱の高さの半分だけ効くので、さらに粗い
        pos3, _ = box_pose(spec, cands, T_base_cam, upright=False)
        assert np.linalg.norm(pos3 - center) < 0.05, f'{spec.id}: 6DoF 位置 {pos3}'
        errs.append((spec.id, err * 1000, np.linalg.norm(pos2 - center) * 1000))
    print('    位置の誤差 [mm] (机の高さあり / なし): ' + ', '.join(f'{i} {a:.1f} / {b:.1f}' for i, a, b in errs))
    print('ok  合成画像 -> 箱の中心 (3 個)')


def test_tilted_marker_rejected():
    cfg = BoxConfig.from_dict({})
    spec = cfg.spec_for(5)
    assert spec.id == 'box_5'
    T_base_cam = look_at((0.4, -0.5, 0.6), (0.4, 0.0, 0.0))
    # 横倒し (マーカーが真横を向いている) の姿勢を直接与える
    R = np.array([[1.0, 0, 0], [0, 0, -1.0], [0, 1.0, 0]])
    T_cam_marker = np.linalg.inv(T_base_cam) @ make_T(R, (0.4, 0.0, 0.05))
    assert box_pose(spec, [T_cam_marker], T_base_cam) is None
    assert box_pose(spec, [T_cam_marker], T_base_cam, upright=False) is not None
    # 候補が 2 つあるときは上を向いているほうを使う
    up = np.linalg.inv(T_base_cam) @ make_T(rot_z(0.5), (0.4, 0.0, 0.05))
    pos, quat = box_pose(spec, [T_cam_marker, up], T_base_cam)
    assert np.allclose(pos, (0.4, 0.0, 0.025)) and abs(yaw_of(quat) - 0.5) < 1e-9
    assert BoxConfig.from_dict({'unknown_markers': 'ignore'}).spec_for(5) is None
    print('ok  傾いたマーカーの除外、未登録マーカー')


def test_quat_roundtrip():
    from aruco_boxes_core import matrix_from_quat
    rng = np.random.default_rng(0)
    for _ in range(50):
        q = rng.normal(size=4)
        q /= np.linalg.norm(q)
        q2 = quat_from_matrix(matrix_from_quat(q))
        assert min(np.linalg.norm(q - q2), np.linalg.norm(q + q2)) < 1e-9
    print('ok  クォータニオン <-> 行列')


def test_tracker():
    q0 = np.array([0.0, 0.0, 0.0, 1.0])
    tr = BoxTracker(alpha=0.5, jump_dist=0.03, lost_timeout=2.0, min_hits=3)
    # min_hits 回見えるまで出さない
    tr.update('a', (0.4, 0.0, 0.025), q0, 0.0)
    tr.update('a', (0.4, 0.0, 0.025), q0, 0.1)
    assert tr.poses() == {}
    tr.update('a', (0.4, 0.0, 0.025), q0, 0.2)
    assert list(tr.poses()) == ['a']
    # 小さな揺れは平滑化、大きく動いたら即追従
    tr.update('a', (0.41, 0.0, 0.025), q0, 0.3)
    assert abs(tr.poses()['a'][0][0] - 0.405) < 1e-9
    tr.update('a', (0.60, 0.0, 0.025), q0, 0.4)
    assert abs(tr.poses()['a'][0][0] - 0.60) < 1e-9
    # 1 フレームだけの誤検出はすぐ消える (一覧にも「見失った」にも出ない)
    tr.update('ghost', (0.1, 0.1, 0.0), q0, 0.4)
    assert tr.prune(1.0) == [] and 'ghost' not in tr._tracks
    # 見失い
    assert tr.prune(2.3) == [] and 'a' in tr.poses()
    assert tr.prune(2.5) == ['a'] and tr.poses() == {}

    # 把持中は更新も削除もしない
    for i in range(3):
        tr.update('b', (0.3, 0.1, 0.025), q0, 10.0 + 0.1 * i)
    tr.set_frozen({'b'}, 10.3)
    tr.update('b', (0.3, 0.1, 0.30), q0, 10.5)             # 持ち上げられて動いて見える
    assert tr.prune(60.0) == []
    assert np.allclose(tr.poses()['b'][0], (0.3, 0.1, 0.025))
    # 解除: 猶予のあいだは残り、次に見えた位置へ即追従する (平滑化で途中の値にならない)
    tr.set_frozen(set(), 60.0)
    assert tr.observed_ids(60.0) == []
    assert tr.prune(61.5) == [] and 'b' in tr.poses()
    tr.update('b', (0.31, 0.1, 0.025), q0, 61.6)
    assert tr.observed_ids(61.6) == ['b'] and not tr.observed_ids(61.7)
    assert np.allclose(tr.poses()['b'][0], (0.31, 0.1, 0.025))
    # 解除後に見えないままなら消える
    tr.set_frozen({'b'}, 62.0)
    tr.set_frozen(set(), 70.0)
    assert tr.prune(72.5) == ['b']
    print('ok  追跡 (出し始め、平滑化、見失い、把持中の停止)')


def test_message():
    cfg = BoxConfig.from_dict({'boxes': {1: {'id': 'box_b', 'label': '赤い箱'}, 2: {'id': 'box_a'}}})
    specs = {s.id: s for s in cfg.boxes.values()}
    q0 = np.array([0.0, 0.0, 0.0, 1.0])
    msg = objects_message(specs, {'box_b': (np.array([0.4, 0.0, 0.025]), q0),
                                  'box_a': (np.array([0.3, 0.1, 0.025]), q0)}, 'link_base')
    assert msg == {'frame_id': 'link_base', 'objects': [
        {'id': 'box_a', 'size': [0.05, 0.05, 0.05], 'position': [0.3, 0.1, 0.025], 'orientation': [0.0, 0.0, 0.0, 1.0]},
        {'id': 'box_b', 'size': [0.05, 0.05, 0.05], 'position': [0.4, 0.0, 0.025], 'orientation': [0.0, 0.0, 0.0, 1.0],
         'label': '赤い箱'}]}
    try:
        BoxConfig.from_dict({'boxes': {1: {'id': 'x'}, 2: {'id': 'x'}}})
    except ValueError:
        pass
    else:
        raise AssertionError('id の重複を検出できていない')
    here = os.path.dirname(os.path.abspath(__file__))
    cfg = BoxConfig.load(os.path.join(here, '..', 'scripts', 'config', 'aruco_boxes.yaml'))
    assert cfg.boxes[0].id == 'box_0' and cfg.boxes[0].marker_size == 0.04
    print('ok  JSON の形、設定ファイル')


if __name__ == '__main__':
    print(f'OpenCV {cv2.__version__}')
    test_quat_roundtrip()
    test_box_pose_from_image()
    test_tilted_marker_rejected()
    test_tracker()
    test_message()
    print('all ok')
