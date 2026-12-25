#!/usr/bin/env python3
"""Eye-to-Hand キャリブレーション (Robot_test/hand_to_eye_translation.py の結果) を、
color_boxes.py が使うカメラの位置 (link_base <- カメラの光学座標系) に直す。

キャリブレーションの結果 T_cam2tcp は
    p_tcp = R @ p_cam + t        (p_cam: カメラの光学座標系の点 [m]、p_tcp: そこにマーカーを持っていくときの TCP [m])
で、t には「カメラの位置」と「マーカーと TCP のずれ」が混ざっている (グリッパーの向きを固定して取ったため)。
箱の本当の位置 (link_base) は
    p_base = R @ p_cam + (t - marker_offset)
    marker_offset = TCP - マーカーの中心 (link_base の向きで [m]、グリッパーが下向き [-180, 0, 0] のとき)
TCP はキャリブレーションのときのコントローラーの TCP (TCP オフセット 0 ならフランジ面の中心 = ROS の link_eef)。

カメラの光学座標系は RealSense のカラーカメラ (x 右, y 下, z 奥)。ROS の camera_color_optical_frame と同じ。
解像度が違っても (キャリブレーションは 640x480、ROS は 1280x720) 3 次元の点は同じなので、そのまま使える。

使い方 (WSL で。ROS は要らない):
  python3 hand_eye.py import /mnt/c/Users/kei24/Robot_test/hand_eye_translation_result.npz \
      --marker-offset-mm 0 0 200        # マーカーの中心がフランジ面から 200 mm 下なら
  python3 hand_eye.py show
-> config/hand_eye.yaml。これがあると color_boxes.py は (~extrinsics:=auto のとき) こちらを使う。
"""
import argparse
import datetime
import math
import os
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_FILE = os.path.join(HERE, 'config', 'hand_eye.yaml')


def load_hand_eye(path=DEFAULT_FILE):
    """hand_eye.yaml -> (T_base_cam (4x4, link_base <- カメラの光学座標系), 中身の dict)"""
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    T = np.array(data['T_cam2tcp'], dtype=np.float64).reshape(4, 4)
    R = T[:3, :3]
    if np.abs(R @ R.T - np.eye(3)).max() > 1e-3 or np.linalg.det(R) < 0.99:
        raise ValueError(f'{path}: T_cam2tcp の回転が回転行列になっていない')
    offset = np.array(data.get('marker_offset') or [0.0, 0.0, 0.0], dtype=np.float64).reshape(3)
    out = np.eye(4)
    out[:3, :3] = R
    out[:3, 3] = T[:3, 3] - offset
    return out, data


def rpy_deg(R):
    """回転行列 -> roll, pitch, yaw [deg] (R = Rz Ry Rx)"""
    return [math.degrees(math.atan2(R[2, 1], R[2, 2])), math.degrees(-math.asin(max(-1.0, min(1.0, R[2, 0])))),
            math.degrees(math.atan2(R[1, 0], R[0, 0]))]


def cmd_import(args):
    d = np.load(args.npz)
    T = np.asarray(d['T_cam2tcp'], dtype=np.float64)
    data = {
        'source': os.path.abspath(args.npz),
        'imported': datetime.datetime.now().isoformat(timespec='seconds'),
        'camera_frame': 'RealSense カラーの光学座標系 (x 右, y 下, z 奥) = camera_color_optical_frame',
        'T_cam2tcp': [[round(float(v), 8) for v in row] for row in T],
        'gripper_rpy_deg': [round(float(v), 3) for v in d['gripper_rpy_deg']] if 'gripper_rpy_deg' in d.files else None,
        'marker_offset': [round(v / 1000.0, 5) for v in args.marker_offset_mm],
        'marker_offset_note': args.note or 'TCP - マーカーの中心 [m] (link_base の向き)',
    }
    if 'p_cam' in d.files and 'p_tcp' in d.files:
        p_cam, p_tcp = np.asarray(d['p_cam']), np.asarray(d['p_tcp'])
        err = np.linalg.norm(p_cam @ T[:3, :3].T + T[:3, 3] - p_tcp, axis=1) * 1000.0
        data['accuracy'] = {'samples': int(len(err)), 'mean_mm': round(float(err.mean()), 2),
                            'rms_mm': round(float(np.sqrt((err ** 2).mean())), 2), 'max_mm': round(float(err.max()), 2)}
    with open(args.file, 'w', encoding='utf-8') as f:
        f.write('# Eye-to-Hand キャリブレーションの結果 (hand_eye.py import が書く。marker_offset は手で直してよい)\n'
                '# 箱の位置 (link_base) = R @ p_cam + (t - marker_offset)。R, t は T_cam2tcp の回転と平行移動\n')
        yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False)
    print(f'保存した: {args.file}')
    cmd_show(args)


def cmd_show(args):
    T, data = load_hand_eye(args.file)
    p, fwd = T[:3, 3], T[:3, 2]
    print(f'元: {data.get("source")}')
    print(f'marker_offset (TCP - マーカー) [mm]: {[round(v * 1000, 1) for v in data.get("marker_offset") or [0, 0, 0]]}')
    print(f'カメラの位置 (link_base) [m]: ({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f})')
    print(f'カメラの向き (光軸, link_base): ({fwd[0]:.3f}, {fwd[1]:.3f}, {fwd[2]:.3f}), '
          f'下向きに {math.degrees(math.asin(-fwd[2])):.1f}°')
    if data.get('accuracy'):
        print(f'キャリブレーションの誤差: {data["accuracy"]}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--file', default=DEFAULT_FILE)
    sub = ap.add_subparsers(dest='cmd', required=True)
    imp = sub.add_parser('import', help='npz を読んで hand_eye.yaml を書く')
    imp.add_argument('npz')
    imp.add_argument('--marker-offset-mm', type=float, nargs=3, default=[0.0, 0.0, 0.0], metavar=('X', 'Y', 'Z'),
                     help='TCP - マーカーの中心 [mm] (link_base の向き)。グリッパー下向きでマーカーがフランジ面の '
                          '200 mm 下なら 0 0 200')
    imp.add_argument('--note', default='')
    sub.add_parser('show', help='保存してある内容')
    args = ap.parse_args()
    try:
        {'import': cmd_import, 'show': cmd_show}[args.cmd](args)
    except (OSError, KeyError, ValueError) as e:
        sys.exit(f'エラー: {e}')


if __name__ == '__main__':
    main()
