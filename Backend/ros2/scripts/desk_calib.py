#!/usr/bin/env python3
"""机に貼った QR コード A・B を実機の手先で触り、机の座標 (QR 基準) と link_base の関係を求める。

机の座標 (Quest の DeskQrReference.cs と同じ決め方。ROS の向きに直したもの):
  原点 = QR A の中心、+X = A から B へ向かう向き (机の面に沿う)、+Z = 上、+Y = Z × X (上から見て X の左)
  Unity の机の座標 (x, y, z) とは (x, y, z)_ROS = (x, z, y)_Unity の関係

使い方 (ロボットはマニュアルモードのままでよい。読むだけで、モードの変更も動作の指令も出さない):
  python3 desk_calib.py read           # いまの手先の位置を表示するだけ
  python3 desk_calib.py record A       # 手先を QR A の中心に合わせた状態で実行 -> 保存
  python3 desk_calib.py record B       # 同じく QR B の中心
  python3 desk_calib.py solve          # A と B がそろったら机の座標 -> link_base を計算して保存
  python3 desk_calib.py show           # 保存してある内容

  --ip 192.168.1.212        ロボットの IP (環境変数 ROBOT_IP でも可)
  --table-z 0               solve のとき: 机の面の高さ [m]。先端を浮かせて合わせたときに指定する
                            (台座の底面と机が同じ高さなら 0)。指定しなければ触った点の高さを机の高さにする
  --tip-offset-mm 172       フランジ面から触っている先端までの長さ。指定しなければコントローラーに設定されている
                            TCP オフセットをそのまま使う (xArm Studio で設定した値。read で確認できる)
  --file config/desk_calib.yaml

必要なもの: pip install xarm-python-sdk  (ROS は要らない。WSL からロボットに ping が通ること)
"""
import argparse
import datetime
import math
import os
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_FILE = os.path.join(HERE, 'config', 'desk_calib.yaml')
HEADER = """# 机の座標 (QR A・B 基準) と link_base の関係。desk_calib.py が書く (手で直してもよい)。
# points: 実機の手先で触って読んだ QR の中心 (link_base 基準) [m]
# desk:   solve の結果。link_base から見た机の座標の原点 (= QR A の中心) と向き
"""


def rpy_matrix(roll, pitch, yaw):
    """xArm の姿勢 (roll, pitch, yaw [rad]) -> 回転行列 (R = Rz(yaw) Ry(pitch) Rx(roll))"""
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch),
                              math.cos(yaw), math.sin(yaw))
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def read_robot(ip, tip_offset_mm=None):
    """ロボットから読むだけ。-> dict (長さは m、角度は deg)"""
    try:
        from xarm.wrapper import XArmAPI
    except ImportError:
        sys.exit('xarm-python-sdk が無い: pip install xarm-python-sdk')
    arm = XArmAPI(ip, is_radian=False)
    try:
        if not arm.connected:
            sys.exit(f'{ip} につながらない')
        code, pose = arm.get_position(is_radian=False)
        if code != 0:
            sys.exit(f'手先の位置を読めない (code {code})')
        code_j, joints = arm.get_servo_angle(is_radian=False)
        offset = list(arm.tcp_offset or [0.0] * 6)
        world = list(arm.world_offset or [0.0] * 6)
        info = {'mode': arm.mode, 'state': arm.state, 'error_code': arm.error_code, 'warn_code': arm.warn_code}
    finally:
        arm.disconnect()
    x, y, z, roll, pitch, yaw = pose[:6]
    tcp = [x / 1000.0, y / 1000.0, z / 1000.0]
    offset_len = math.sqrt(sum(v * v for v in offset[:3]))
    if tip_offset_mm is None:
        tip, used = tcp, f'コントローラーの TCP オフセット ({offset[0]:.1f}, {offset[1]:.1f}, {offset[2]:.1f}) mm'
    else:
        # コントローラーの TCP オフセットを外してフランジ面に戻し、指定の長さだけ工具の z 方向へ進める
        R = rpy_matrix(*(math.radians(v) for v in (roll, pitch, yaw)))
        d = [-offset[0], -offset[1], tip_offset_mm - offset[2]]
        tip = [tcp[i] + sum(R[i][j] * d[j] for j in range(3)) / 1000.0 for i in range(3)]
        used = f'フランジ面から {tip_offset_mm:.1f} mm (--tip-offset-mm)'
    return {'tip': [round(v, 5) for v in tip], 'tcp': [round(v, 5) for v in tcp],
            'rpy_deg': [round(v, 2) for v in (roll, pitch, yaw)],
            'joints_deg': [round(v, 2) for v in (joints or [])[:7]] if code_j == 0 else None,
            'tcp_offset_mm': [round(v, 2) for v in offset[:3]], 'tcp_offset_len_mm': round(offset_len, 2),
            'world_offset': [round(v, 3) for v in world], 'tip_from': used, **info}


def load(path):
    if not os.path.isfile(path):
        return {}
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f) or {}


def save(path, data):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w', encoding='utf-8') as f:
        f.write(HEADER)
        yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False)


def solve(points, table_z=None):
    """A・B (link_base, m) -> 机の座標の原点と向き。机は link_base の xy 平面と平行とみなす。
    table_z: 机の面の高さ。None なら触った点の高さ (先端を机に付けて記録した場合)。
             先端を浮かせて合わせた場合は、机の高さを別に渡す (台座の底面と同じなら 0)。"""
    a, b = points['A']['position'], points['B']['position']
    dx, dy = b[0] - a[0], b[1] - a[1]
    dist_xy = math.hypot(dx, dy)
    if dist_xy < 0.02:
        raise ValueError(f'A と B が近すぎる ({dist_xy*1000:.1f} mm)。同じ場所を 2 回記録していないか')
    yaw = math.atan2(dy, dx)
    touched_z = (a[2] + b[2]) / 2.0
    if table_z is None:
        table_z = touched_z
    return {
        'frame_id': 'link_base',
        'origin': [round(a[0], 5), round(a[1], 5), round(table_z, 5)],     # QR A の中心。z は机の面
        'yaw_deg': round(math.degrees(yaw), 3),                            # link_base の +x から机の +X まで (上から見て反時計回り)
        'table_z': round(table_z, 5),
        'tip_height_above_table': round(touched_z - table_z, 5),          # 記録したときの先端の高さ (0 = 机に触れた)
        'distance_ab': round(math.sqrt(dx * dx + dy * dy + (b[2] - a[2]) ** 2), 5),
        'height_difference_ab': round(b[2] - a[2], 5),                     # 0 に近いほど机が水平 (触り方も正確)
    }


def print_reading(r):
    print(f'  手先 (link_base): x = {r["tip"][0]:.4f}, y = {r["tip"][1]:.4f}, z = {r["tip"][2]:.4f} m')
    print(f'  姿勢 roll/pitch/yaw: {r["rpy_deg"]} deg')
    print(f'  手先の基準: {r["tip_from"]}')
    if r['tcp_offset_len_mm'] < 1.0 and 'TCP オフセット' in r['tip_from']:
        print('  注意: TCP オフセットが 0 なので、この値はフランジ面 (手首の先) の位置。グリッパーの先端で触るなら')
        print('        --tip-offset-mm 172 (xArm Gripper を閉じたときの長さ) を付けるか、xArm Studio で TCP を設定する')
    if any(abs(v) > 1e-6 for v in r['world_offset']):
        print(f'  注意: コントローラーにベース座標のオフセット {r["world_offset"]} が設定されている (link_base とずれる)')
    print(f'  モード {r["mode"]} / 状態 {r["state"]} / エラー {r["error_code"]} / 警告 {r["warn_code"]}')


def main():
    ap = argparse.ArgumentParser(description='QR A・B を手先で触って、机の座標と link_base の関係を求める')
    ap.add_argument('command', choices=['read', 'record', 'solve', 'show'])
    ap.add_argument('name', nargs='?', help='record のとき A か B')
    ap.add_argument('--ip', default=os.environ.get('ROBOT_IP', '192.168.1.212'))
    ap.add_argument('--tip-offset-mm', type=float, default=None)
    ap.add_argument('--table-z', type=float, default=None)
    ap.add_argument('--file', default=DEFAULT_FILE)
    args = ap.parse_args()

    data = load(args.file)
    if args.command == 'read':
        print(f'{args.ip} の今の値:')
        print_reading(read_robot(args.ip, args.tip_offset_mm))
    elif args.command == 'record':
        name = (args.name or '').upper()
        if name not in ('A', 'B'):
            sys.exit('record A か record B')
        r = read_robot(args.ip, args.tip_offset_mm)
        print(f'QR {name} として記録:')
        print_reading(r)
        data.setdefault('points', {})[name] = {
            'position': r['tip'], 'rpy_deg': r['rpy_deg'], 'joints_deg': r['joints_deg'],
            'tip_from': r['tip_from'], 'recorded': datetime.datetime.now().isoformat(timespec='seconds')}
        data.pop('desk', None)          # 点が変わったら古い結果は消す
        save(args.file, data)
        missing = [n for n in ('A', 'B') if n not in data['points']]
        print(f'-> {args.file}', f'(あと {" と ".join(missing)})' if missing else '(A・B がそろった。solve で計算できる)')
    elif args.command == 'solve':
        points = data.get('points') or {}
        if 'A' not in points or 'B' not in points:
            sys.exit('A と B の両方を record してから')
        data['desk'] = solve(points, args.table_z)
        save(args.file, data)
        d = data['desk']
        print(f'机の座標 -> link_base ({args.file} に保存):')
        print(f'  原点 (QR A の中心): x = {d["origin"][0]:.4f}, y = {d["origin"][1]:.4f} m')
        print(f'  向き (+X = A->B): link_base の +x から {d["yaw_deg"]:.2f}°')
        print(f'  机の面の高さ table_z: {d["table_z"]:.4f} m (記録したときの先端は机から {d["tip_height_above_table"]*1000:.0f} mm 上)')
        print(f'  A-B の距離: {d["distance_ab"]*1000:.1f} mm (実物を定規で測った値・Quest の DistanceAB と比べる)')
        print(f'  A と B の高さの差: {d["height_difference_ab"]*1000:.1f} mm (大きければ触り方か机の傾きを確認)')
    else:
        print(yaml.safe_dump(data, allow_unicode=True, sort_keys=False) if data else f'{args.file} はまだ無い')


if __name__ == '__main__':
    main()
