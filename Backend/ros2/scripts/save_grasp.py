#!/usr/bin/env python3
"""いまの手先の高さとグリッパーの閉じ具合を「箱をつかむ位置」として記録する。

箱をつかんだ状態 (手で合わせる・UFACTORY Studio で動かすなど) で実行する。
保存先: recordings/grasp_pose.yaml。pick_place.py が Pick のたびにこれを読み、
  - つかむ高さ = 箱の底 + tcp_above_bottom
  - グリッパー = gripper [rad]
を使う (ファイルが無ければ、これまでどおり箱のサイズから計算する)。

箱の底の高さは、手先の真下 (水平 6 cm 以内) にある箱 (/unity/scene/objects) から取る。
手で隠れて箱が見えていないときは --table-z (既定 0) を箱の底とみなす。

  make grasp-save                      # make mangar / make real 中に実行 (いまの位置で上書き)
  make grasp-save ARGS="--no-gripper"  # 高さだけ記録 (グリッパーは箱の幅から計算のまま)
"""
import argparse
import datetime
import json
import math
import os
import sys
import threading
import time

import rclpy
import yaml
from rclpy.executors import MultiThreadedExecutor
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String

from teach_core import ARM_JOINTS, GRIPPER_JOINT, clamp_gripper, gripper_width
from teach_record import Recorder

PATH = os.path.join(os.environ.get('TEACH_DIR', '/home/ros/recordings'), 'grasp_pose.yaml')
NEAR_XY = 0.06   # 手先の真下とみなす水平距離 [m]


def nearest_box(objects, xy):
    """-> (id, 底の高さ, 上面の高さ) か None"""
    best = None
    for o in objects:
        try:
            pos, size = [float(v) for v in o['position']], [float(v) for v in o['size']]
        except (KeyError, TypeError, ValueError):
            continue
        d = math.hypot(pos[0] - xy[0], pos[1] - xy[1])
        if d <= NEAR_XY and (best is None or d < best[0]):
            best = (d, str(o.get('id')), pos[2] - size[2] / 2.0, pos[2] + size[2] / 2.0)
    return best[1:] if best else None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--table-z', type=float, default=0.0, help='箱が見えないときに箱の底とみなす高さ [m] (link_base)')
    ap.add_argument('--no-gripper', action='store_true', help='グリッパーの閉じ具合は記録しない')
    args = ap.parse_args(remove_ros_args(sys.argv)[1:])

    rclpy.init(args=sys.argv)
    node = Recorder('link_base', 'link_tcp')
    objects = []

    def on_objects(msg):
        try:
            objects[:] = json.loads(msg.data).get('objects', [])
        except (ValueError, AttributeError):
            pass
    node.create_subscription(String, '/unity/scene/objects', on_objects, 10)
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()

    deadline = time.monotonic() + 10
    while time.monotonic() < deadline:
        joints, gripper, ee = node.snapshot()
        if all(j in joints for j in ARM_JOINTS) and ee is not None:
            break
        time.sleep(0.1)
    else:
        sys.exit('関節角か TF が取れない (make mangar / make real が起動している?)')
    time.sleep(1.0)   # 箱の一覧が届くのを少し待つ

    pos, quat = ee
    box = nearest_box(objects, pos[:2])
    bottom = box[1] if box else args.table_z
    above = pos[2] - bottom
    if above < 0.003:
        sys.exit(f'手先 (z = {pos[2]:.3f}) が箱の底 (z = {bottom:.3f}) より低い。--table-z を確認する')

    data = {
        'recorded': datetime.datetime.now().isoformat(timespec='seconds'),
        'tcp_above_bottom': round(above, 4),
        'bottom_from': f'箱 {box[0]} の底' if box else f'--table-z {args.table_z} (手先の下に箱が見えなかった)',
        'tcp': {'position': [round(v, 4) for v in pos], 'orientation': [round(v, 4) for v in quat]},
    }
    if box:
        data['tcp_above_top'] = round(pos[2] - box[2], 4)
    if not args.no_gripper and gripper is not None:
        data['gripper'] = round(clamp_gripper(gripper), 4)
        data['gripper_width'] = round(gripper_width(clamp_gripper(gripper)), 4)

    with open(PATH, 'w', encoding='utf-8') as f:
        f.write('# 箱をつかむ位置 (save_grasp.py が書く。手で直してよい。消せば箱のサイズから計算に戻る)\n'
                '# tcp_above_bottom: つかむときの link_tcp の高さ - 箱の底 [m]\n'
                '# gripper: つかむときの drive_joint [rad] (0 = 全開, 0.85 = 全閉)。この行を消すと箱の幅から計算\n')
        yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False)
    print(f'保存した: {PATH}')
    print(f'  つかむ高さ: 箱の底 + {above * 1000:.0f} mm  ({data["bottom_from"]})')
    if 'gripper' in data:
        print(f'  グリッパー: {data["gripper"]:.2f} rad (開き {data["gripper_width"] * 100:.1f} cm)')
        if data['gripper'] >= 0.84:
            print('  ※ グリッパーが全閉として読めている。箱をはさんでいるのに全閉なら値が正しくないので、'
                  '--no-gripper で取り直すか grasp_pose.yaml の gripper の行を消す')
    else:
        print('  グリッパー: 記録しない (箱の幅から計算)')
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
