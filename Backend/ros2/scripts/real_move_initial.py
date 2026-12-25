#!/usr/bin/env python3
"""実機の xArm7 を recordings/initial_pose.yaml の姿勢へ、xArm SDK で直接動かす (ホストで実行。コンテナ不要)。

MoveIt を通さないので衝突チェックは無い。周りを空け、非常停止ボタンを手元に置くこと。
  python3 real_move_initial.py [--ip 192.168.1.212] [--speed 0.2] [--dry-run]
  (xArm SDK: pip install xArm-Python-SDK。--speed は関節速度 [rad/s])
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from teach_core import ARM_JOINTS, load_recording  # noqa: E402
from xarm.wrapper import XArmAPI  # noqa: E402

PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'recordings', 'initial_pose.yaml')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ip', default='192.168.1.212')
    ap.add_argument('--speed', type=float, default=0.2)
    ap.add_argument('--dry-run', action='store_true')
    args = ap.parse_args()
    target = [load_recording(PATH)['waypoints'][0]['joints'][j] for j in ARM_JOINTS]
    arm = XArmAPI(args.ip, is_radian=True)
    time.sleep(1.5)   # 接続直後は値が届いていない
    now = list(arm.get_servo_angle(is_radian=True)[1][:7])
    print('now   ', [round(x, 3) for x in now])
    print('target', [round(x, 3) for x in target])
    print('max diff [rad]', round(max(abs(a - b) for a, b in zip(now, target)), 3))
    if args.dry_run:
        return
    arm.clean_error(); arm.clean_warn()
    arm.motion_enable(True)
    arm.set_mode(0)
    arm.set_state(0)
    code = arm.set_servo_angle(angle=target, speed=args.speed, mvacc=0.5, wait=True, is_radian=True)
    print('code', code, 'err', arm.error_code)
    print('final ', [round(x, 3) for x in arm.angles[:7]])
    arm.disconnect()


if __name__ == '__main__':
    main()
