#!/usr/bin/env python3
"""いまの xArm7 の姿勢 (関節角 + グリッパー + エンドエフェクタ) を InitialPose として記録する。

保存先: recordings/initial_pose.yaml (teach_record.py と同じ形式。waypoints は 1 つだけ)。
unity_command_bridge.py がこれを読んで、起動時と /unity/go_home のときにこの姿勢へ動く。

  make initial-save        # make mangar 中に実行 (いまの姿勢で上書き)
"""
import os
import sys
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.utilities import remove_ros_args

from teach_core import ARM_JOINTS, GRIPPER_JOINT, make_waypoint, new_recording, save_recording
from teach_record import Recorder

PATH = os.path.join(os.environ.get('TEACH_DIR', '/home/ros/recordings'), 'initial_pose.yaml')


def main():
    rclpy.init(args=sys.argv)
    node = Recorder('link_base', 'link_tcp')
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
        sys.exit('関節角か TF が取れない (make mangar が起動している?)')
    rec = new_recording('initial_pose')
    rec['waypoints'].append(make_waypoint('initial', joints, gripper if gripper is not None else 0.0, ee))
    save_recording(rec, PATH)
    print(f'保存した: {PATH}')
    print({j: round(joints[j], 4) for j in ARM_JOINTS}, f'{GRIPPER_JOINT}={gripper}', 'ee=', ee)
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
