#!/usr/bin/env python3
"""xArm7 の姿勢 (関節角 + エンドエフェクタ + グリッパー) をキー操作で記録する。

腕は RViz の MotionPlanning (シミュレーション) や手で動かし、よい姿勢になったらスペースで保存する。
記録は 1 回ごとにファイルへ書く (途中で落ちても消えない)。再生は teach_play.py。

  python3 teach_record.py pick_small_box            # recordings/pick_small_box.yaml に記録
  python3 teach_record.py pick_small_box --append   # 続きから足す
  make teach NAME=pick_small_box                     # make mangar 中のコンテナで実行

キー:
  Space  いまの姿勢を保存          o / c  グリッパーを開く / 閉じる
  [ / ]  グリッパーを少し開く / 閉じる   n  最後の姿勢に名前を付ける
  w      最後の姿勢に待ち時間を付ける     u  最後の姿勢を消す
  p      一覧を表示                       q  終了 (Ctrl-C でも可)

グリッパーのキーは MoveIt (/move_action, xarm_gripper グループ) で動かす。RViz で動かしてもよい。
"""
import argparse
import math
import os
import select
import sys
import termios
import threading
import time
import tty

import rclpy
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformException, TransformListener

from teach_core import (ARM_JOINTS, GRIPPER_CLOSED, GRIPPER_JOINT, gripper_width, load_recording,
                        make_waypoint, new_recording, next_waypoint_name, recording_path, save_recording)

DEFAULT_DIR = os.environ.get('TEACH_DIR', '/home/ros/recordings')
GRIPPER_GROUP = 'xarm_gripper'
GRIPPER_STEP = 0.1   # [ / ] で動かす量 [rad]


class Recorder(Node):
    def __init__(self, base_frame, tcp_link):
        super().__init__('teach_record')
        self.base_frame, self.tcp_link = base_frame, tcp_link
        self.joints = {}
        self._lock = threading.Lock()
        self.create_subscription(JointState, '/joint_states', self._on_joints, qos_profile_sensor_data)
        self.tf = Buffer()
        self._tf_listener = TransformListener(self.tf, self)
        self._move = ActionClient(self, MoveGroup, '/move_action')
        self.gripper_busy = False
        self.message = ''

    def _on_joints(self, msg):
        with self._lock:
            for name, pos in zip(msg.name, msg.position):
                self.joints[name] = float(pos)

    def snapshot(self):
        """-> (関節角 dict, グリッパー [rad] か None, (position, orientation) か None)"""
        with self._lock:
            joints = dict(self.joints)
        try:
            t = self.tf.lookup_transform(self.base_frame, self.tcp_link, Time())
            tr, q = t.transform.translation, t.transform.rotation
            ee = ((tr.x, tr.y, tr.z), (q.x, q.y, q.z, q.w))
        except TransformException:
            ee = None
        return joints, joints.get(GRIPPER_JOINT), ee

    def move_gripper(self, target):
        """非同期。終わったら self.message に結果を書く"""
        if self.gripper_busy:
            self.message = 'グリッパーは移動中'
            return
        if not self._move.server_is_ready():
            self.message = '/move_action が無い (move_group が起動していない?)。RViz で動かして'
            return
        target = min(GRIPPER_CLOSED, max(0.0, target))
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = GRIPPER_GROUP
        req.num_planning_attempts = 3
        req.allowed_planning_time = 3.0
        req.max_velocity_scaling_factor = 1.0
        req.max_acceleration_scaling_factor = 1.0
        req.start_state.is_diff = True
        req.goal_constraints = [Constraints(joint_constraints=[JointConstraint(
            joint_name=GRIPPER_JOINT, position=float(target), tolerance_above=0.005, tolerance_below=0.005,
            weight=1.0)])]
        goal.planning_options.plan_only = False
        self.gripper_busy = True
        self.message = f'グリッパー -> {target:.2f} rad'

        def on_result(f):
            self.gripper_busy = False
            code = f.result().result.error_code.val
            self.message = 'グリッパー移動完了' if code == MoveItErrorCodes.SUCCESS else \
                f'グリッパー移動に失敗 (MoveItErrorCodes={code}。箱に当たる位置なら RViz の Scene から一度消す)'

        def on_goal(f):
            handle = f.result()
            if not handle.accepted:
                self.gripper_busy = False
                self.message = 'グリッパーの指令が拒否された'
                return
            handle.get_result_async().add_done_callback(on_result)

        self._move.send_goal_async(goal).add_done_callback(on_goal)


def fmt_waypoint(i, wp):
    ee = wp.get('ee')
    pos = '(TF なし)' if not ee else '({:+.3f}, {:+.3f}, {:+.3f})'.format(*ee['position'])
    wait = f'  wait {wp["wait"]:.1f}s' if wp.get('wait') else ''
    return (f'{i + 1:>3}. {wp["name"]:<12} EE {pos}  グリッパー {wp["gripper"]:.2f} rad '
            f'({gripper_width(wp["gripper"]) * 100:.1f} cm){wait}')


class Terminal:
    """端末を 1 文字ずつ読むモードにする。行入力が要るときだけ元に戻す"""

    def __init__(self):
        self.fd = sys.stdin.fileno()
        self.saved = termios.tcgetattr(self.fd)

    def __enter__(self):
        tty.setcbreak(self.fd)
        return self

    def __exit__(self, *_):
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.saved)

    def key(self, timeout):
        r, _, _ = select.select([sys.stdin], [], [], timeout)
        return sys.stdin.read(1) if r else None

    def ask(self, prompt):
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.saved)
        try:
            return input('\n' + prompt).strip()
        finally:
            tty.setcbreak(self.fd)


def status_line(node, rec):
    joints, grip, ee = node.snapshot()
    arm = 'OK' if all(j in joints for j in ARM_JOINTS) else '待機中'
    pos = '---' if ee is None else '({:+.3f}, {:+.3f}, {:+.3f})'.format(*ee[0])
    g = '---' if grip is None else f'{grip:.2f} rad ({gripper_width(grip) * 100:.1f} cm)'
    msg = f'  | {node.message}' if node.message else ''
    return f'\r\033[K[{len(rec["waypoints"])} 点] 関節 {arm}  EE {pos}  グリッパー {g}{msg}'


def main():
    argv = remove_ros_args(sys.argv)[1:]
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('name', help=f'記録名 (保存先 {DEFAULT_DIR}/<name>.yaml) かファイルのパス')
    ap.add_argument('--dir', default=DEFAULT_DIR, help='保存先のディレクトリ')
    ap.add_argument('--append', action='store_true', help='既存の記録に続けて足す')
    ap.add_argument('--overwrite', action='store_true', help='既存の記録を捨てて最初から')
    ap.add_argument('--base-frame', default='link_base')
    ap.add_argument('--tcp-link', default='link_tcp')
    args = ap.parse_args(argv)
    if not sys.stdin.isatty():
        sys.exit('端末から実行して (docker exec -it ...)')

    path = recording_path(args.name, args.dir)
    if os.path.exists(path) and not (args.append or args.overwrite):
        sys.exit(f'{path} はもうある。続けるなら --append、作り直すなら --overwrite')
    if os.path.exists(path) and args.append:
        rec = load_recording(path)
    else:
        rec = new_recording(os.path.splitext(os.path.basename(path))[0], args.base_frame, args.tcp_link)

    rclpy.init()
    node = Recorder(rec.get('base_frame', args.base_frame), rec.get('tcp_link', args.tcp_link))
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()

    print(f'記録先: {path}')
    print(__doc__[__doc__.index('キー:'):__doc__.index('グリッパーのキーは')].rstrip())
    for i, wp in enumerate(rec['waypoints']):
        print(fmt_waypoint(i, wp))

    def save():
        save_recording(rec, path)

    try:
        with Terminal() as term:
            last_draw = 0.0
            while True:
                if time.monotonic() - last_draw > 0.2:
                    sys.stdout.write(status_line(node, rec))
                    sys.stdout.flush()
                    last_draw = time.monotonic()
                k = term.key(0.05)
                if not k:
                    continue
                joints, grip, ee = node.snapshot()
                wps = rec['waypoints']
                if k == ' ':
                    if not all(j in joints for j in ARM_JOINTS):
                        node.message = '/joint_states がまだ来ていない'
                        continue
                    if grip is None:
                        node.message = 'drive_joint が無い (グリッパーなしで起動した?) -> 0 として保存'
                    wp = make_waypoint(next_waypoint_name(rec), joints, grip or 0.0, ee)
                    wps.append(wp)
                    save()
                    node.message = ''
                    print('\r\033[K' + fmt_waypoint(len(wps) - 1, wp))
                elif k == 'o':
                    node.move_gripper(0.0)
                elif k == 'c':
                    node.move_gripper(GRIPPER_CLOSED)
                elif k in '[]' and grip is not None:
                    node.move_gripper(grip + (GRIPPER_STEP if k == ']' else -GRIPPER_STEP))
                elif k == 'u' and wps:
                    wp = wps.pop()
                    save()
                    node.message = f'{wp["name"]} を消した'
                elif k == 'n' and wps:
                    name = term.ask(f'{wps[-1]["name"]} の新しい名前: ')
                    if name and name not in [w['name'] for w in wps]:
                        wps[-1]['name'] = name
                        save()
                        node.message = f'名前を {name} にした'
                    elif name:
                        node.message = f'{name} はもう使われている'
                elif k == 'w' and wps:
                    text = term.ask(f'{wps[-1]["name"]} に着いてから待つ秒数: ')
                    try:
                        sec = float(text)
                        if not math.isfinite(sec) or sec < 0:
                            raise ValueError
                        wps[-1]['wait'] = sec
                        save()
                        node.message = f'wait {sec:.1f}s'
                    except ValueError:
                        node.message = f'"{text}" は秒数ではない'
                elif k == 'p':
                    print('\r\033[K' + ('\n'.join(fmt_waypoint(i, wp) for i, wp in enumerate(wps)) or '(なし)'))
                elif k in ('q', '\x04'):
                    break
    except KeyboardInterrupt:
        pass
    finally:
        print(f'\n{len(rec["waypoints"])} 点を {path} に保存済み')
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
