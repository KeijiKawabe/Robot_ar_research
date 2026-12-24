#!/usr/bin/env python3
"""teach_record.py で記録した姿勢を順に再生する (腕を動かす -> グリッパーを合わせる -> wait 秒待つ)。

  python3 teach_play.py pick_small_box                  # 全部
  python3 teach_play.py pick_small_box --steps 2-4      # 2〜4 番目だけ (名前でも可: --steps grasp-lift)
  python3 teach_play.py pick_small_box --vel 0.3 --dry-run
  make play NAME=pick_small_box ARGS="--steps 2-4"

動かし方:
  - 最初の姿勢へは MoveIt で経路計画して行く (いまどこにいても障害物を避ける)。--no-plan-first で直接
  - 2 つ目以降は、記録した関節角の間を関節空間で滑らかに補間して /execute_trajectory でそのまま流す。
    障害物の判定はしない (教示した通りに動く)。箱をつかむ所など、Planning Scene の箱と重なっていても止まらない
  - 腕とグリッパーは別々に動かす (腕が着いてからグリッパー)

他のスクリプトから使う:
  from teach_play import Player
  player = Player(node)                 # node は spin されている rclpy の Node
  player.play(load_recording(path))
"""
import argparse
import os
import sys
import threading
import time

import rclpy
from builtin_interfaces.msg import Duration
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes, RobotTrajectory
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from teach_core import (ARM_JOINTS, GRIPPER_JOINT, gripper_width, load_recording, recording_path,
                        segment_duration, segment_points, select_steps)

DEFAULT_DIR = os.environ.get('TEACH_DIR', '/home/ros/recordings')
ARM_GROUP = 'xarm7'
JOINT_TOLERANCE = 0.002     # これより近ければ動かさない [rad]


class PlayError(Exception):
    pass


def _duration(t):
    return Duration(sec=int(t), nanosec=int((t - int(t)) * 1e9))


class Player:
    def __init__(self, node, vel=0.6, acc=1.0, gripper_vel=1.0, log=None):
        self.node = node
        self.vel, self.acc, self.gripper_vel = vel, acc, gripper_vel
        self.log = log or (lambda s: node.get_logger().info(s))
        self._joints = {}
        self._lock = threading.Lock()
        node.create_subscription(JointState, '/joint_states', self._on_joints, qos_profile_sensor_data)
        self._execute = ActionClient(node, ExecuteTrajectory, '/execute_trajectory')
        self._move = ActionClient(node, MoveGroup, '/move_action')
        self._active = None      # 実行中のゴール (cancel 用)

    def cancel(self):
        """実行中の動きを止める (Ctrl-C のときなど)"""
        handle = self._active
        if handle is not None:
            self._wait(handle.cancel_goal_async(), 3.0, '停止')

    def _on_joints(self, msg):
        with self._lock:
            for name, pos in zip(msg.name, msg.position):
                self._joints[name] = float(pos)

    def current(self, names, timeout=5.0):
        end = time.monotonic() + timeout
        while True:
            with self._lock:
                if all(n in self._joints for n in names):
                    return [self._joints[n] for n in names]
            if time.monotonic() > end:
                raise PlayError(f'/joint_states に {names} が来ない')
            time.sleep(0.05)

    @staticmethod
    def _wait(future, timeout, what):
        end = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() > end:
                raise PlayError(f'{what}: 応答が無い ({timeout:.0f} 秒)')
            time.sleep(0.01)
        return future.result()

    def wait_for_servers(self, timeout=10.0):
        for name, client in [('/execute_trajectory', self._execute), ('/move_action', self._move)]:
            if not client.wait_for_server(timeout_sec=timeout):
                raise PlayError(f'{name} が使えない (move_group が起動していない?)')

    # ---- 動かす --------------------------------------------------------------
    def move_direct(self, names, goal, max_vel, max_acc, what):
        """いまの関節角 -> goal を補間した軌道をそのまま実行する (経路計画・衝突判定なし)"""
        start = self.current(names)
        duration = segment_duration(start, goal, max_vel, max_acc)
        if duration == 0.0 or max(abs(g - s) for s, g in zip(start, goal)) < JOINT_TOLERANCE:
            return
        traj = JointTrajectory(joint_names=list(names))
        for t, pos, vel, acc in segment_points(start, goal, duration):
            traj.points.append(JointTrajectoryPoint(positions=pos, velocities=vel, accelerations=acc,
                                                    time_from_start=_duration(t)))
        goal_msg = ExecuteTrajectory.Goal(trajectory=RobotTrajectory(joint_trajectory=traj))
        handle = self._wait(self._execute.send_goal_async(goal_msg), 5.0, f'{what} の指令')
        if not handle.accepted:
            raise PlayError(f'{what}: 指令が拒否された')
        self._active = handle    # Ctrl-C で中断されたら残して cancel() で止める
        code = self._wait(handle.get_result_async(), duration + 30.0, what).result.error_code.val
        self._active = None
        if code != MoveItErrorCodes.SUCCESS:
            raise PlayError(f'{what}: 失敗 (MoveItErrorCodes={code})')

    def move_planned(self, joints, what):
        """MoveIt で経路計画して joints (腕) へ行く (障害物を避ける)"""
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = ARM_GROUP
        req.num_planning_attempts = 10
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = 0.3
        req.max_acceleration_scaling_factor = 0.3
        req.start_state.is_diff = True
        req.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=n, position=float(p), tolerance_above=0.002, tolerance_below=0.002,
                            weight=1.0) for n, p in joints.items()])]
        goal.planning_options.plan_only = False
        handle = self._wait(self._move.send_goal_async(goal), 5.0, f'{what} の指令')
        if not handle.accepted:
            raise PlayError(f'{what}: 指令が拒否された')
        self._active = handle    # Ctrl-C で中断されたら残して cancel() で止める
        code = self._wait(handle.get_result_async(), 90.0, what).result.error_code.val
        self._active = None
        if code != MoveItErrorCodes.SUCCESS:
            raise PlayError(f'{what}: 経路計画か実行に失敗 (MoveItErrorCodes={code})。'
                            'Planning Scene の箱と重なる姿勢なら --no-plan-first')

    def play(self, recording, steps=None, plan_first=True, dry_run=False):
        waypoints = select_steps(recording['waypoints'], steps)
        if not waypoints:
            raise PlayError('再生する姿勢が無い')
        if not dry_run:
            self.wait_for_servers()
            self.current(ARM_JOINTS)
        for i, wp in enumerate(waypoints):
            arm = [wp['joints'][j] for j in ARM_JOINTS]
            ee = wp.get('ee')
            pos = '' if not ee else ' EE ({:+.3f}, {:+.3f}, {:+.3f})'.format(*ee['position'])
            self.log(f'[{i + 1}/{len(waypoints)}] {wp["name"]}{pos} グリッパー {wp["gripper"]:.2f} rad '
                     f'({gripper_width(wp["gripper"]) * 100:.1f} cm)')
            if dry_run:
                continue
            if i == 0 and plan_first:
                self.move_planned(wp['joints'], f'{wp["name"]} へ (経路計画)')
            else:
                self.move_direct(ARM_JOINTS, arm, self.vel, self.acc, f'{wp["name"]} へ')
            if GRIPPER_JOINT in self._joints:
                self.move_direct([GRIPPER_JOINT], [wp['gripper']], self.gripper_vel, self.gripper_vel * 4,
                                 f'{wp["name"]} のグリッパー')
            if wp.get('wait'):
                time.sleep(wp['wait'])


def main():
    argv = remove_ros_args(sys.argv)[1:]
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('name', help=f'記録名 ({DEFAULT_DIR}/<name>.yaml) かファイルのパス')
    ap.add_argument('--dir', default=DEFAULT_DIR)
    ap.add_argument('--steps', help="再生する範囲 (例: '2-4', '1,3', 'approach-lift')")
    ap.add_argument('--vel', type=float, default=0.6, help='関節の最大速度 [rad/s]')
    ap.add_argument('--acc', type=float, default=1.0, help='関節の最大加速度 [rad/s^2]')
    ap.add_argument('--gripper-vel', type=float, default=1.0, help='グリッパーの最大速度 [rad/s]')
    ap.add_argument('--no-plan-first', action='store_true', help='最初の姿勢へも経路計画せず直接動かす')
    ap.add_argument('--dry-run', action='store_true', help='動かさずに一覧だけ表示')
    args = ap.parse_args(argv)

    path = recording_path(args.name, args.dir)
    rec = load_recording(path)
    print(f'{path}: {len(rec["waypoints"])} 点')

    rclpy.init()
    node = Node('teach_play')
    player = Player(node, args.vel, args.acc, args.gripper_vel, log=print)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    code = 0
    try:
        player.play(rec, args.steps, plan_first=not args.no_plan_first, dry_run=args.dry_run)
        print('完了')
    except (PlayError, ValueError) as e:
        print(f'失敗: {e}', file=sys.stderr)
        code = 1
    except KeyboardInterrupt:
        print('中断: 止める', file=sys.stderr)
        code = 130
        try:
            player.cancel()
        except PlayError as e:
            print(e, file=sys.stderr)
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
