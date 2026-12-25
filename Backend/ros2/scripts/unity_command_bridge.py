#!/usr/bin/env python3
"""Unity から来るコマンドを MoveIt の動作に変換する。

  /unity/go_home (std_msgs/Empty) -> xArm7 を InitialPose へ MoveIt で計画・実行し、グリッパーも合わせる。
                                     InitialPose = recordings/initial_pose.yaml (make initial-save で記録)。
                                     ファイルが無いときは SRDF の "home" (全関節 0) + グリッパー全開。
  起動時 (go_initial_on_start:=true) にも一度、move_group が使えるようになってから InitialPose へ動く。

MoveIt (move_group) 経由で動かすので、RViz にも Unity にも同じ動きが反映される。

  python3 unity_command_bridge.py --ros-args -p velocity_scaling:=0.5
"""
import os

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from std_msgs.msg import Empty

from teach_core import load_recording

ARM_GROUP = 'xarm7'
ARM_HOME = {f'joint{i}': 0.0 for i in range(1, 8)}
GRIPPER_GROUP = 'xarm_gripper'
GRIPPER_OPEN = {'drive_joint': 0.0}
INITIAL_POSE_PATH = os.path.join(os.environ.get('TEACH_DIR', '/home/ros/recordings'), 'initial_pose.yaml')


def load_initial_pose(path=INITIAL_POSE_PATH):
    """-> (腕の関節角, グリッパーの関節角)。記録が無い・壊れているときは home (全関節 0, 全開)"""
    try:
        wp = load_recording(path)['waypoints'][0]
        return dict(wp['joints']), {'drive_joint': wp['gripper']}
    except (OSError, ValueError, IndexError, KeyError, ImportError) as e:
        if not isinstance(e, FileNotFoundError):
            print(f'[unity_command_bridge] {path} を読めない ({e})。home を使う', flush=True)
        return dict(ARM_HOME), dict(GRIPPER_OPEN)


class UnityCommandBridge(Node):
    def __init__(self):
        super().__init__('unity_command_bridge')
        self._vel = self.declare_parameter('velocity_scaling', 0.5).value
        self._acc = self.declare_parameter('acceleration_scaling', 0.5).value
        self._open_gripper = self.declare_parameter('open_gripper', True).value
        self._client = ActionClient(self, MoveGroup, '/move_action')
        self._busy = False
        self.create_subscription(Empty, '/unity/go_home', self._on_go_home, 10)
        self.get_logger().info('/unity/go_home を待機中')
        self._startup_timer = None
        if self.declare_parameter('go_initial_on_start', True).value:
            self._startup_timer = self.create_timer(1.0, self._on_startup)

    def _on_startup(self):
        if not self._client.server_is_ready():
            return
        self._startup_timer.cancel()
        self.get_logger().info('起動時の InitialPose へ移動')
        self._on_go_home(None)

    def _on_go_home(self, _msg):
        if self._busy:
            self.get_logger().warn('移動中なので go_home を無視')
            return
        if not self._client.server_is_ready():
            self.get_logger().error('/move_action が使えない (move_group が起動していない?)')
            return
        self._busy = True
        self.get_logger().info(f'InitialPose へ移動 ({INITIAL_POSE_PATH})')
        arm, gripper = load_initial_pose()
        steps = [(ARM_GROUP, arm)]
        if self._open_gripper:
            steps.append((GRIPPER_GROUP, gripper))
        self._run_steps(steps)

    def _run_steps(self, steps):
        if not steps:
            self._busy = False
            self.get_logger().info('InitialPose へ移動完了')
            return
        group, joints = steps[0]
        future = self._client.send_goal_async(self._make_goal(group, joints))
        future.add_done_callback(lambda f: self._on_goal_response(f, group, steps[1:]))

    def _on_goal_response(self, future, group, rest):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().error(f'{group}: ゴールが拒否された')
            self._busy = False
            return
        handle.get_result_async().add_done_callback(lambda f: self._on_result(f, group, rest))

    def _on_result(self, future, group, rest):
        code = future.result().result.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            self.get_logger().error(f'{group}: 失敗 (MoveItErrorCodes={code})')
            self._busy = False
            return
        self._run_steps(rest)

    def _make_goal(self, group, joints):
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = group
        req.num_planning_attempts = 5
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = self._vel
        req.max_acceleration_scaling_factor = self._acc
        req.start_state.is_diff = True  # 現在の状態から計画
        req.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=pos,
                            tolerance_above=0.001, tolerance_below=0.001, weight=1.0)
            for name, pos in joints.items()
        ])]
        goal.planning_options.plan_only = False
        return goal


def main():
    rclpy.init()
    node = UnityCommandBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
