"""GhostAR: plan a complete transfer on private MoveIt scene diffs, then await Quest."""
import copy
import json
import math
import os
import threading
import time
import uuid

import rclpy
from std_msgs.msg import String
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    AttachedCollisionObject,
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
    PlanningScene,
    PlanningSceneComponents as Parts,
)
from shape_msgs.msg import SolidPrimitive

import pick_place as pp
from pick_place import PickError

JOINTS = pp.ARM_JOINTS + [pp.GRIPPER_JOINT]
IMAGE_TIMEOUT = 1.5  # 新しい画像がこの秒数届かなければ、計画・実行に使わない
IMAGE_DELAY = 0.5  # 撮影から箱の位置が届くまでの遅れの見込み [s]


def check_pose(before, now):
    if not math.dist(before['position'], now['position']) <= 0.005 or before['size'] != now['size']:
        raise PickError('箱の位置または大きさが変わりました')
    angle = pp.norm_angle(pp.q_yaw(before['orientation']) - pp.q_yaw(now['orientation']))
    if not abs(angle) <= 0.09:
        raise PickError('箱の向きが変わりました')


def check_joints(before, now):
    if any(not abs(now[name] - q) <= 0.01 for name, q in before.items()):
        raise PickError('関節角がプレビューと一致しません')


class Approval:
    def __init__(self, duration):
        self.token = uuid.uuid4().hex
        self.ready = time.monotonic() + duration
        self.deadline = self.ready + 45
        self.event = threading.Event()
        self.confirmed = False

    def receive(self, msg):
        if self.event.is_set() or msg.get('token') != self.token:
            return
        if msg.get('action') == 'cancel':
            self.event.set()
        elif msg.get('action') == 'confirm' and self.ready <= time.monotonic() < self.deadline:
            self.confirmed = True
            self.event.set()


class Plan:
    """Only plan_only requests. No scene writes, action execution or recovery here."""

    def __init__(self, node, oid):
        self.node = node
        self.sid = 'unity/' + oid
        self.start = node.joints()
        self.q = self.start.copy()
        self.steps = []
        self.frames = []
        self.elapsed = 0.0
        self.held = False
        self.sample()
        self.diff = PlanningScene(is_diff=True)
        self.diff.robot_state.is_diff = True
        self.diff.allowed_collision_matrix = node._scene(
            Parts.ALLOWED_COLLISION_MATRIX
        ).allowed_collision_matrix

    def sample(self):
        self.frames.append(dict(t=self.elapsed, q=[self.q[n] for n in JOINTS], held=self.held))

    def move(self, group, constraints, vertical=None):
        goal = MoveGroup.Goal()
        goal.planning_options.plan_only = True
        goal.planning_options.planning_scene_diff = self.diff
        r = goal.request
        r.start_state.is_diff = True
        r.start_state.joint_state.name = JOINTS
        r.start_state.joint_state.position = [self.q[n] for n in JOINTS]
        r.group_name = group
        r.num_planning_attempts = 3
        r.allowed_planning_time = self.node.planning_time
        r.max_velocity_scaling_factor = self.node.vel
        r.max_acceleration_scaling_factor = self.node.acc
        if constraints.position_constraints:
            request = pp.GetPositionIK.Request()
            ik = request.ik_request
            ik.group_name = pp.ARM_GROUP
            ik.ik_link_name = pp.TCP_LINK
            ik.robot_state = r.start_state
            ik.pose_stamped.header.frame_id = 'link_base'
            ik.pose_stamped.pose = constraints.position_constraints[0].constraint_region.primitive_poses[0]
            ik.pose_stamped.pose.orientation = constraints.orientation_constraints[0].orientation
            ik.timeout.sec = 1
            sol = self.node._wait(self.node._ik.call_async(request), 3, 'IK')
            if sol.error_code.val != MoveItErrorCodes.SUCCESS:
                return False
            state = sol.solution.joint_state
            constraints = Constraints(
                joint_constraints=[
                    JointConstraint(
                        joint_name=k,
                        position=float(v),
                        tolerance_above=0.0001,
                        tolerance_below=0.0001,
                        weight=1.0,
                    )
                    for k, v in zip(state.name, state.position)
                    if k in pp.ARM_JOINTS
                ]
            )
        r.goal_constraints = [constraints]
        if vertical:
            # Keep the TCP in a narrow column on approach and withdrawal.
            x, y, z, top, rot = vertical
            path = self.node._pose_constraints('link_base', [x, y, (z + top) / 2], rot)
            region = path.position_constraints[0].constraint_region
            region.primitives = [
                SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.020, 0.020, top - z + 0.016])
            ]
            for axis in 'xyz':
                setattr(path.orientation_constraints[0], 'absolute_' + axis + '_axis_tolerance', 0.05)
            r.path_constraints = path
        wait = self.node._wait
        handle = wait(self.node._move.send_goal_async(goal), 5, 'Ghost 計画')
        if not handle.accepted:
            raise PickError('MoveIt が計画を拒否しました')
        result = wait(handle.get_result_async(), 25, 'Ghost 計画').result
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            return False
        trajectory = result.planned_trajectory
        jt = trajectory.joint_trajectory
        # A stored plan starts on approval, never at the planning timestamp.
        jt.header.stamp.sec = jt.header.stamp.nanosec = 0
        if not jt.points:
            return False
        names = list(jt.joint_names)
        if set(names) != set(pp.ARM_JOINTS if group == pp.ARM_GROUP else [pp.GRIPPER_JOINT]):
            raise PickError(f'予期しない関節: {names}')
        check_joints(dict(zip(names, jt.points[0].positions)), self.q)
        begin = self.elapsed
        for point in jt.points:
            dt = point.time_from_start
            self.elapsed = begin + dt.sec + dt.nanosec * 1e-9
            self.q.update(zip(names, point.positions))
            self.sample()
        self.steps.append(('move', trajectory))
        return True

    def joints(self, values):
        if all(abs(self.q[k] - v) < 0.002 for k, v in values.items()):
            return
        group = pp.GRIPPER_GROUP if pp.GRIPPER_JOINT in values else pp.ARM_GROUP
        constraints = Constraints(
            joint_constraints=[
                JointConstraint(
                    joint_name=k,
                    position=float(v),
                    tolerance_above=0.001,
                    tolerance_below=0.001,
                    weight=1.0,
                )
                for k, v in values.items()
            ]
        )
        if not self.move(group, constraints):
            raise PickError(f'{group} の計画に失敗')

    def above(self, p, options):
        for relative, width, angle in options:
            rot = pp.gripper_down(angle)
            if self.move(pp.ARM_GROUP, self.node._pose_constraints('link_base', p, rot)):
                return relative, width, rot
        raise PickError('箱の上への経路がありません')

    def vertical(self, p, low, rot, down):
        x, y, top = p
        target = [x, y, low if down else top]
        if not self.move(
            pp.ARM_GROUP, self.node._pose_constraints('link_base', target, rot), (x, y, low, top, rot)
        ):
            raise PickError('上下移動の経路がありません')

    def touch(self, allow):
        self.node._set_touch(self.diff.allowed_collision_matrix, self.sid, allow)
        self.steps.append(('touch', allow))

    def build(self, target):
        n = self.node
        frame, center, size, candidates, z, grip_joint, yaw = n._grasp_geometry(self.sid)
        if frame != 'link_base':
            tf = n._tf.lookup_transform('link_base', frame, rclpy.time.Time()).transform
            t = tf.translation
            if math.hypot(t.x, t.y, t.z) > 1e-6 or abs(tf.rotation.w) < 0.999999:
                raise PickError('link_base 座標が必要です')
        self.box = dict(
            position=center,
            size=size,
            yaw=yaw,
            orientation=[0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)],
        )
        self.joints({pp.GRIPPER_JOINT: 0.0})
        p = [center[0], center[1], center[2] + size[2] / 2 + n.approach]
        rel, width, rot = self.above(p, [(a, w, yaw + a) for a, w in candidates])
        self.steps.append(('open', width))
        self.touch(True)
        self.vertical(p, z, rot, True)
        # プレビューと承認後の実行で同じ目標を使い、実行中は記録を読み直さない。
        if grip_joint is None:
            grip_joint = pp.gripper_joint_for_width(width, n.max_width)
        self.joints({pp.GRIPPER_JOINT: grip_joint})
        self.steps.append(('attach', grip_joint))
        self.held = True
        self.sample()
        # TCP points down. Express the grasped box in its local frame.
        item = AttachedCollisionObject(link_name=pp.TCP_LINK, touch_links=pp.GRIPPER_LINKS)
        obj = item.object
        obj.id = self.sid
        obj.header.frame_id = pp.TCP_LINK
        obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=size)]
        obj.primitive_poses = [pp.make_pose([0, 0, 0], [0, 0, 0, 1])]
        obj.pose = pp.make_pose([0, 0, z - center[2]], pp.gripper_down(rel))
        self.diff.robot_state.attached_collision_objects = [item]
        self.touch(False)
        self.vertical(p, z, rot, False)
        x, y, base = map(float, target['position'])
        angle = pp.q_yaw(target.get('orientation') or [0, 0, 0, 1])
        p = [x, y, base + size[2] + n.approach]
        low = base + z - center[2] + size[2] / 2 + n.place_clearance
        _, _, rot = self.above(p, [(0, 0, angle + rel + a) for a in (0, math.pi)])
        self.vertical(p, low, rot, True)
        self.joints({pp.GRIPPER_JOINT: 0.0})
        self.steps.append(('detach', None))
        self.held = False
        self.sample()
        placed = copy.deepcopy(obj)
        placed.header.frame_id = 'link_base'
        placed.pose = pp.make_pose(
            [x, y, base + size[2] / 2], [0, 0, math.sin(angle / 2), math.cos(angle / 2)]
        )
        self.diff.robot_state.attached_collision_objects = []
        self.diff.world.collision_objects = [placed]
        self.touch(True)
        self.vertical(p, low, rot, False)
        self.touch(False)
        if n.home_after_place:
            self.joints(pp.load_initial_pose()[0])


class GhostPick(pp.PickPlace):
    def __init__(self):
        self.approval = None
        self.camera = None
        self.image_stamp = None
        self.image_time = float('-inf')
        self.fault = False
        self.seen = {}
        self.robot_time = 0.0
        self.real = bool(os.getenv('ROBOT_IP'))
        super().__init__()
        self.preview = self.create_publisher(String, '/ghost/preview', 1)
        self.create_subscription(String, '/ghost/decision', self.decision, 10)
        self.create_subscription(String, '/unity/scene/objects', self.observe, 1)

    def _on_joint_states(self, msg):
        super()._on_joint_states(msg)
        self.seen.update(dict.fromkeys(msg.name, time.monotonic()))

    def _on_robot_states(self, msg):
        super()._on_robot_states(msg)
        self.robot_time = time.monotonic()

    def joints(self):
        if any(time.monotonic() - self.seen.get(k, 0) > 1 for k in JOINTS):
            raise PickError('最新の関節角が必要です')
        return {k: self._joints[k] for k in JOINTS}

    def observe(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            self.camera = None
            return
        self.camera = data
        # RealSense の時刻は PC の時計とずれて未来になることがあるので、差は取らず、
        # 値が変わった (新しい画像が届いた) 時刻を PC 側で記録する。最初の1件は古い保持値かもしれない。
        stamp = data.get('image_stamp')
        if stamp is not None and stamp != self.image_stamp:
            if self.image_stamp is not None:
                self.image_time = time.monotonic()
            self.image_stamp = stamp

    def boxes(self):
        data = self.camera
        if (
            not data
            or data.get('frame_id') != 'link_base'
            or data.get('image_stamp') is None
            or time.monotonic() - self.image_time >= IMAGE_TIMEOUT
        ):
            raise PickError('RealSense の最新画像を確認できません')
        boxes = {o['id']: o for o in data['objects']}
        if not boxes or set(boxes) != set(data.get('observed_ids', [])):
            raise PickError('全ての箱が見えるようにしてください')
        return boxes

    def decision(self, msg):
        pending = self.approval
        if pending:
            try:
                value = json.loads(msg.data)
                if isinstance(value, dict):
                    pending.receive(value)
            except ValueError:
                pass

    def target(self, req):
        if req.get('place_id'):
            frame, target = self._targets[req['place_id']]
            if frame != 'link_base':
                raise PickError('置き場所は link_base 基準で指定してください')
            return target
        if not req.get('place'):
            raise PickError('GhostAR では置き場所も指定してください')
        return req['place']

    def ready(self):
        if self.real:
            if not self._robot or time.monotonic() - self.robot_time > 1 or not self._robot_ok():
                raise PickError('実機の状態を確認してください。自動復帰は行いません')
        elif self._robot is not None:
            raise PickError('Simulation 中に実機を検出しました')

    def verify(self, plan, before, target):
        current = self.boxes()
        if before.keys() != current.keys() or target != self.target(self._req):
            raise PickError('箱または置き場所が変わりました')
        for key in current:
            check_pose(before[key], current[key])
        check_pose(plan.box, current[self._req['object_id']])
        check_joints(plan.start, self.joints())
        self.ready()
        if self._scene(Parts.ROBOT_STATE_ATTACHED_OBJECTS).robot_state.attached_collision_objects:
            raise PickError('把持状態が変わりました')

    def _run(self, req):
        self._req = req
        token = ''
        try:
            if self.fault:
                raise PickError('前回の軌道実行が失敗しました。実機と把持状態の確認が必要です')
            if req.get('action') not in (None, 'pick') or self._held:
                raise PickError('GhostAR は箱と置き場所を指定した Pick & Place 専用です')
            if not self.preview.get_subscription_count():
                raise PickError('Quest の MangAR を接続してください')
            self._say('preview', 'Ghost 軌道を計画中')
            self.ready()
            before = self.boxes()
            oid = req['object_id']
            target = copy.deepcopy(self.target(req))
            if oid not in before or not all(math.isfinite(float(x)) for x in target['position']):
                raise PickError('箱または置き場所が無効です')
            if self._scene(Parts.ROBOT_STATE_ATTACHED_OBJECTS).robot_state.attached_collision_objects:
                raise PickError('把持中の物体があります')
            plan = Plan(self, oid)
            plan.build(target)
            self._say('preview', 'カメラを再確認中')
            self.verify(plan, before, target)
            gate = Approval(plan.elapsed)
            token = gate.token
            self.approval = gate
            payload = dict(token=token, real=self.real, frames=plan.frames, box=plan.box, id=oid)
            self.preview.publish(String(data=json.dumps(payload, allow_nan=False)))
            self._say('awaiting_confirmation', 'Quest で軌道を確認してください')
            if (
                not gate.event.wait(plan.elapsed + 45)
                or not gate.confirmed
                or time.monotonic() >= gate.deadline
            ):
                raise PickError('プレビューを中止しました（取消または時間切れ）')
            self.approval = None
            self.verify(plan, before, target)
            if time.monotonic() >= gate.deadline:
                raise PickError('承認の期限が過ぎました')
            self.fault = True
            self.execute_plan(plan)
            if self.real:
                self._say('verifying', 'RealSense で配置を確認中')
                deadline = time.monotonic() + 5
                after = time.monotonic() + IMAGE_DELAY  # 動作中に撮った画像を使わない
                while time.monotonic() < deadline:
                    time.sleep(0.1)
                    if self.image_time <= after:
                        continue
                    try:
                        boxes = self.boxes()
                    except PickError:
                        continue
                    if (
                        oid in boxes
                        and math.dist(boxes[oid]['position'][:2], target['position'][:2]) <= 0.015
                    ):
                        break
                else:
                    raise PickError('軌道実行済み。配置を確認できません。実物を確認してください')
            self.fault = False
            self._say('succeeded', '承認済みの軌道を実行しました')
        except Exception as exc:
            self.get_logger().error(f'Ghost: {exc!r}')
            self._say('failed', str(exc))
        finally:
            self.approval = None
            if token:
                self.preview.publish(String(data=json.dumps(dict(token=token, done=True))))
            self._busy = False

    def execute_plan(self, plan):
        touching = False
        try:
            for op, arg in plan.steps:
                self.ready()
                if op == 'touch':
                    self._allow_touch(plan.sid, arg)
                    touching = arg
                elif op == 'open':
                    if self.real:
                        if not self._gripper_position.wait_for_service(timeout_sec=2.0):
                            raise PickError('グリッパーが応答しません')
                        opening = self._read_opening()
                        if opening <= arg:
                            raise PickError('指の開きが不足しています')
                elif op == 'attach':
                    if self.real:
                        self._wait_for_gripper_position(arg)
                    self._attach(plan.sid)
                    self._held = dict(scene_id=plan.sid, id=self._req['object_id'])
                elif op == 'detach':
                    if self.real and self._read_opening() < self.max_width * 0.85:
                        raise PickError('指が開いていません')
                    self._detach(plan.sid)
                    self._held = None
                elif op == 'move':
                    jt = arg.joint_trajectory
                    check_joints(dict(zip(jt.joint_names, jt.points[0].positions)), self.joints())
                    self._say('moving', '承認済みの軌道を実行中')
                    goal = ExecuteTrajectory.Goal(trajectory=arg)
                    h = self._wait(self._execute.send_goal_async(goal), 5, '承認済み軌道')
                    if not h.accepted:
                        raise PickError('実行が拒否されました')
                    result = self._wait(h.get_result_async(), 60, '実行結果')
                    if result.result.error_code.val != MoveItErrorCodes.SUCCESS:
                        raise PickError(f'実行失敗: {result.result.error_code.val}')
        finally:
            if touching:
                self._allow_touch(plan.sid, False)


if __name__ == '__main__':
    rclpy.init()
    node = GhostPick()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
