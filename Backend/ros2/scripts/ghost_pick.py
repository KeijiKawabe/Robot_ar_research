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
    CollisionObject,
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
    PlanningScene,
    PlanningSceneComponents as Parts,
)
from shape_msgs.msg import SolidPrimitive

import pick_place as pp
import scenario
from pick_place import PickError

JOINTS = pp.ARM_JOINTS + [pp.GRIPPER_JOINT]
IMAGE_TIMEOUT = 1.5  # 新しい画像がこの秒数届かなければ、計画・実行に使わない
# いつも避ける机。根元 (link_base) と、机に置いた箱には触れない位置と高さにする
DESK = ('obstacle/desk', [1.0, 1.6, 0.04], [0.65, 0.0, -0.025], [0, 0, 0, 1])
# 指を開く目標 (drive_joint [rad]、820 パルス)。実機の指は開いても 839 で止まることがあり、
# 850 を目標にすると、計画との差が許容 (10 パルス) を超えて止まる。
GRIPPER_OPEN = 0.03
IMAGE_DELAY = 0.5  # 撮影から箱の位置が届くまでの遅れの見込み [s]


class NoPath(PickError):
    """MoveIt が経路を見つけられない (通信や状態の異常は含まない)"""


class AskRoute(Exception):
    """動かさずに終わり、通り道をユーザーに聞く"""


def check_pose(before, now):
    if not math.dist(before['position'], now['position']) <= 0.005 or before['size'] != now['size']:
        raise PickError('箱の位置または大きさが変わりました')
    angle = pp.norm_angle(pp.q_yaw(before['orientation']) - pp.q_yaw(now['orientation']))
    if not abs(angle) <= 0.09:
        raise PickError('箱の向きが変わりました')


def check_joints(before, now):
    for name, q in before.items():
        if not abs(now[name] - q) <= 0.01:
            raise PickError(f'関節角がプレビューと一致しません ({name}: 予定 {q:.3f}、実際 {now[name]:.3f})')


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

    def __init__(self, node, oid, ignore=(), route=None, obstacle=None, leg='carry'):
        """ignore: 無いものとして計画する障害物。route: leg の途中で obstacle のどちら側を通るか"""
        self.node = node
        self.route = route
        self.obstacle = obstacle
        self.route_leg = leg
        self.legs = []  # (始まる時刻, 'approach' | 'carry' | 'return')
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
        self.ignored = [
            CollisionObject(id=o['id'], operation=CollisionObject.REMOVE) for o in ignore
        ]
        for o in self.ignored:
            o.header.frame_id = 'link_base'
        self.diff.world.collision_objects = list(self.ignored)

    def leg_at(self, t):
        return [name for start, name in self.legs if start <= t][-1]

    def leg(self, name, z, hang, load_radius, angles):
        """区間の始まり。通り道の指示があるのがこの区間なら、先に経由点まで動く。"""
        self.legs.append((self.elapsed, name))
        if not self.route or name != self.route_leg:
            return
        for gap in scenario.GAPS:
            p = scenario.waypoint(self.route, self.obstacle, load_radius, z, hang, gap)
            for angle in angles:
                goal = self.node._pose_constraints('link_base', p, pp.gripper_down(angle))
                if self.move(pp.ARM_GROUP, goal):
                    return
        raise NoPath('経由点へ行けません')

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
            raise NoPath(f'{group} の計画に失敗')

    def above(self, p, options):
        for relative, width, angle in options:
            rot = pp.gripper_down(angle)
            if self.move(pp.ARM_GROUP, self.node._pose_constraints('link_base', p, rot)):
                return relative, width, rot
        raise NoPath('箱の上への経路がありません')

    def vertical(self, p, low, rot, down):
        x, y, top = p
        target = [x, y, low if down else top]
        if not self.move(
            pp.ARM_GROUP, self.node._pose_constraints('link_base', target, rot), (x, y, low, top, rot)
        ):
            raise NoPath('上下移動の経路がありません')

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
        self.joints({pp.GRIPPER_JOINT: GRIPPER_OPEN})
        p = [center[0], center[1], center[2] + size[2] / 2 + n.approach]
        radius = math.hypot(size[0], size[1]) / 2
        self.leg('approach', p[2], 0.0, 0.0, [yaw + a for a, _ in candidates])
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
        self.load = item
        self.touch(False)
        self.vertical(p, z, rot, False)
        x, y, base = map(float, target['position'])
        angle = pp.q_yaw(target.get('orientation') or [0, 0, 0, 1])
        p = [x, y, base + size[2] + n.approach]
        low = base + z - center[2] + size[2] / 2 + n.place_clearance
        hang = z - (center[2] - size[2] / 2)
        turns = [angle + rel + a for a in (0, math.pi)]
        self.leg('carry', p[2], hang, radius, [yaw + rel, *turns])
        _, _, rot = self.above(p, [(0, 0, a) for a in turns])
        self.vertical(p, low, rot, True)
        self.joints({pp.GRIPPER_JOINT: GRIPPER_OPEN})
        self.steps.append(('detach', None))
        self.held = False
        self.sample()
        placed = copy.deepcopy(obj)
        placed.header.frame_id = 'link_base'
        placed.pose = pp.make_pose(
            [x, y, base + size[2] / 2], [0, 0, math.sin(angle / 2), math.cos(angle / 2)]
        )
        self.diff.robot_state.attached_collision_objects = []
        self.diff.world.collision_objects = [*self.ignored, placed]
        self.touch(True)
        self.vertical(p, low, rot, False)
        self.touch(False)
        self.leg('return', p[2], 0.0, 0.0, turns)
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
        self.shown = ''  # 衝突を見せたままのプレビューの token
        self.collided = None  # 直前に見せた衝突: 箱、置き場所、障害物、区間
        self.scenario = scenario.load(os.getenv('SCENARIO') or scenario.NONE)
        self.switching = ''
        self.answered = None  # 最後に処理した切り替えの返事
        super().__init__()
        self.obstacle_pub = self.create_publisher(String, '/scene/obstacles', 1)
        # ROS-TCP では後から接続した Quest に保持値が届かないため、繰り返し送る。
        self.create_timer(1.0, self.publish_obstacles)
        self.scenario_pub = self.create_publisher(String, '/scenario/status', 10)
        self.create_subscription(String, '/scenario/select', self.select, 10)
        self.record_scenario()
        self.preview = self.create_publisher(String, '/ghost/preview', 1)
        self.create_subscription(String, '/ghost/decision', self.decision, 10)
        self.create_subscription(String, '/unity/scene/objects', self.observe, 1)

    @property
    def obstacles(self):
        return self.scenario['obstacles']

    def publish_obstacles(self):
        text = json.dumps(dict(frame_id='link_base', obstacles=self.obstacles), ensure_ascii=False)
        self.obstacle_pub.publish(String(data=text))

    def record_scenario(self):
        """-> 記録できなければ警告文"""
        try:
            scenario.record(self.scenario['name'])
        except OSError as exc:
            self.get_logger().error(f'シナリオの記録に失敗: {exc}')
            return '\n注意: 切り替えの時刻を記録できませんでした'
        return ''

    def answer(self, request, ok, message, switched=False):
        items = []
        for name in scenario.names():
            try:
                items.append(dict(name=name, label=scenario.load(name)['label']))
            except Exception as exc:  # 1 つのファイルの書き間違いで、一覧ごと止めない
                items.append(dict(name=name, label=f'読めません: {exc}'))
        reply = dict(id=request['id'], ok=ok, message=message, current=self.scenario['name'], scenarios=items)
        self.answered = reply
        self.scenario_pub.publish(String(data=json.dumps(dict(reply, switched=switched), ensure_ascii=False)))

    def select(self, msg):
        """PC からのシナリオの切り替え。名前が空なら、いまのシナリオと一覧を返す。"""
        try:
            request = json.loads(msg.data)
            request['id'], name = str(request['id']), str(request['name'])
        except (ValueError, KeyError, TypeError):
            return
        if self.answered and self.answered['id'] == request['id']:
            self.scenario_pub.publish(String(data=json.dumps(self.answered, ensure_ascii=False)))
            return
        if not name:
            self.answer(request, True, f'いまのシナリオ: {self.scenario["name"]}（{self.scenario["label"]}）')
            return
        with self._lock:
            if self._busy:
                busy = True
            else:
                busy, self._busy = False, True
        if busy:
            if self.switching != request['id']:  # 送り直しなら、終わったときの返事を待たせる
                self.answer(request, False, 'Ghost の表示中か、アームの動作中です。終わってから切り替えてください')
            return
        self.switching = request['id']
        threading.Thread(target=self.switch, args=(request, name), daemon=True).start()

    def switch(self, request, name):
        try:
            new = scenario.load(name)
            old = [
                o.id for o in self._scene(Parts.WORLD_OBJECT_NAMES).world.collision_objects
                if o.id.startswith('obstacle/')
            ]
            if old:
                removal = PlanningScene()
                for key in old:
                    item = CollisionObject(id=key, operation=CollisionObject.REMOVE)
                    item.header.frame_id = 'link_base'
                    removal.world.collision_objects.append(item)
                self._apply(removal, '前の障害物の削除')
            # 前のシナリオの場面と、答えを待っている質問を残さない。
            if self.shown:
                self.preview.publish(String(data=json.dumps(dict(token=self.shown, done=True))))
            self.shown = ''
            self.collided = None
            self.scenario = new
            self.publish_obstacles()
            warning = self.record_scenario()
        except Exception as exc:
            self.get_logger().error(f'シナリオの切り替えに失敗: {exc!r}')
            self.answer(request, False, f'切り替えられません: {exc}')
        else:
            self.get_logger().info(f'シナリオ: {name}')
            self.answer(request, True, f'切り替えました: {name}（{new["label"]}）{warning}', switched=True)
        finally:
            self._busy = False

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

    def set_boxes(self, items, what):
        """直方体を MoveIt に登録する。items: [(id, 大きさ, 中心, 向き)]"""
        scene = PlanningScene()
        for key, size, position, orientation in items:
            item = CollisionObject(id=key, operation=CollisionObject.ADD)
            item.header.frame_id = 'link_base'
            item.primitives = [
                SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(v) for v in size])
            ]
            item.primitive_poses = [pp.make_pose([0, 0, 0], [0, 0, 0, 1])]
            item.pose = pp.make_pose(position, orientation)
            scene.world.collision_objects.append(item)
        self._apply(scene, what)

    def collision(self, plan):
        """計画した動きが最初に障害物へ当たる時点。当たらなければ None"""
        known = {o['id']: o for o in self.obstacles}
        frames = list(scenario.interpolate(plan.frames))
        for i in range(0, len(frames), 8):  # ROS の待ち行列 (10 件) を超えると応答が失われる
            pending = []
            for frame in frames[i : i + 8]:
                request = pp.GetStateValidity.Request()
                state = request.robot_state
                state.is_diff = True
                state.joint_state.name = JOINTS
                state.joint_state.position = [float(q) for q in frame['q']]
                if frame['held']:
                    state.attached_collision_objects = [plan.load]
                pending.append((frame, self._validity.call_async(request)))
            for frame, future in pending:
                for c in self._wait(future, 5, '衝突の確認').contacts:
                    pair = [c.contact_body_1, c.contact_body_2]
                    hit = [b for b in pair if b in known]
                    if hit:
                        return dict(
                            frame,
                            obstacle=known[hit[0]],
                            position=[c.position.x, c.position.y, c.position.z],
                        )
        return None

    def make_plan(self, req, oid, before, target):
        """-> (計画, 衝突)。最初は障害物を無視し、通り道の指示があるときは避ける。"""
        route = req.get('route')
        if route and not self.obstacles:
            raise PickError('通り道を直す動きがありません')
        for o in self.obstacles:
            if scenario.overlaps(o, before[oid]['position'], 0.06):
                raise PickError(f'箱が{o["label"]}と重なっています。箱を動かしてください')
            if scenario.overlaps(o, target['position'], 0.06):
                raise PickError(f'置き場所が{o["label"]}と重なっています')
        # カメラの箱 (unity/) とは別の id なので、scene_sync.py はこの障害物に触らない。
        self.set_boxes([
            (o['id'], o['size'], o['position'], [0, 0, math.sin(o['yaw'] / 2), math.cos(o['yaw'] / 2)])
            for o in self.obstacles
        ] + [DESK], '机と障害物の登録')
        if not self.obstacles:
            plan = Plan(self, oid)
            plan.build(target)
            return plan, None
        if not route:
            plan = Plan(self, oid, ignore=self.obstacles)
            plan.build(target)
            return plan, self.collision(plan)
        if route not in scenario.ROUTES:
            raise PickError(f'分からない通り道です: {route}')
        last = self.collided
        if not last or last['oid'] != oid or last['target'] != target:
            raise PickError('修正する動きがありません。もう一度運ぶ指示をしてください')
        plan = Plan(self, oid, route=route, obstacle=last['obstacle'], leg=last['leg'])
        try:
            plan.build(target)
        except NoPath as exc:
            self.get_logger().warn(f'通り道 {route}: {exc}')
            plan = None
        if not plan or self.collision(plan):
            raise AskRoute(f'{scenario.ROUTES[route]}は通れません。別の通り道を教えてください')
        return plan, None

    def show_collision(self, plan, hit, oid, target):
        """衝突の瞬間まで見せて、通り道を聞く。この軌道は承認も実行もできない。"""
        gate = Approval(float('inf'))
        self.approval = gate
        self.collided = dict(
            oid=oid, target=target, obstacle=hit['obstacle'], leg=plan.leg_at(hit['t'])
        )
        self.shown = gate.token
        self.preview.publish(String(data=json.dumps(dict(
            token=gate.token, real=self.real, frames=scenario.cut(plan.frames, hit), box=plan.box,
            id=oid, pattern=self.scenario['pattern'], contact=hit['position'],
        ), allow_nan=False)))
        # Ghost が当たるのを見てから質問が出るように、再生が終わるまで待つ。
        if gate.event.wait(hit['t'] + 0.5):
            raise PickError('プレビューを中止しました')
        raise AskRoute(self.scenario['question'])

    def _run(self, req):
        self._req = req
        token = ''
        asking = False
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
            if not self.real:
                # 前回の Simulation で動いたのは MoveIt の箱だけ。実物の (カメラの) 位置に戻す。
                self.set_boxes([
                    ('unity/' + k, b['size'], b['position'], b.get('orientation') or [0, 0, 0, 1])
                    for k, b in before.items()
                ], '箱の位置合わせ')
            plan, hit = self.make_plan(req, oid, before, target)
            self._say('preview', 'カメラを再確認中')
            self.verify(plan, before, target)
            if hit:
                self.show_collision(plan, hit, oid, target)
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
            self.collided = None
        except AskRoute as question:
            asking = True
            self._say('needs_route', str(question))
        except Exception as exc:
            self.get_logger().error(f'Ghost: {exc!r}')
            self._say('failed', str(exc))
        finally:
            self.approval = None
            # 聞いている間は衝突の場面を残し、答えで動きが決まったら消す。
            for old in [token] + ([] if asking else [self.shown]):
                if old:
                    self.preview.publish(String(data=json.dumps(dict(token=old, done=True))))
            if not asking:
                self.shown = ''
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
                        # 予定どおり開いていなければ、箱へ下りる前に止める
                        self._wait_for_gripper_position(GRIPPER_OPEN)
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
