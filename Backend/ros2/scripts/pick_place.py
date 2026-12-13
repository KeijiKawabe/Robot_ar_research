#!/usr/bin/env python3
"""/pick/request を受けて、MoveIt で xArm7 (グリッパー付き) に箱を Pick & Place させる。

入力 (std_msgs/String の JSON):
  /pick/request         {"request_id", "object_id", "planning_scene_id", "place_id", "source"}
      object_id          箱の id (Unity の Object Id)。Planning Scene 上は "unity/<id>"
      place_id           置き場所の id (/scene/place_targets)。null なら持ち上げたところで止まる
      "action": "release" を付けると、いま持っている箱をその場で離す (object_id 不要)
  /scene/place_targets  置き場所の一覧 (place_targets.py が出す)

出力:
  /pick/status          {"request_id", "object_id", "state", "message"}
      state: accepted -> planning -> moving -> grasping -> lifting -> (placing) -> succeeded
             失敗したら failed (message に理由)

流れ:
  1. Planning Scene から箱の位置とサイズを読む (Unity -> scene_sync.py が入れたもの)
  2. グリッパーを開き、箱の真上 (approach_height) へ移動              [MoveGroup: 経路計画]
  3. 箱とグリッパーの接触だけ許可して、まっすぐ下ろす                 [直線補間]
  4. グリッパーを箱の幅まで閉じ、箱を link_tcp に attach して持ち上げる
  5. place_id があれば置き場所の真上へ移動 -> 下ろす -> 開く -> detach -> 上がる -> 待機姿勢
  箱は上からつかむ。箱は机に水平に置かれている前提 (z 軸まわりの回転だけ見る)。
  つかむ向きは「箱の短い辺をはさむ」を優先し、計画に失敗したら別の向きを試す。

制限:
  - シミュレーション (擬似コントローラ) 用。実機のグリッパーは別の指令が要る。
  - Unity 側の箱は動かない (Unity が古い位置を送り続ける)。箱を離したあと Unity の位置が
    5 mm 以上変わると scene_sync.py が Unity の位置で上書きする。

  python3 pick_place.py --ros-args -p velocity_scaling:=0.3
"""
import json
import math
import threading
import time

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (AllowedCollisionEntry, AttachedCollisionObject, BoundingVolume,
                             CollisionObject, Constraints, JointConstraint, MoveItErrorCodes,
                             OrientationConstraint, PlanningScene, PlanningSceneComponents,
                             PositionConstraint)
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetPlanningScene
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String

ARM_GROUP = 'xarm7'
# 置いたあとに戻る待機姿勢。SRDF の "home" (全関節 0) は TCP が z=-5 cm (机の下) まで下がり、
# x=0.2 付近の箱にぶつかるので使わない。この姿勢は TCP が (0.23, 0, 0.20) で真下向き。
ARM_READY = dict(zip([f'joint{i}' for i in range(1, 8)], [0.0, -0.9, 0.0, 0.4, 0.0, 1.3, 0.0]))
TCP_LINK = 'link_tcp'
GRIPPER_GROUP = 'xarm_gripper'
GRIPPER_JOINT = 'drive_joint'
GRIPPER_CLOSED = 0.85            # drive_joint [rad]: 0 = 全開, 0.85 = 全閉
GRIPPER_LINKS = ['xarm_gripper_base_link', 'left_outer_knuckle', 'left_finger', 'left_inner_knuckle',
                 'right_outer_knuckle', 'right_finger', 'right_inner_knuckle', TCP_LINK]


# ---- 姿勢の計算 (x, y, z, w) -------------------------------------------------
def q_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def q_rotate(q, v):
    x, y, z, _ = q_mul(q_mul(q, (v[0], v[1], v[2], 0.0)), (-q[0], -q[1], -q[2], q[3]))
    return (x, y, z)


def q_yaw(q):
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def q_tilt(q):
    """箱の z 軸が鉛直からどれだけ傾いているか [rad] (上下逆さまは傾きとみなさない)"""
    return math.acos(min(1.0, abs(q_rotate(q, (0.0, 0.0, 1.0))[2])))


def gripper_down(yaw):
    """真下向きのグリッパー姿勢。yaw = 0 のとき指は y 方向に開閉する (xArm の home と同じ向き)。"""
    return q_mul((0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)), (1.0, 0.0, 0.0, 0.0))


def norm_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def grasp_candidates(size, max_width):
    """箱 (size = [x, y, z]) を上からつかむ向きの候補: [(箱から見たグリッパーの yaw, はさむ幅)]。
    はさむ幅が狭い順。それぞれ 180 度回した向きも入れる (手首の回り方が違うだけで同じつかみ方)。"""
    options = sorted([(size[1], 0.0), (size[0], math.pi / 2.0)])   # (幅, yaw): yaw=0 は箱の y 辺をはさむ
    out = []
    for width, yaw in options:
        if width <= max_width:
            out += [(yaw, width), (norm_angle(yaw + math.pi), width)]
    return out


def gripper_joint_for_width(width, max_width):
    """はさむ幅 [m] -> drive_joint [rad] (線形近似)"""
    return min(GRIPPER_CLOSED, max(0.0, GRIPPER_CLOSED * (1.0 - width / max_width)))


def make_pose(position, orientation):
    p = Pose()
    p.position.x, p.position.y, p.position.z = (float(v) for v in position)
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = (float(v) for v in orientation)
    return p


class PickError(Exception):
    pass


class PickPlace(Node):
    def __init__(self):
        super().__init__('pick_place')
        p = self.declare_parameter
        self.vel = p('velocity_scaling', 0.3).value
        self.acc = p('acceleration_scaling', 0.3).value
        self.cartesian_scaling = p('cartesian_scaling', 0.2).value     # 上げ下ろしの速さ (全速に対する比)
        self.approach = p('approach_height', 0.10).value              # 箱の上面からどれだけ上で構えるか [m]
        self.grasp_depth = p('grasp_depth', 0.03).value               # 箱の上面からどれだけ下をつかむか [m]
        self.place_clearance = p('place_clearance', 0.003).value      # 置くときに底を浮かせる量 [m]
        self.max_width = p('gripper_max_width', 0.085).value          # グリッパーの最大開き [m]
        self.width_margin = p('gripper_width_margin', 0.005).value    # これだけ余裕がないとつかまない [m]
        self.max_tilt = p('max_tilt', 0.2).value                      # これ以上傾いた箱はつかまない [rad]
        self.home_after_place = p('home_after_place', True).value
        self.planning_time = p('planning_time', 5.0).value

        self._move = ActionClient(self, MoveGroup, '/move_action')
        self._execute = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')
        self._cartesian = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        self._get_scene = self.create_client(GetPlanningScene, '/get_planning_scene')
        self._apply_scene = self.create_client(ApplyPlanningScene, '/apply_planning_scene')

        self._status = self.create_publisher(String, '/pick/status', 10)
        self._targets = {}       # place id -> (frame_id, target dict)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/scene/place_targets', self._on_targets, latched)
        self.create_subscription(String, '/pick/request', self._on_request, 10)

        self._lock = threading.Lock()
        self._busy = False
        self._req = {}
        self._held = None        # 持っている箱: {'id', 'scene_id', 'tcp_above_bottom', 'rel_yaw', 'size'}
        self.get_logger().info('/pick/request を待機中')

    # ---- 受信 ----------------------------------------------------------------
    def _on_targets(self, msg):
        try:
            data = json.loads(msg.data)
            frame = data.get('frame_id') or 'link_base'
            self._targets = {str(t['id']): (frame, t) for t in data.get('targets', [])}
        except (json.JSONDecodeError, KeyError, TypeError, AttributeError) as e:
            self.get_logger().warn(f'/scene/place_targets が読めない: {e}')

    def _on_request(self, msg):
        try:
            req = json.loads(msg.data)
            if not isinstance(req, dict):
                raise ValueError('JSON のオブジェクトではない')
        except ValueError as e:
            self.get_logger().warn(f'/pick/request が読めない: {e}')
            return
        with self._lock:
            if self._busy:
                self._publish(req, 'failed', '別の指令を実行中')
                return
            self._busy = True
        threading.Thread(target=self._run, args=(req,), daemon=True).start()

    def _run(self, req):
        self._req = req
        try:
            self._publish(req, 'accepted', '')
            if req.get('action') == 'release':
                self._release()
            else:
                self._pick_and_place(req)
        except PickError as e:
            self.get_logger().error(f'失敗: {e}')
            self._publish(req, 'failed', str(e))
        except Exception as e:  # noqa: BLE001  想定外でもノードは落とさず失敗を返す
            self.get_logger().error(f'想定外のエラー: {e!r}')
            self._publish(req, 'failed', f'想定外のエラー: {e!r}')
        finally:
            self._busy = False

    def _publish(self, req, state, message):
        out = {'request_id': req.get('request_id'), 'object_id': req.get('object_id'),
               'state': state, 'message': message}
        self._status.publish(String(data=json.dumps(out, ensure_ascii=False)))
        self.get_logger().info(f"[{out['request_id']}] {out['object_id']}: {state} {message}")

    def _say(self, state, message=''):
        self._publish(self._req, state, message)

    # ---- 全体の流れ ----------------------------------------------------------
    def _pick_and_place(self, req):
        object_id = str(req.get('object_id') or '')
        if not object_id:
            raise PickError('object_id が無い')
        scene_id = str(req.get('planning_scene_id') or ('unity/' + object_id))
        place_id = req.get('place_id') or None
        if place_id is not None and str(place_id) not in self._targets:
            raise PickError(f'置き場所 "{place_id}" が /scene/place_targets に無い')
        self._wait_for_moveit()

        if self._held is not None and self._held['id'] != object_id:
            raise PickError(f'"{self._held["id"]}" を持ったまま。先に置くか離す')
        if self._held is None:
            self._pick(object_id, scene_id)
        if place_id is None:
            self._say('succeeded', '持ち上げた (置き場所の指定なし)')
            return
        self._place(str(place_id))
        if self.home_after_place:
            self._say('moving', '待機姿勢へ戻る')
            self._move_joints(ARM_GROUP, ARM_READY)
        self._say('succeeded', f'{place_id} に置いた')

    def _pick(self, object_id, scene_id):
        self._say('planning', '箱の位置を確認')
        frame, center, quat, size = self._find_box(scene_id)
        if q_tilt(quat) > self.max_tilt:
            raise PickError(f'箱が傾いている ({math.degrees(q_tilt(quat)):.0f} 度)。水平な箱だけつかめる')
        candidates = grasp_candidates(size, self.max_width - self.width_margin)
        if not candidates:
            raise PickError(f'箱が大きすぎてつかめない (横 {size[0] * 100:.1f} x {size[1] * 100:.1f} cm、'
                            f'グリッパーは {self.max_width * 100:.1f} cm まで)')
        top, bottom = center[2] + size[2] / 2.0, center[2] - size[2] / 2.0
        grasp_z = max(top - self.grasp_depth, bottom + 0.01)
        above_z = top + self.approach
        box_yaw = q_yaw(quat)

        self._move_joints(GRIPPER_GROUP, {GRIPPER_JOINT: 0.0})
        self._say('moving', '箱の上へ移動')
        rel_yaw, width, orientation = self._move_above(
            frame, (center[0], center[1], above_z),
            [(rel, w, box_yaw + rel) for rel, w in candidates])

        self._say('grasping', '下ろしてつかむ')
        self._allow_touch(scene_id, True)
        try:
            self._move_straight(frame, (center[0], center[1], grasp_z), orientation)
            self._move_joints(GRIPPER_GROUP, {GRIPPER_JOINT: gripper_joint_for_width(width, self.max_width)})
            self._attach(scene_id)
        finally:
            self._allow_touch(scene_id, False)
        self._held = {'id': object_id, 'scene_id': scene_id, 'tcp_above_bottom': grasp_z - bottom,
                      'rel_yaw': rel_yaw, 'size': size}

        self._say('lifting', '持ち上げる')
        self._move_straight(frame, (center[0], center[1], above_z), orientation)

    def _place(self, place_id):
        held = self._held
        frame, target = self._targets[place_id]
        try:
            pos = [float(v) for v in target['position']]
            target_yaw = q_yaw([float(v) for v in target.get('orientation', [0.0, 0.0, 0.0, 1.0])])
        except (KeyError, TypeError, ValueError) as e:
            raise PickError(f'置き場所 "{place_id}" の形式が違う: {e}') from e
        place_z = pos[2] + held['tcp_above_bottom'] + self.place_clearance
        above_z = pos[2] + held['size'][2] + self.approach

        self._say('placing', f'{place_id} の上へ移動')
        # 箱の向きを置き場所の向きに合わせる (180 度回した向きも箱としては同じ)
        yaws = [target_yaw + held['rel_yaw'], target_yaw + held['rel_yaw'] + math.pi]
        _, _, orientation = self._move_above(frame, (pos[0], pos[1], above_z),
                                             [(0.0, 0.0, norm_angle(y)) for y in yaws])
        self._say('placing', '下ろして離す')
        self._move_straight(frame, (pos[0], pos[1], place_z), orientation)
        self._move_joints(GRIPPER_GROUP, {GRIPPER_JOINT: 0.0})
        self._detach(held['scene_id'])
        self._held = None
        self._allow_touch(held['scene_id'], True)
        try:
            self._move_straight(frame, (pos[0], pos[1], above_z), orientation)
        finally:
            self._allow_touch(held['scene_id'], False)

    def _release(self):
        if self._held is None:
            raise PickError('何も持っていない')
        held = self._held
        self._wait_for_moveit()
        self._say('placing', 'その場で離す')
        self._move_joints(GRIPPER_GROUP, {GRIPPER_JOINT: 0.0})
        self._detach(held['scene_id'])
        self._held = None
        self._say('succeeded', f'{held["id"]} を離した')

    # ---- MoveIt の呼び出し ----------------------------------------------------
    def _wait(self, future, timeout, what):
        end = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() > end:
                raise PickError(f'{what}: 応答が無い ({timeout:.0f} 秒)')
            time.sleep(0.01)
        return future.result()

    def _wait_for_moveit(self):
        for name, ready in [('/move_action', self._move.server_is_ready),
                            ('/execute_trajectory', self._execute.server_is_ready),
                            ('/compute_cartesian_path', self._cartesian.service_is_ready),
                            ('/get_planning_scene', self._get_scene.service_is_ready),
                            ('/apply_planning_scene', self._apply_scene.service_is_ready)]:
            end = time.monotonic() + 5.0
            while not ready():
                if time.monotonic() > end:
                    raise PickError(f'{name} が使えない (move_group が起動していない?)')
                time.sleep(0.1)

    def _scene(self, components):
        req = GetPlanningScene.Request()
        req.components.components = components
        return self._wait(self._get_scene.call_async(req), 5.0, 'Planning Scene の取得').scene

    def _apply(self, scene, what):
        scene.is_diff = True
        scene.robot_state.is_diff = True
        res = self._wait(self._apply_scene.call_async(ApplyPlanningScene.Request(scene=scene)), 5.0, what)
        if not res.success:
            raise PickError(f'{what}: Planning Scene に反映できない')

    def _find_box(self, scene_id):
        """-> (frame_id, 中心 [x, y, z], 向き (x, y, z, w), サイズ [x, y, z])"""
        scene = self._scene(PlanningSceneComponents.WORLD_OBJECT_GEOMETRY)
        for co in scene.world.collision_objects:
            if co.id != scene_id:
                continue
            if not co.primitives or co.primitives[0].type != SolidPrimitive.BOX:
                raise PickError(f'"{scene_id}" は箱ではない')
            q0 = (co.pose.orientation.x, co.pose.orientation.y, co.pose.orientation.z, co.pose.orientation.w)
            if abs(sum(v * v for v in q0) - 1.0) > 0.1:      # 未設定 (全部 0) なら回転なしとして扱う
                q0 = (0.0, 0.0, 0.0, 1.0)
            center = [co.pose.position.x, co.pose.position.y, co.pose.position.z]
            quat = q0
            if co.primitive_poses:                            # 物体の基準からの相対
                pp = co.primitive_poses[0]
                off = q_rotate(q0, (pp.position.x, pp.position.y, pp.position.z))
                center = [c + o for c, o in zip(center, off)]
                q1 = (pp.orientation.x, pp.orientation.y, pp.orientation.z, pp.orientation.w)
                if abs(sum(v * v for v in q1) - 1.0) <= 0.1:
                    quat = q_mul(q0, q1)
            return co.header.frame_id, center, quat, [float(v) for v in co.primitives[0].dimensions[:3]]
        attached = self._scene(PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
        if any(a.object.id == scene_id for a in attached.robot_state.attached_collision_objects):
            raise PickError(f'"{scene_id}" はすでにロボットが持っている (ノードを再起動した?)')
        raise PickError(f'"{scene_id}" が Planning Scene に無い')

    def _allow_touch(self, scene_id, allow):
        """箱とグリッパーの接触を許可する / 元に戻す (Allowed Collision Matrix に箱の行を足す / 消す)"""
        acm = self._scene(PlanningSceneComponents.ALLOWED_COLLISION_MATRIX).allowed_collision_matrix
        names = list(acm.entry_names)
        rows = [list(e.enabled) for e in acm.entry_values]
        if scene_id in names:
            i = names.index(scene_id)
            names.pop(i)
            rows.pop(i)
            for row in rows:
                row.pop(i)
        elif not allow:
            return
        if allow:
            for name, row in zip(names, rows):
                row.append(name in GRIPPER_LINKS)
            rows.append([name in GRIPPER_LINKS for name in names] + [False])
            names.append(scene_id)
        acm.entry_names = names
        acm.entry_values = [AllowedCollisionEntry(enabled=row) for row in rows]
        scene = PlanningScene()
        scene.allowed_collision_matrix = acm
        self._apply(scene, '接触の許可' if allow else '接触の許可を戻す')

    def _attach(self, scene_id):
        aco = AttachedCollisionObject()
        aco.link_name = TCP_LINK
        aco.object.id = scene_id
        aco.object.operation = CollisionObject.ADD
        aco.touch_links = GRIPPER_LINKS
        scene = PlanningScene()
        scene.robot_state.attached_collision_objects = [aco]
        self._apply(scene, '箱の attach')

    def _detach(self, scene_id):
        aco = AttachedCollisionObject()
        aco.link_name = TCP_LINK
        aco.object.id = scene_id
        aco.object.operation = CollisionObject.REMOVE
        scene = PlanningScene()
        scene.robot_state.attached_collision_objects = [aco]
        self._apply(scene, '箱の detach')

    def _move_goal(self, group, constraints):
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = group
        req.num_planning_attempts = 10
        req.allowed_planning_time = self.planning_time
        req.max_velocity_scaling_factor = self.vel
        req.max_acceleration_scaling_factor = self.acc
        req.start_state.is_diff = True        # 現在の状態から計画
        req.goal_constraints = [constraints]
        goal.planning_options.plan_only = False
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        handle = self._wait(self._move.send_goal_async(goal), 5.0, f'{group} の移動指令')
        if not handle.accepted:
            raise PickError(f'{group}: 移動指令が拒否された')
        return self._wait(handle.get_result_async(), 60.0, f'{group} の移動').result.error_code.val

    def _move_joints(self, group, joints):
        code = self._move_goal(group, Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=float(pos),
                            tolerance_above=0.005, tolerance_below=0.005, weight=1.0)
            for name, pos in joints.items()]))
        if code != MoveItErrorCodes.SUCCESS:
            raise PickError(f'{group} の移動に失敗 (MoveItErrorCodes={code})')

    def _pose_constraints(self, frame, position, orientation):
        region = BoundingVolume()
        region.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.002])]
        region.primitive_poses = [make_pose(position, (0.0, 0.0, 0.0, 1.0))]
        pc = PositionConstraint()
        pc.header.frame_id = frame
        pc.link_name = TCP_LINK
        pc.constraint_region = region
        pc.weight = 1.0
        oc = OrientationConstraint()
        oc.header.frame_id = frame
        oc.link_name = TCP_LINK
        oc.orientation = make_pose((0, 0, 0), orientation).orientation
        oc.absolute_x_axis_tolerance = oc.absolute_y_axis_tolerance = oc.absolute_z_axis_tolerance = 0.01
        oc.weight = 1.0
        return Constraints(position_constraints=[pc], orientation_constraints=[oc])

    def _move_above(self, frame, position, options):
        """options = [(rel_yaw, 幅, グリッパーの yaw)] を順に試し、最初に成功したものを返す。"""
        code = None
        for rel_yaw, width, yaw in options:
            orientation = gripper_down(yaw)
            code = self._move_goal(ARM_GROUP, self._pose_constraints(frame, position, orientation))
            if code == MoveItErrorCodes.SUCCESS:
                return rel_yaw, width, orientation
            self.get_logger().warn(f'向き {math.degrees(yaw):.0f} 度では行けない (MoveItErrorCodes={code})。次を試す')
        raise PickError(f'上方 ({position[0]:.2f}, {position[1]:.2f}, {position[2]:.2f}) へ行く経路が見つからない '
                        f'(MoveItErrorCodes={code})。届かない位置かもしれない')

    def _move_straight(self, frame, position, orientation):
        """いまの位置から目標までまっすぐ動かす。直線で行けないときは普通の経路計画に切り替える。"""
        req = GetCartesianPath.Request()
        req.header.frame_id = frame
        req.start_state.is_diff = True
        req.group_name = ARM_GROUP
        req.link_name = TCP_LINK
        req.waypoints = [make_pose(position, orientation)]
        req.max_step = 0.005
        req.jump_threshold = 0.0
        req.avoid_collisions = True
        res = self._wait(self._cartesian.call_async(req), 10.0, '直線経路の計算')
        if res.error_code.val != MoveItErrorCodes.SUCCESS or res.fraction < 0.99:
            self.get_logger().warn(f'直線で行けない (fraction={res.fraction:.2f}, '
                                   f'MoveItErrorCodes={res.error_code.val})。経路計画に切り替える')
            code = self._move_goal(ARM_GROUP, self._pose_constraints(frame, position, orientation))
            if code != MoveItErrorCodes.SUCCESS:
                raise PickError(f'上げ下ろしに失敗 (MoveItErrorCodes={code})')
            return
        self._slow_down(res.solution.joint_trajectory, self.cartesian_scaling)
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = res.solution
        handle = self._wait(self._execute.send_goal_async(goal), 5.0, '直線移動の指令')
        if not handle.accepted:
            raise PickError('直線移動の指令が拒否された')
        code = self._wait(handle.get_result_async(), 60.0, '直線移動').result.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            raise PickError(f'直線移動に失敗 (MoveItErrorCodes={code})')

    @staticmethod
    def _slow_down(trajectory, scale):
        """直線経路は全速で返ってくるので、時間を 1/scale 倍に延ばす。"""
        if not 0.0 < scale < 1.0:
            return
        for pt in trajectory.points:
            t = (pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9) / scale
            pt.time_from_start = Duration(sec=int(t), nanosec=int((t - int(t)) * 1e9))
            pt.velocities = [v * scale for v in pt.velocities]
            pt.accelerations = [a * scale * scale for a in pt.accelerations]


def main():
    rclpy.init()
    node = PickPlace()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
