#!/usr/bin/env python3
"""/pick/request を受けて、MoveIt で xArm7 (グリッパー付き) に箱を Pick & Place させる。

入力 (std_msgs/String の JSON):
  /pick/request         {"request_id", "object_id", "planning_scene_id", "place_id", "source"}
      object_id          箱の id (Unity の Object Id)。Planning Scene 上は "unity/<id>"
      place_id           置き場所の id (/scene/place_targets)。null なら持ち上げたところで止まる
      place              (任意) 置き場所を座標で指定: {"position": [x, y, z], "orientation": [x, y, z, w]} (link_base、
                         position は置いた箱の底面の中心)。あれば place_id より優先 (Web UI のドラッグ & ドロップ)
      "action": "release" を付けると、グリッパーを開く。箱を持っていればその場で離す (object_id 不要)
      "action": "home" を付けると、InitialPose (recordings/initial_pose.yaml) へ動く (object_id 不要)
      "action": "jog", "delta": [dx, dy, dz] で、手先を向きはそのままに link_base の x, y, z へ [m] だけまっすぐ動かす
  /scene/place_targets  置き場所の一覧 (place_targets.py が出す)

出力:
  /pick/status          {"request_id", "object_id", "state", "message"}
      state: accepted -> planning -> moving -> grasping -> lifting -> (placing) -> succeeded
             失敗したら failed (message に理由)

流れ:
  1. Planning Scene から箱の位置とサイズを読む (Unity -> scene_sync.py が入れたもの)
  2. グリッパーを開き、箱の真上 (approach_height) へ移動              [関節補間 (下の「腕の動かし方」)]
  3. 箱とグリッパーの接触だけ許可して、まっすぐ下ろす                 [直線補間]
  4. グリッパーを目標位置まで閉じ、箱を link_tcp に attach して持ち上げる
  5. place_id があれば置き場所の真上へ移動 -> 下ろす -> 開く -> detach -> 上がる -> 待機姿勢
  箱は上からつかむ。箱は机に水平に置かれている前提 (z 軸まわりの回転だけ見る)。
  つかむ向きは「箱の短い辺をはさむ」を優先し、計画に失敗したら別の向きを試す。

腕の動かし方 (~motion):
  direct (既定)  経路を探さない。目標の関節角をいまの姿勢に近い解で求め (IK)、いまの関節角からまっすぐ補間して動かす。
                 毎回同じ動きになる (産業用ロボットの PTP と同じ)。途中がぶつかるときだけ planner に切り替える
  planner        MoveIt の経路探索 (OMPL)。障害物をよけるが、毎回違う経路になり、遠回りもする
  どちらも、ぶつからないことの確認と実行は MoveIt (move_group) がするので、RViz・Unity には同じ動きが出る。

制限:
  - 指の位置決めだけを確認する。空振りや把持力は検出しない。
  - Unity 側の箱は動かない (Unity が古い位置を送り続ける)。箱を離したあと Unity の位置が
    5 mm 以上変わると scene_sync.py が Unity の位置で上書きする。

  python3 pick_place.py --ros-args -p velocity_scaling:=0.3
"""
import json
import math
import os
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
from moveit_msgs.msg import RobotTrajectory
from moveit_msgs.srv import (ApplyPlanningScene, GetCartesianPath, GetPlanningScene, GetPositionIK,
                             GetStateValidity)
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

try:    # 実機 (xarm_ros2) のときだけ使う。無ければ自動復帰はしない
    from controller_manager_msgs.srv import ListControllers, SwitchController
    from xarm_msgs.msg import RobotMsg
    from xarm_msgs.srv import GetFloat32, SetInt16, SetInt16ById
except ImportError:
    RobotMsg = None

ARM_CONTROLLER = 'xarm7_traj_controller'

ARM_GROUP = 'xarm7'
ARM_JOINTS = [f'joint{i}' for i in range(1, 8)]
ARM_MAX_VELOCITY = 2.14          # [rad/s]  xarm_moveit_config の joint_limits.yaml と同じ
ARM_MAX_ACCELERATION = 10.0      # [rad/s^2]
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


# 箱をつかむ位置の記録 (save_grasp.py / make grasp-save が書く)
GRASP_FILE = os.path.join(os.environ.get('TEACH_DIR', '/home/ros/recordings'), 'grasp_pose.yaml')


INITIAL_FILE = os.path.join(os.environ.get('TEACH_DIR', '/home/ros/recordings'), 'initial_pose.yaml')


def load_initial_pose(path=INITIAL_FILE):
    """-> (腕の関節角 {関節名: rad}, 説明)。記録 (make initial-save) が無い・読めないときは待機姿勢"""
    try:
        with open(path, encoding='utf-8') as f:
            joints = (yaml.safe_load(f) or {})['waypoints'][0]['joints']
        return {j: float(joints[j]) for j in ARM_JOINTS}, '記録した InitialPose'
    except (OSError, KeyError, IndexError, TypeError, ValueError, yaml.YAMLError):
        return dict(ARM_READY), 'InitialPose の記録が無いので待機姿勢'


def load_grasp(path=GRASP_FILE):
    """-> {'tcp_above_bottom': m, 'gripper': rad か None}。記録が無い・読めないときは None"""
    try:
        with open(path, encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}
        out = {'tcp_above_bottom': float(data['tcp_above_bottom']), 'gripper': None}
        if data.get('gripper') is not None:
            out['gripper'] = min(GRIPPER_CLOSED, max(0.0, float(data['gripper'])))
        return out
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError):
        return None


class PickPlace(Node):
    def __init__(self):
        super().__init__('pick_place')
        p = self.declare_parameter
        self.vel = p('velocity_scaling', 0.3).value
        self.acc = p('acceleration_scaling', 0.3).value
        self.cartesian_scaling = p('cartesian_scaling', 0.2).value     # 上げ下ろしの速さ (全速に対する比)
        self.approach = p('approach_height', 0.10).value              # 箱の上面からどれだけ上で構えるか [m]
        self.hover_height = p('hover_height', 0.10).value             # action: hover のとき、箱の上面からの高さ [m]
        self.grasp_depth = p('grasp_depth', 0.03).value               # 箱の上面からどれだけ下をつかむか [m]
        self.place_clearance = p('place_clearance', 0.003).value      # 置くときに底を浮かせる量 [m]
        self.max_width = p('gripper_max_width', 0.085).value          # グリッパーの最大開き [m]
        self.width_margin = p('gripper_width_margin', 0.005).value    # これだけ余裕がないとつかまない [m]
        self.max_tilt = p('max_tilt', 0.2).value                      # これ以上傾いた箱はつかまない [rad]
        self.home_after_place = p('home_after_place', True).value
        self.jog_max = p('jog_max', 0.10).value                       # action: jog で 1 回に動かせる距離 [m]
        self.jog_min_z = p('jog_min_z', 0.01).value                   # action: jog で手先を下げられる高さ [m] (link_base)
        self.planning_time = p('planning_time', 5.0).value
        self.motion = p('motion', 'direct').value                     # direct / planner (冒頭の「腕の動かし方」)
        if self.motion not in ('direct', 'planner'):
            raise ValueError('motion は direct か planner')

        self._move = ActionClient(self, MoveGroup, '/move_action')
        self._execute = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')
        self._cartesian = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        self._get_scene = self.create_client(GetPlanningScene, '/get_planning_scene')
        self._ik = self.create_client(GetPositionIK, '/compute_ik')
        self._validity = self.create_client(GetStateValidity, '/check_state_validity')
        self._joints = {}        # 最後に届いた関節角 {名前: rad}
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        self.create_subscription(JointState, '/joint_states', self._on_joint_states, 10)
        self._apply_scene = self.create_client(ApplyPlanningScene, '/apply_planning_scene')
        # 実機の状態 (UFACTORY Studio で動かすと mode 0 になり、軌道コントローラーが止まる) -> 動く前に自動で戻す
        self.auto_recover = p('auto_recover', True).value
        self._robot = None       # 最後に届いた /xarm/robot_states (シミュレーションでは届かない)
        if RobotMsg is not None:
            self.create_subscription(RobotMsg, '/xarm/robot_states', self._on_robot_states, 10)
            self._motion_enable = self.create_client(SetInt16ById, '/xarm/motion_enable')
            self._set_mode = self.create_client(SetInt16, '/xarm/set_mode')
            self._set_state = self.create_client(SetInt16, '/xarm/set_state')
            self._list_ctrl = self.create_client(ListControllers, '/controller_manager/list_controllers')
            self._switch_ctrl = self.create_client(SwitchController, '/controller_manager/switch_controller')

        self._gripper_position = None
        if RobotMsg is not None:
            self._gripper_position = self.create_client(GetFloat32, '/xarm/get_gripper_position')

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
    def _on_joint_states(self, msg):
        self._joints.update(zip(msg.name, msg.position))

    def _on_robot_states(self, msg):
        self._robot = msg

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
            elif req.get('action') == 'hover':
                self._hover(req)
            elif req.get('action') == 'home':
                self._home()
            elif req.get('action') == 'jog':
                self._jog(req)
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
        place = None             # (frame_id, 置き場所 dict, 呼び名)
        if isinstance(req.get('place'), dict):
            try:
                pos = [float(v) for v in req['place']['position']]
                quat = [float(v) for v in req['place'].get('orientation') or [0.0, 0.0, 0.0, 1.0]]
                if len(pos) != 3 or len(quat) != 4 or not all(math.isfinite(v) for v in pos + quat):
                    raise ValueError('position は 3 個、orientation は 4 個の数')
            except (KeyError, TypeError, ValueError) as e:
                raise PickError(f'place の形式が違う: {e}') from e
            place = ('link_base', {'position': pos, 'orientation': quat}, f'({pos[0]:.3f}, {pos[1]:.3f})')
        elif place_id is not None:
            if str(place_id) not in self._targets:
                raise PickError(f'置き場所 "{place_id}" が /scene/place_targets に無い')
            place = (*self._targets[str(place_id)], str(place_id))
        self._wait_for_moveit()
        if place is not None:
            self._check_place_reachable(place)     # つかむ前に確かめる (届かない所だと、持ったまま止まってしまう)

        if self._held is not None and self._held['id'] != object_id:
            raise PickError(f'"{self._held["id"]}" を持ったまま。先に置くか離す')
        if self._held is None:
            self._pick(object_id, scene_id)
        if place is None:
            self._say('succeeded', '持ち上げた (置き場所の指定なし)')
            return
        self._place(*place)
        if self.home_after_place:
            joints, what = load_initial_pose()      # make initial-save で記録した姿勢 (無ければ待機姿勢)
            self._say('moving', f'{what} へ戻る')
            self._move_joints(ARM_GROUP, joints)
        self._say('succeeded', f'{place[2]} に置いた')

    def _check_place_reachable(self, place):
        """置き場所の少し上と上空に、手先が下向きで届くか (どれかの向きで届けばよい)"""
        frame, target, name = place
        try:
            pos = [float(v) for v in target['position']]
        except (KeyError, TypeError, ValueError) as e:
            raise PickError(f'置き場所 {name} の形式が違う: {e}') from e
        for z in (pos[2] + 0.03, pos[2] + 0.05 + self.approach):
            if not any(self._solve_ik(frame, (pos[0], pos[1], z), gripper_down(yaw)) is not None
                       for yaw in (0.0, math.pi / 2.0, math.pi, -math.pi / 2.0)):
                raise PickError(f'置き場所 {name} には手先が届かない (またはぶつかる)。つかまずにやめた')

    def _hover(self, req):
        """箱の真上 (上面から hover_height) へ手先を持っていくだけ。つかまない (カメラで見つけた位置の確認用)。"""
        object_id = str(req.get('object_id') or '')
        if not object_id:
            raise PickError('object_id が無い')
        scene_id = str(req.get('planning_scene_id') or ('unity/' + object_id))
        self._wait_for_moveit()
        self._say('planning', '箱の位置を確認')
        frame, center, quat, size = self._find_box(scene_id)
        height = float(req.get('height') or self.hover_height)
        above = (center[0], center[1], center[2] + size[2] / 2.0 + height)
        box_yaw = q_yaw(quat)
        options = [(rel, w, box_yaw + rel) for rel, w in grasp_candidates(size, self.max_width - self.width_margin)]
        self._say('moving', f'箱の上空 ({above[0]:.3f}, {above[1]:.3f}, {above[2]:.3f}) へ移動')
        self._move_above(frame, above, options or [(0.0, 0.0, box_yaw)])
        self._say('succeeded', f'箱の上空 {height * 100:.0f} cm にいる (x = {above[0]:.3f}, y = {above[1]:.3f}, z = {above[2]:.3f})')

    def _grasp_geometry(self, scene_id):
        frame, center, quat, size = self._find_box(scene_id)
        if q_tilt(quat) > self.max_tilt:
            raise PickError(f'箱が傾いている ({math.degrees(q_tilt(quat)):.0f} 度)。水平な箱だけつかめる')
        candidates = grasp_candidates(size, self.max_width - self.width_margin)
        if not candidates:
            raise PickError(f'箱が大きすぎてつかめない (横 {size[0] * 100:.1f} x {size[1] * 100:.1f} cm、'
                            f'グリッパーは {self.max_width * 100:.1f} cm まで)')
        top, bottom = center[2] + size[2] / 2.0, center[2] - size[2] / 2.0
        grasp_z = max(top - self.grasp_depth, bottom + 0.01)
        grip_joint = None
        saved = load_grasp()       # make grasp-save で記録した「つかむ位置」があれば、そちらを使う
        if saved is not None:
            if 0.003 <= saved['tcp_above_bottom'] <= size[2] + self.approach - 0.01:
                grasp_z = bottom + saved['tcp_above_bottom']
                grip_joint = saved['gripper']
                self.get_logger().info(f"記録したつかむ位置を使う: 箱の底 + {saved['tcp_above_bottom'] * 1000:.0f} mm"
                                       + ('' if grip_joint is None else f', グリッパー {grip_joint:.2f} rad'))
            else:
                self.get_logger().warn(f"記録したつかむ高さ (箱の底 + {saved['tcp_above_bottom'] * 1000:.0f} mm) が"
                                       'この箱には合わない。箱のサイズから計算する')
        return frame, center, size, candidates, grasp_z, grip_joint, q_yaw(quat)

    def _pick(self, object_id, scene_id):
        self._say('planning', '箱の位置を確認')
        frame, center, size, candidates, grasp_z, grip_joint, box_yaw = PickPlace._grasp_geometry(self, scene_id)
        bottom = center[2] - size[2] / 2
        above_z = bottom + size[2] + self.approach

        self._move_joints(GRIPPER_GROUP, {GRIPPER_JOINT: 0.0})
        self._say('moving', '箱の上へ移動')
        rel_yaw, width, orientation = self._move_above(
            frame, (center[0], center[1], above_z),
            [(rel, w, box_yaw + rel) for rel, w in candidates])

        # 実機では MoveIt の成功後も指が動くことがある。下降前に開きと通信を確認する。
        opening = None
        if os.environ.get('ROBOT_IP') or self._robot is not None:
            if self._gripper_position is None or not self._gripper_position.wait_for_service(timeout_sec=2.0):
                raise PickError('/xarm/get_gripper_position が使えないため下降しない')
            opening = self._read_opening()
            if opening <= width:
                raise PickError(f'指の開き {opening*1000:.1f} mm が箱幅 {width*1000:.1f} mm 以下のため下降しない')

        self._say('grasping', '下ろしてつかむ')
        self._allow_touch(scene_id, True)
        try:
            self._move_straight(frame, (center[0], center[1], grasp_z), orientation)
            if grip_joint is None:
                grip_joint = gripper_joint_for_width(width, self.max_width)
            self._move_joints(GRIPPER_GROUP, {GRIPPER_JOINT: grip_joint})
            if opening is not None:
                self._say('grasping', 'グリッパーを目標位置に移動中')
                self._wait_for_gripper_position(grip_joint)
            self._attach(scene_id)
        finally:
            self._allow_touch(scene_id, False)
        self._held = {'id': object_id, 'scene_id': scene_id, 'tcp_above_bottom': grasp_z - bottom,
                      'rel_yaw': rel_yaw, 'size': size}

        self._say('lifting', '持ち上げる')
        self._move_straight(frame, (center[0], center[1], above_z), orientation)

    def _read_gripper_pulses(self):
        # /joint_states は古い値を繰り返す場合があるため、実機から直接読む。
        res = self._wait(self._gripper_position.call_async(GetFloat32.Request()), 1.0, '指の開きの取得')
        if res.ret != 0 or not -10 <= res.data <= 860:  # 全閉 0、全開 850。端では少しはみ出す
            raise PickError(f'指の開きを取得できない (ret={res.ret}, position={res.data})')
        return res.data

    def _read_opening(self):
        return self.max_width * self._read_gripper_pulses() / 850.0

    def _wait_for_gripper_position(self, joint):
        """位置決めの完了のみを待つ。箱の有無や把持力は判定しない。"""
        # xarm_driver の drive_joint [rad] → パルス変換。GhostAR の開始角許容差は 0.01 rad。
        target = round(850 - joint * 1000)
        deadline = time.monotonic() + 5.0
        stable = []
        while time.monotonic() < deadline:
            position = self._read_gripper_pulses()
            if abs(position - target) <= 10:
                stable.append(position)
                if max(stable) - min(stable) > 5:
                    stable = [position]
                if len(stable) >= 5:
                    return
            else:
                stable.clear()
            time.sleep(0.1)
        raise PickError(f'グリッパーの位置決めが完了しません (目標 {target}、現在 {position:.0f} パルス)')

    def _place(self, frame, target, place_id):
        held = self._held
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

    def _home(self):
        """InitialPose へ動く (箱を持っていれば持ったまま。グリッパーは動かさない)"""
        self._wait_for_moveit()
        joints, what = load_initial_pose()
        self._say('moving', f'{what} へ移動')
        self._move_joints(ARM_GROUP, joints)
        self._say('succeeded', f'{what} にいる')

    def _jog(self, req):
        """手先を、向きはそのままに x, y, z へ少しだけまっすぐ動かす (箱を持っていれば持ったまま)"""
        try:
            delta = [float(v) for v in req.get('delta')]
            if len(delta) != 3 or not all(math.isfinite(v) for v in delta):
                raise ValueError
        except (TypeError, ValueError) as e:
            raise PickError('delta は [dx, dy, dz] (m)') from e
        dist = math.sqrt(sum(v * v for v in delta))
        if dist < 1e-4:
            raise PickError('動かす量が 0')
        if dist > self.jog_max:
            raise PickError(f'1 回に動かせるのは {self.jog_max * 100:.0f} cm まで')
        self._wait_for_moveit()
        try:
            t = self._tf.lookup_transform('link_base', TCP_LINK, rclpy.time.Time()).transform
        except TransformException as e:
            raise PickError(f'手先の位置が分からない (TF): {e}') from e
        now = (t.translation.x, t.translation.y, t.translation.z)
        goal = tuple(a + d for a, d in zip(now, delta))
        if goal[2] < self.jog_min_z and delta[2] < 0:
            raise PickError(f'これ以上は下げられない (手先 z = {now[2]:.3f} m、下限 {self.jog_min_z:.3f} m)')
        quat = (t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w)
        self._say('moving', f'手先を ({goal[0]:.3f}, {goal[1]:.3f}, {goal[2]:.3f}) へ')
        self._move_straight('link_base', goal, quat, fallback=False)
        self._say('succeeded', f'手先は x = {goal[0]:.3f}, y = {goal[1]:.3f}, z = {goal[2]:.3f}')

    def _release(self):
        """グリッパーを開く。箱を持っていれば、その場で離す (何も持っていなくても開くだけはする)"""
        held = self._held
        self._wait_for_moveit()
        self._say('placing', 'その場で離す' if held is not None else 'グリッパーを開く')
        self._move_joints(GRIPPER_GROUP, {GRIPPER_JOINT: 0.0})
        if held is None:
            self._say('succeeded', 'グリッパーを開いた')
            return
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
        self._ensure_robot_ready()

    # ---- 実機の自動復帰 (make recover と同じこと。アームは動かない) ------------------
    def _controller_active(self):
        """軌道コントローラーが動いているか。分からないときは True"""
        if not self._list_ctrl.service_is_ready():
            return True
        try:
            res = self._wait(self._list_ctrl.call_async(ListControllers.Request()), 3.0, 'コントローラーの確認')
        except PickError:
            return True
        return all(c.state == 'active' for c in res.controller if c.name == ARM_CONTROLLER)

    def _robot_ok(self):
        r = self._robot
        return r.mode == 1 and r.state in (1, 2) and r.err == 0

    def _ensure_robot_ready(self):
        """実機が停止状態 (UFACTORY Studio で動かしたあとなど) なら、サーボ ON -> 軌道追従モード -> コントローラー再開。
        ロボットがエラーを出しているときは自動では戻さない (原因を見てから make recover)。"""
        if RobotMsg is None or self._robot is None:
            return                                  # シミュレーション
        if self._robot_ok() and self._controller_active():
            return
        r = self._robot
        if r.err != 0:
            raise PickError(f'ロボットがエラーで止まっている (エラーコード {r.err})。原因を確認してから make recover')
        if not self.auto_recover:
            raise PickError(f'ロボットが停止状態 (mode={r.mode}, state={r.state})。make recover で復帰させる')
        self._say('planning', f'ロボットが停止状態 (mode={r.mode}, state={r.state})。自動で復帰させる')
        for client, request, what in [
                (self._motion_enable, SetInt16ById.Request(id=8, data=1), 'サーボ ON'),
                (self._set_mode, SetInt16.Request(data=1), '軌道追従モード'),
                (self._set_state, SetInt16.Request(data=0), '動作可能状態')]:
            try:
                self._wait(client.call_async(request), 10.0, what)
            except PickError as e:                  # 応答が返らないことがある。状態は下で確かめる
                self.get_logger().warn(str(e))
        end = time.monotonic() + 5.0
        while not self._robot_ok() and time.monotonic() < end:
            time.sleep(0.1)
        if self._switch_ctrl.service_is_ready():
            req = SwitchController.Request(activate_controllers=[ARM_CONTROLLER],
                                           strictness=SwitchController.Request.BEST_EFFORT, activate_asap=True)
            req.timeout = Duration(sec=5)
            try:
                self._wait(self._switch_ctrl.call_async(req), 10.0, 'コントローラーの再開')
            except PickError as e:
                self.get_logger().warn(str(e))
        end = time.monotonic() + 5.0
        while not (self._robot_ok() and self._controller_active()):
            if time.monotonic() > end:
                r = self._robot
                raise PickError(f'自動で復帰できなかった (mode={r.mode}, state={r.state}, エラーコード {r.err})。'
                                'UFACTORY Studio の操作をやめて make recover を試す')
            time.sleep(0.2)
        time.sleep(0.5)                             # 関節角 (/joint_states) が落ち着くのを待つ
        self.get_logger().info('ロボットを復帰させた')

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
        self._set_touch(acm, scene_id, allow)
        scene = PlanningScene()
        scene.allowed_collision_matrix = acm
        self._apply(scene, '接触の許可' if allow else '接触の許可を戻す')

    @staticmethod
    def _set_touch(acm, scene_id, allow):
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
        if group == ARM_GROUP and self.motion == 'direct' and self._move_direct(joints):
            return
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
        if self.motion == 'direct':
            done = self._move_above_direct(frame, position, options)
            if done is not None:
                return done
        code = None
        for rel_yaw, width, yaw in options:
            orientation = gripper_down(yaw)
            code = self._move_goal(ARM_GROUP, self._pose_constraints(frame, position, orientation))
            if code == MoveItErrorCodes.SUCCESS:
                return rel_yaw, width, orientation
            if code == MoveItErrorCodes.CONTROL_FAILED:
                # 経路はできたが、ロボット (コントローラー) が動かなかった。向きを変えても同じなので打ち切る
                raise PickError('経路はできたが、ロボットが動かなかった (MoveItErrorCodes=-4)。実機なら停止状態 '
                                '(非常停止・エラー・UFACTORY Studio からの操作) のことが多い。make recover で復帰させる')
            self.get_logger().warn(f'向き {math.degrees(yaw):.0f} 度では行けない (MoveItErrorCodes={code})。次を試す')
        raise PickError(f'上方 ({position[0]:.2f}, {position[1]:.2f}, {position[2]:.2f}) へ行く経路が見つからない '
                        f'(MoveItErrorCodes={code})。届かない位置かもしれない')

    # ---- 経路を探さずに動かす (motion: direct) ----------------------------------
    def _arm_now(self):
        if any(j not in self._joints for j in ARM_JOINTS):
            raise PickError('/joint_states がまだ届いていない')
        return [self._joints[j] for j in ARM_JOINTS]

    def _solve_ik(self, frame, position, orientation):
        """いまの姿勢に近い関節角の解。-> {関節名: rad}。ぶつからない解が無ければ None"""
        req = GetPositionIK.Request()
        ik = req.ik_request
        ik.group_name = ARM_GROUP
        ik.robot_state.is_diff = True          # いまの姿勢から探す
        ik.avoid_collisions = True
        ik.ik_link_name = TCP_LINK
        ik.pose_stamped.header.frame_id = frame
        ik.pose_stamped.pose = make_pose(position, orientation)
        ik.timeout = Duration(sec=0, nanosec=200_000_000)
        res = self._wait(self._ik.call_async(req), 5.0, '関節角の計算 (IK)')
        if res.error_code.val != MoveItErrorCodes.SUCCESS:
            return None
        sol = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
        return {j: sol[j] for j in ARM_JOINTS} if all(j in sol for j in ARM_JOINTS) else None

    def _path_is_free(self, start, goal):
        """関節角をまっすぐ補間した途中 (約 1.5° ごと) が、どこにもぶつからないか"""
        steps = max(2, int(math.ceil(max(abs(g - s) for s, g in zip(start, goal)) / 0.025)))
        for i in range(1, steps + 1):
            u = i / steps
            req = GetStateValidity.Request()
            req.group_name = ARM_GROUP
            req.robot_state.is_diff = True
            req.robot_state.joint_state.name = list(ARM_JOINTS)
            req.robot_state.joint_state.position = [s + (g - s) * u for s, g in zip(start, goal)]
            if not self._wait(self._validity.call_async(req), 5.0, '経路の確認').valid:
                return False
        return True

    def _move_direct(self, joints):
        """いまの関節角から joints ({関節名: rad}) へまっすぐ補間して動かす。
        -> 動かしたら True。途中がぶつかるなら False (何もしない)。実行に失敗したら PickError"""
        start = self._arm_now()
        goal_pos = [float(joints[j]) for j in ARM_JOINTS]
        dist = [g - s for s, g in zip(start, goal_pos)]
        far = max(abs(d) for d in dist)
        if far < 1e-3:
            return True
        if not self._path_is_free(start, goal_pos):
            return False
        # なめらかに加速・減速する (5 次の補間)。いちばん大きく動く関節が速度・加速度の上限に収まる時間にする
        vmax, amax = ARM_MAX_VELOCITY * self.vel, ARM_MAX_ACCELERATION * self.acc
        total = max(1.875 * far / vmax, math.sqrt(5.7735 * far / amax), 0.3)
        n = max(2, int(math.ceil(total / 0.05)))
        traj = RobotTrajectory()
        traj.joint_trajectory.joint_names = list(ARM_JOINTS)
        for i in range(n + 1):
            u = i / n
            pos = 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5
            vel = (30 * u ** 2 - 60 * u ** 3 + 30 * u ** 4) / total
            acc = (60 * u - 180 * u ** 2 + 120 * u ** 3) / total ** 2
            t = u * total
            traj.joint_trajectory.points.append(JointTrajectoryPoint(
                positions=[s + d * pos for s, d in zip(start, dist)],
                velocities=[d * vel for d in dist], accelerations=[d * acc for d in dist],
                time_from_start=Duration(sec=int(t), nanosec=int((t - int(t)) * 1e9))))
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = traj
        handle = self._wait(self._execute.send_goal_async(goal), 5.0, '移動の指令')
        if not handle.accepted:
            raise PickError('移動の指令が拒否された')
        code = self._wait(handle.get_result_async(), 60.0 + total, '移動').result.error_code.val
        if code == MoveItErrorCodes.CONTROL_FAILED:
            raise PickError('ロボットが動かなかった (MoveItErrorCodes=-4)。実機なら停止状態 (非常停止・エラー・'
                            'UFACTORY Studio からの操作) のことが多い。make recover で復帰させる')
        if code != MoveItErrorCodes.SUCCESS:
            raise PickError(f'移動に失敗 (MoveItErrorCodes={code})')
        return True

    def _move_above_direct(self, frame, position, options):
        """options のうち、いまの姿勢から関節の動きの合計がいちばん小さい向きへ、まっすぐ補間して動かす。
        -> (rel_yaw, 幅, 向き)。どの向きも直接は行けなければ None (経路探索に任せる)"""
        now = self._arm_now()
        ranked = []
        for rel_yaw, width, yaw in options:
            orientation = gripper_down(yaw)
            sol = self._solve_ik(frame, position, orientation)
            if sol is not None:
                ranked.append((sum(abs(sol[j] - q) for j, q in zip(ARM_JOINTS, now)), rel_yaw, width, orientation, sol))
        for far, rel_yaw, width, orientation, sol in sorted(ranked, key=lambda r: r[0]):
            if self._move_direct(sol):
                self.get_logger().info(f'関節補間で移動 (関節の動きの合計 {math.degrees(far):.0f}°)')
                return rel_yaw, width, orientation
        self.get_logger().warn('まっすぐには行けない (届かないか、途中でぶつかる)。経路探索に切り替える')
        return None

    def _move_straight(self, frame, position, orientation, fallback=True):
        """いまの位置から目標までまっすぐ動かす。直線で行けないときは普通の経路計画に切り替える (fallback=False なら失敗)。"""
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
        if (res.error_code.val != MoveItErrorCodes.SUCCESS or res.fraction < 0.99) and not fallback:
            raise PickError(f'そこへはまっすぐ動かせない (届かないか、ぶつかる。進めるのは {res.fraction * 100:.0f}%)')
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
