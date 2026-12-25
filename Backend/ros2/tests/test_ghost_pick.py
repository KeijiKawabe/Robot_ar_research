"""Offline approval and stale-input checks. Never create a robot node."""
import json
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
try:
    import rclpy
except ImportError:
    raise unittest.SkipTest('ROS 2 が必要')

import ghost_pick as ghost
from trajectory_msgs.msg import JointTrajectoryPoint


class GhostTest(unittest.TestCase):
    def test_confirmation_is_scoped_and_one_shot(self):
        with patch.object(ghost.time, 'monotonic', return_value=100) as clock:
            gate = ghost.Approval(3)
            confirm = dict(token=gate.token, action='confirm')
            gate.receive(confirm)
            self.assertFalse(gate.event.is_set())
            clock.return_value = 104
            gate.receive(dict(confirm, token='other'))
            self.assertFalse(gate.event.is_set())
            gate.receive(confirm)
            gate.receive(dict(confirm, action='cancel'))
            self.assertTrue(gate.confirmed)

    def test_cancel_and_expiry(self):
        for cancel in (True, False):
            with patch.object(ghost.time, 'monotonic', return_value=100) as clock:
                gate = ghost.Approval(1)
                if cancel:
                    gate.receive(dict(token=gate.token, action='cancel'))
                clock.return_value = 105 if cancel else 200
                gate.receive(dict(token=gate.token, action='confirm'))
                self.assertFalse(gate.confirmed)

    def test_drift(self):
        box = dict(position=[0.4, 0, 0.025], size=[0.05] * 3, orientation=[0, 0, 0, 1])
        ghost.check_pose(box, box)
        for change in [
            dict(position=[0.42, 0, 0.025]),
            dict(size=[0.06] * 3),
            dict(orientation=[0, 0, 0.7, 0.7]),
        ]:
            with self.assertRaises(ghost.PickError):
                ghost.check_pose(box, dict(box, **change))
        for value in [0.03, float('nan')]:
            with self.assertRaises(ghost.PickError):
                ghost.check_joints({'j': 0}, {'j': value})

    def test_real_gripper_must_open_as_planned_before_descending(self):
        def run(pulses):
            node = Mock(real=True, max_width=0.085)
            node._read_gripper_pulses.return_value = pulses
            node._read_opening.return_value = 0.085 * pulses / 850
            node._wait_for_gripper_position = lambda q: ghost.pp.PickPlace._wait_for_gripper_position(node, q)
            down = ghost.ExecuteTrajectory.Goal().trajectory
            down.joint_trajectory.joint_names = ['j']
            down.joint_trajectory.points = [JointTrajectoryPoint(positions=[0.0])]
            node.joints.return_value = {'j': 0.0}
            node._wait.return_value.result.error_code.val = ghost.MoveItErrorCodes.SUCCESS
            plan = Mock(sid='unity/red', steps=[('open', 0.05), ('move', down)])
            now = [0.0]
            with patch.object(ghost.time, 'monotonic', lambda: now[0]), patch.object(
                ghost.time, 'sleep', lambda t: now.__setitem__(0, now[0] + t)
            ):
                try:
                    ghost.GhostPick.execute_plan(node, plan)
                except ghost.PickError:
                    pass
            return node._execute.send_goal_async.called

        self.assertTrue(run(round(850 - ghost.GRIPPER_OPEN * 1000)))
        self.assertFalse(run(768))

    def test_reject_stale_or_hidden_boxes(self):
        node = Mock(camera=None, image_stamp=None, image_time=float('-inf'))
        scene = dict(frame_id='link_base', objects=[dict(id='red')], observed_ids=['red'])

        def receive(at, **values):
            clock.return_value = at
            ghost.GhostPick.observe(node, Mock(data=json.dumps(dict(scene, **values))))

        def rejected():
            with self.assertRaises(ghost.PickError):
                ghost.GhostPick.boxes(node)

        with patch.object(ghost.time, 'monotonic') as clock:
            receive(100, image_stamp=7.0)
            rejected()  # 最初の1件だけでは、画像が更新されているか分からない
            # カメラの時計が PC より進んでいても、補正で戻っても受け付ける
            for at, stamp in [(100.2, 1e12), (100.4, 6.9)]:
                receive(at, image_stamp=stamp)
                self.assertEqual(set(ghost.GhostPick.boxes(node)), {'red'})
            receive(101.8, image_stamp=6.9)
            self.assertEqual(set(ghost.GhostPick.boxes(node)), {'red'})
            receive(102, image_stamp=6.9)
            rejected()  # 映像が止まり、同じ画像の結果だけが届き続けている
            receive(102.1, image_stamp=7.5, observed_ids=[])
            rejected()
            receive(102.2)
            rejected()

    def test_no_execution_after_revalidation_failure_or_cancel(self):
        for confirm in (True, False):
            node = Mock(fault=False, _held=None, shown='')
            node.boxes.return_value = {'red': {}}
            node.obstacles = []
            node.make_plan = lambda *args: ghost.GhostPick.make_plan(node, *args)
            node.target.return_value = dict(position=[0.3, 0.2, 0.0])
            node._scene.return_value.robot_state.attached_collision_objects = []
            node.verify.side_effect = [None, ghost.PickError('moved')]
            with patch.object(ghost, 'Plan') as plan, patch.object(ghost, 'Approval') as approval:
                plan.return_value.elapsed = 1
                plan.return_value.frames = []
                plan.return_value.box = {}
                approval.return_value.token = 'id'
                approval.return_value.confirmed = confirm
                approval.return_value.deadline = float('inf')
                node.real = True
                ghost.GhostPick._run(node, dict(object_id='red'))
            self.assertEqual(node.verify.call_count, 2 if confirm else 1)
            node.execute_plan.assert_not_called()
            self.assertIsNone(node.approval)
            self.assertFalse(node._busy)

    def test_desk_is_registered_before_planning_without_scenario(self):
        calls = []
        node = Mock(obstacles=[], real=True)
        node.set_boxes.side_effect = lambda items, what: calls.append([i[0] for i in items])
        with patch.object(ghost, 'Plan') as plan:
            plan.return_value.build.side_effect = lambda target: calls.append('plan')
            ghost.GhostPick.make_plan(node, {}, 'red', {}, {})
        self.assertEqual(calls, [['obstacle/desk'], 'plan'])

    def test_collision_is_shown_then_asks_without_execution(self):
        for cancel in (False, True):
            obstacle = dict(id='obstacle/1', label='o')
            plan = Mock(box={}, frames=[dict(t=0, q=[0], held=False), dict(t=2, q=[1], held=False)])
            hit = dict(t=0, q=[0.5], held=False, obstacle=obstacle, position=[0, 0, 0])
            node = Mock(fault=False, _held=None, shown='', real=False, scenario=dict(pattern='collision', question='どちら？'))
            node.boxes.return_value = {'red': dict(size=[0.05] * 3, position=[0, 0, 0])}
            node.target.return_value = dict(position=[0.3, 0.2, 0.0])
            node._scene.return_value.robot_state.attached_collision_objects = []
            node.make_plan.return_value = (plan, hit)
            node.show_collision = lambda *args: ghost.GhostPick.show_collision(node, *args)

            def publish(msg):
                data = json.loads(msg.data)
                if 'pattern' in data:
                    # 承認は効かず、取消だけが届く
                    node.approval.receive(dict(token=data['token'], action='confirm'))
                    if cancel:
                        node.approval.receive(dict(token=data['token'], action='cancel'))

            node.preview.publish.side_effect = publish
            ghost.GhostPick._run(node, dict(object_id='red'))
            node.execute_plan.assert_not_called()
            self.assertEqual(node._say.call_args.args[0], 'failed' if cancel else 'needs_route')
            self.assertEqual(bool(node.shown), not cancel)
            self.assertFalse(node._busy)
            self.assertIsNone(node.approval)
