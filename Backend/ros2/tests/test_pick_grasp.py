"""ROS 2 環境で実行。実機や ROS ノードには接続しない。"""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
try:
    import rclpy
except ImportError:
    raise unittest.SkipTest('ROS 2 が必要')

import pick_place as pp


class PickGraspTest(unittest.TestCase):
    def setUp(self):
        node = self.node = Mock()
        node.max_width = 0.085
        node.width_margin = 0.005
        node.max_tilt = 0.2
        node.grasp_depth = 0.03
        node.approach = 0.1
        node._held = None
        node._find_box.return_value = ('base', (0.4, 0, 0.025), (0, 0, 0, 1), (0.05,) * 3)
        node._move_above.return_value = (0, 0.05, 'down')
        node._read_opening = pp.PickPlace._read_opening.__get__(node)
        node._read_gripper_pulses = pp.PickPlace._read_gripper_pulses.__get__(node)
        node._wait_for_gripper_position = pp.PickPlace._wait_for_gripper_position.__get__(node)

    def pick(self, pulses, saved=None):
        readings = iter(pulses)
        self.node._wait.side_effect = lambda *_: SimpleNamespace(ret=0, data=next(readings, 0))
        with patch.object(pp, 'load_grasp', return_value=saved), patch.object(pp, 'time') as clock:
            clock.monotonic.side_effect = (i / 10 for i in range(100))
            pp.PickPlace._pick(self.node, 'box', 'unity/box')

    def test_lift_after_stable(self):
        self.pick([768, 768, 540, 525, 501, 502, 501, 500, 500])
        self.assertEqual(self.node._wait.call_count, 9)
        self.node._attach.assert_called_once_with('unity/box')
        self.assertEqual(self.node._move_straight.call_count, 2)

    def test_saved_position_independent_of_box_width(self):
        saved = {'tcp_above_bottom': .0212, 'gripper': .594}
        self.pick([768, 500, 256, 256, 256, 256, 256], saved)
        self.node._move_joints.assert_called_with(pp.GRIPPER_GROUP, {pp.GRIPPER_JOINT: .594})
        self.node._attach.assert_called_once_with('unity/box')
        self.assertEqual(self.node._move_straight.call_count, 2)

    def test_width_match_is_not_position_completion(self):
        with self.assertRaisesRegex(pp.PickError, '位置決め'):
            self.pick([768]+[500]*60, {'tcp_above_bottom': .0212, 'gripper': .594})
        self.node._attach.assert_not_called()

    def test_no_lift(self):
        for readings in ([768] * 60, [768, 530, 510, 490, 470, 450, 0], [768, -1], [768] + [630] * 60):
            with self.subTest(readings=readings):
                self.node.reset_mock()
                with self.assertRaises(pp.PickError):
                    self.pick(readings)
                self.node._attach.assert_not_called()
                self.node._move_straight.assert_called_once()
                self.node._allow_touch.assert_called_with('unity/box', False)
                self.assertIsNone(self.node._held)

    def test_missing_service(self):
        self.node._gripper_position.wait_for_service.return_value = False
        with self.assertRaises(pp.PickError):
            self.pick([])
        self.node._move_straight.assert_not_called()


if __name__ == '__main__':
    unittest.main()
