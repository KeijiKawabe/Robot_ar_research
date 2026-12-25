"""シナリオの計算 (ROS 不要)。"""
import math
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import scenario

BLOCK = dict(id='o', size=[0.08, 0.2, 0.2], position=[0.5, 0.0, 0.1], yaw=0.0)


class ScenarioTest(unittest.TestCase):
    def test_waypoint_is_on_the_requested_side(self):
        def go(route):
            return scenario.waypoint(route, BLOCK, 0.03, 0.15, 0.02, 0.03)

        for route, expected in dict(near=[0.355, 0, 0.15], far=[0.645, 0, 0.15], left=[0.5, 0.205, 0.15],
                                    right=[0.5, -0.205, 0.15], up=[0.5, 0, 0.25]).items():
            for a, b in zip(go(route), expected):
                self.assertAlmostEqual(a, b, msg=route)
        turned = dict(BLOCK, yaw=math.pi / 2)
        self.assertAlmostEqual(scenario.waypoint('near', turned, 0.03, 0.15, 0, 0.03)[0], 0.295)

    def test_overlaps(self):
        self.assertTrue(scenario.overlaps(BLOCK, [0.5, 0.14, 0], 0.06))
        self.assertFalse(scenario.overlaps(BLOCK, [0.5, 0.17, 0], 0.06))
        self.assertFalse(scenario.overlaps(dict(BLOCK, yaw=math.pi / 2), [0.5, 0.14, 0], 0.06))

    def test_interpolate_and_cut(self):
        frames = [dict(t=0, q=[0.0], held=False), dict(t=1, q=[0.1], held=False), dict(t=1, q=[0.1], held=True)]
        fine = list(scenario.interpolate(frames))
        self.assertEqual((len(fine), fine[0], fine[-1]), (7, frames[0], frames[-1]))
        shown = scenario.cut(frames, dict(fine[2], obstacle={}))
        self.assertEqual([f['t'] for f in shown], [0, 0.4])
        self.assertEqual(set(shown[-1]), {'t', 'q', 'held'})

    def test_load(self):
        data = scenario.load('collision')
        self.assertEqual(data['obstacles'][0]['id'], 'obstacle/virtual_1')
        self.assertEqual(scenario.names(), ['none', 'collision'])
        self.assertEqual(scenario.load('none')['obstacles'], [])
        for bad in ('../collision', 'missing'):
            with self.assertRaises(ValueError):
                scenario.load(bad)
        with tempfile.TemporaryDirectory() as folder:
            Path(folder, 'x.yaml').write_text('frame_id: link_base\ntrigger: unknown\n', encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'trigger'):
                scenario.load('x', folder)

    def test_record(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder, 'log.csv')
            scenario.record('collision', path)
            scenario.record('none', path)
            rows = path.read_text(encoding='utf-8').splitlines()
        self.assertEqual([r.split(',')[1] for r in rows], ['scenario', 'collision', 'none'])
        self.assertIn('+09:00', rows[1])


if __name__ == '__main__':
    unittest.main()
