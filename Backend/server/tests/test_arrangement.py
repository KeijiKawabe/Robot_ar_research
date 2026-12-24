import asyncio
import math
import os
import time
import unittest
from dataclasses import replace
from unittest.mock import AsyncMock, Mock, patch

from app.arrangement import move_order, observe, plan
from app.task_protocol import Command, validate

with patch.dict(os.environ, BRIDGE='mock', LLM='keyword'):
    from app.main import Server


class ArrangementTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        with patch.dict(os.environ, BRIDGE='mock', LLM='keyword'):
            self.server = Server()
        self.bridge = self.server.bridge
        self.bridge._set_scene({'objects': [
            dict(id='a', position=[.35, .15, .025], size=[.04, .04, .05],
                 orientation=[0, 0, .6, .8]),
            dict(id='b', position=[.45, -.15, .025], size=[.04, .08, .05])]})
        self.events = []
        self.server.hub.broadcast = AsyncMock(side_effect=self.events.append)
        self.bridge.send_pick = Mock()

    def test_geometry(self):
        boxes = observe(self.bridge.scene)
        targets = plan(boxes, ['a', 'b'], .03)
        a, b = targets.values()
        self.assertAlmostEqual(a.y-b.y-.02-.04, .03)
        self.assertEqual(a.x, b.x)
        self.assertTrue(a.matches(replace(a, yaw=math.pi)))
        self.assertFalse(a.matches(replace(a, yaw=.1)))
        self.assertEqual(move_order(targets, targets), [])
        boxes['b'] = a
        self.assertEqual(move_order(boxes, targets), ['b', 'a'])
        boxes['a'] = b
        with self.assertRaises(ValueError):
            move_order(boxes, targets)
        boxes['a'] = replace(a, x=.9)
        with self.assertRaises(ValueError):
            plan(boxes, ['a','b'], .04)

    def test_validation(self):
        cmd = Command('arrange', object_ids=['a', 'b'], spacing=.03).decision()
        for change in [dict(object_ids=['a','a']), dict(object_ids=['a','c']), dict(spacing=.01),
                       dict(spacing=float('nan')), dict(place_id='A'), dict(action='pick')]:
            self.assertEqual(validate({**cmd, **change}, self.bridge.scene, []).action, 'none')

    def test_replayed_camera_frame(self):
        data = dict(objects=self.bridge.scene['objects'], image_stamp=1, observed_ids=['a'])
        self.bridge._set_scene(data)
        with self.assertRaises(ValueError):
            observe(self.bridge.scene)
        self.bridge.scene['stamp'] = time.time()-5
        self.bridge._set_scene({**data, 'observed_ids': ['a','b']})
        with self.assertRaises(ValueError):
            observe(self.bridge.scene)

    async def run_command(self):
        await asyncio.wait_for(self.server.utterance(AsyncMock(), '箱を全部横一列に並べて'), 3)
        self.assertIsNone(self.server._arranging)
        return self.events[-1]['state']

    async def test_failed_stops_queue(self):
        def fail(req):
            asyncio.create_task(self.server.on_bridge_event(dict(
                type='pick_status', state='failed', request_id=req['request_id'])))
        self.bridge.send_pick.side_effect = fail
        self.assertEqual(await self.run_command(), 'failed')
        self.bridge.send_pick.assert_called_once()

    async def test_obstacle(self):
        self.bridge.scene['objects'].append(dict(id='c', position=[.40,.04,.025],
            size=[.05,.05,.05], orientation=[0,0,0,1]))
        self.server.interpreter.interpret = AsyncMock(return_value=Command(
            'arrange', object_ids=['a','b'], spacing=.03))
        self.assertEqual(await self.run_command(), 'failed')
        self.bridge.send_pick.assert_not_called()

    async def test_feedback_retry_and_serialization(self):
        requests = []

        async def complete(req):
            with self.assertRaises(ValueError):
                await self.server.home('http')
            await self.server.on_bridge_event(dict(type='pick_status', state='succeeded',
                                                   request_id=req['request_id']))
            x, y, _ = req['place']['position']
            if len(requests) == 1:
                x += .012
            for _ in range(2):
                await asyncio.sleep(.09)
                self.bridge._set_scene({'objects': [
                    dict(o, position=[x,y,.025], orientation=[0,0,0,1])
                    if o['id'] == req['object_id'] else o for o in self.bridge.scene['objects']]})

        def dispatch(req):
            requests.append(req)
            asyncio.create_task(complete(req))

        self.bridge.send_pick.side_effect = dispatch
        self.assertEqual(await self.run_command(), 'succeeded')
        self.assertEqual([r['object_id'] for r in requests], ['a','a','b'])
        self.assertEqual(len({r['request_id'] for r in requests}), 3)
        self.assertEqual(requests[0]['place']['orientation'], [0,0,0,1])

    async def test_already_aligned(self):
        for o, y in zip(self.bridge.scene['objects'], [.055, -.035]):
            o.update(position=[.4, y, .025], orientation=[0,0,0,1])
        self.assertEqual(await self.run_command(), 'succeeded')
        self.bridge.send_pick.assert_not_called()

    async def test_fixed_yaw_rejected(self):
        self.bridge.scene['yaw_measured'] = False
        self.assertEqual(await self.run_command(), 'failed')
        self.bridge.send_pick.assert_not_called()

    def test_relative_geometry(self):
        from app.arrangement import relative_target
        boxes = observe(self.bridge.scene)
        boxes['b'] = replace(boxes['b'], x=.40, y=0)
        a, b = boxes.values()
        for direction, dx, dy in [('near', -1, 0), ('far', 1, 0), ('left', 0, 1), ('right', 0, -1)]:
            cmd = Command('pick', 'a', reference_id='b', direction=direction)
            target = relative_target(boxes, cmd)
            self.assertAlmostEqual(target.x, b.x + dx*(a.extent()[0]+.02+.03))
            self.assertAlmostEqual(target.y, b.y + dy*(a.extent()[1]+.04+.03))
            self.assertEqual(target.yaw, a.yaw)
            exact = relative_target(boxes, replace(cmd, distance_m=.12))
            self.assertAlmostEqual(exact.x, b.x + dx*.12)
            self.assertAlmostEqual(exact.y, b.y + dy*.12)
        for distance in [.05, .4]:
            with self.assertRaises(ValueError):
                relative_target(boxes, replace(cmd, distance_m=distance))
        with self.assertRaises(ValueError):
            relative_target({**boxes, 'occupied': target}, cmd)

    def test_relative_validation(self):
        cmd = Command('pick', 'a', reference_id='b', direction='near').decision()
        for change in [dict(reference_id='a'), dict(reference_id='unknown'), dict(direction='up'),
                       dict(direction=None), dict(action='release'), dict(place_id='A'),
                       dict(distance_m=True), dict(distance_m=.1, spacing=.05), dict(spacing=.01)]:
            self.assertEqual(validate({**cmd, **change}, self.bridge.scene, []).action, 'none')

    async def test_relative_dispatch(self):
        cmd = Command('pick', 'a', reference_id='b', direction='near', spacing=.05)
        self.server.interpreter.interpret = AsyncMock(return_value=cmd)
        await self.server.utterance(AsyncMock(), 'aをbの手前に5cm空けて置いて')
        req = self.bridge.send_pick.call_args.args[0]
        self.assertEqual(req['place']['position'], [.3552, -.15, 0.])
        self.assertEqual(req['place']['orientation'], [0, 0, .6, .8])
        self.assertIsNone(req['place_id'])

    async def test_relative_rejects_changes(self):
        async def moved(*args):
            self.bridge._set_scene({'objects': [self.bridge.scene['objects'][0],
                dict(self.bridge.scene['objects'][1], position=[.35, -.15, .025])]})
            return Command('pick', 'a', reference_id='b', direction='near')
        self.server.interpreter.interpret = moved
        await self.server.utterance(AsyncMock(), 'aをbの手前に置いて')
        self.bridge.send_pick.assert_not_called()
        self.assertEqual(self.events[-1]['state'], 'rejected')

    async def test_relative_no_pick_only(self):
        self.server.interpreter.interpret = AsyncMock(return_value=Command('pick', 'a'))
        await self.server.utterance(AsyncMock(), 'aをbの手前に置いて')
        self.bridge.send_pick.assert_not_called()
