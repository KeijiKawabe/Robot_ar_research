import math
import os
import unittest
from dataclasses import replace
from unittest.mock import AsyncMock, Mock, patch

from app.arrangement import move_target, observe
from app.task_protocol import Command, validate
with patch.dict(os.environ, BRIDGE='mock', LLM='keyword'):
    from app.main import Server


class MoveTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        with patch.dict(os.environ, BRIDGE='mock', LLM='keyword'):
            self.server = Server()
        self.bridge = self.server.bridge
        self.bridge.send_pick = Mock()
        self.server.hub.broadcast = AsyncMock()
        self.camera = [[0,-1,0,.4], [-1,0,0,0], [0,0,-1,.8]]
        self.bridge._set_scene(dict(camera_to_base=self.camera, objects=[
            dict(id=k, position=[x,y,.025], size=[.05]*3)
            for k,x,y in [('red',.38,.12), ('green',.28,-.12), ('blue',.48,-.12)]]))
        self.boxes = observe(self.bridge.scene)
        self.step = Command('move', 'red', direction='screen_down', distance_m=.03)

    def test_schema(self):
        for change in [dict(place_id='A'), dict(reference_id='blue'), dict(direction='toward'),
                       dict(direction='between', object_ids=['blue','green']),
                       dict(direction='between', distance_m=None, object_ids=['blue','red']),
                       dict(direction='between', distance_m=None, object_ids=['blue','blue']),
                       dict(direction='away', reference_id='red'), dict(action='pick'),
                       dict(direction='up'), dict(spacing=.05), dict(object_ids=['green']),
                       *[dict(distance_m=x) for x in (None, True, .001, -.03, .31, float('nan'))]]:
            cmd = validate({**self.step.decision(), **change}, self.bridge.scene, [])
            self.assertEqual(cmd.action, 'none', change)

    def test_vectors(self):
        for direction,x,y in [('screen_down',.35,.12), ('screen_up',.41,.12),
                              ('screen_left',.38,.15), ('screen_right',.38,.09),
                              ('near',.35,.12), ('far',.41,.12), ('left',.38,.15), ('right',.38,.09)]:
            target = move_target(self.boxes, replace(self.step, direction=direction), self.camera)
            self.assertAlmostEqual(target.x, x)
            self.assertAlmostEqual(target.y, y)
        # An oblique camera: image x must be constant for a vertical shift.
        camera = [[1,0,0,.3], [0,-.8,-.6,0], [0,.6,-.8,.8]]
        target = move_target(self.boxes, self.step, camera)
        def image_x(box):
            return (box.x-.3)/(-.6*box.y+.8*.775)
        self.assertAlmostEqual(image_x(target), image_x(self.boxes['red']))
        self.assertLess(target.y, .12)
        self.assertAlmostEqual(math.hypot(target.x-.38, target.y-.12), .03)

    def test_other_boxes(self):
        middle = Command('move','red',direction='between',object_ids=['green','blue'])
        target = move_target(self.boxes, middle)
        self.assertAlmostEqual(target.x, .38)
        self.assertAlmostEqual(target.y, -.12)
        for direction,delta in [('toward',-.03),('away',.03)]:
            cmd = replace(self.step, direction=direction, reference_id='blue')
            target = move_target(self.boxes, cmd)
            self.assertAlmostEqual(math.hypot(target.x-.48,target.y+.12), .26+delta)
        for cmd in [replace(self.step, direction='left', distance_m=.25),
                    replace(self.step, direction='toward', reference_id='blue', distance_m=.25),
                    replace(self.step, direction='toward', reference_id='blue', distance_m=.30)]:
            with self.assertRaises(ValueError):
                move_target(self.boxes, cmd)

    async def test_dispatch(self):
        self.server.interpreter.interpret = AsyncMock(return_value=self.step)
        await self.server.handle(AsyncMock(), dict(type='utterance', view='camera',
                                                 text='赤い色のボックスを少し下にずらしてください。'))
        req = self.bridge.send_pick.call_args.args[0]
        self.assertEqual(req['place']['position'], [.35,.12,0])
        self.assertEqual(req['object_id'], 'red')

    async def test_away_is_not_release(self):
        self.server.interpreter.interpret = AsyncMock(return_value=Command('release'))
        await self.server.utterance(AsyncMock(), '赤い箱を青から少し離して')
        self.bridge.send_pick.assert_not_called()

    async def test_no_fallback(self):
        for camera in [None, [[0]*4]*3, self.camera]:
            self.bridge.scene['camera_to_base'] = camera
            cmd = Command('pick','red') if camera == self.camera else self.step
            self.server.interpreter.interpret = AsyncMock(return_value=cmd)
            await self.server.utterance(AsyncMock(), '赤い箱を少し下にずらして', view='camera')
            self.bridge.send_pick.assert_not_called()
