import os
import unittest
from unittest.mock import AsyncMock, Mock, patch

with patch.dict(os.environ, BRIDGE='mock', LLM='keyword'):
    from app import main
    from app.main import Server
from app.task_protocol import Command


class QuestVoiceTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        env = patch.dict(os.environ, BRIDGE='mock', LLM='keyword', GHOST_PREVIEW='true')
        env.start()
        self.addCleanup(env.stop)
        self.server = Server()
        self.server.bridge.scene = {'objects': [{'id': 'box_red', 'label': '赤い箱'}]}
        self.server.bridge.place_targets = [{'id': 'A'}]
        self.server.bridge.send_pick = Mock()
        self.server.bridge.pick_executor_count = lambda: 1
        self.events = []
        self.server.hub.broadcast = AsyncMock(side_effect=self.events.append)
        self.ws = AsyncMock()

    async def say(self, command, source='quest'):
        self.events.clear()
        self.server.interpreter.interpret = AsyncMock(return_value=command)
        await self.server.handle(self.ws, {'type': 'utterance', 'text': '赤い箱', 'ack': True, 'source': source})
        return next(e for e in self.events if e['type'] == 'utterance_result')

    async def test_asks_where_then_uses_the_answer(self):
        result = await self.say(Command('pick', 'box_red'))
        self.assertEqual((result['action'], result['reason'], result['object_id']),
                         ('clarify', 'missing_place', 'box_red'))
        self.assertEqual(result['reply'], '赤い箱をどこに置きますか？')
        self.server.bridge.send_pick.assert_not_called()
        await self.say(Command('pick', 'box_red', 'A'))
        history = self.server.interpreter.interpret.call_args.args[3]
        self.assertEqual(history[0]['object_id'], 'box_red')
        self.assertEqual(self.server.bridge.send_pick.call_args.args[0]['place_id'], 'A')
        ack = self.ws.send_json.call_args.args[0]
        self.assertEqual(ack['request_id'], self.events[-1]['request_id'])

    async def test_browser_keeps_pick_only_outside_ghost(self):
        with patch.dict(os.environ, GHOST_PREVIEW='false'):
            await self.say(Command('pick', 'box_red'), source='web')
        self.server.bridge.send_pick.assert_called_once()

    async def test_real_arm_needs_ghost(self):
        with patch.object(main, 'MODE', 'real'):
            with patch.dict(os.environ, GHOST_PREVIEW='false'):
                result = await self.say(Command('pick', 'box_red', 'A'))
                self.assertEqual(result['reason'], 'unsupported')
                self.server.bridge.send_pick.assert_not_called()
            await self.say(Command('pick', 'box_red', 'A'))
        self.server.bridge.send_pick.assert_called_once()

    async def test_other_operations_are_not_sent(self):
        for command in (Command('release'), Command('arrange', object_ids=['box_red', 'x'], spacing=.03)):
            await self.say(command)
        self.server.bridge.send_pick.assert_not_called()


if __name__ == '__main__':
    unittest.main()
