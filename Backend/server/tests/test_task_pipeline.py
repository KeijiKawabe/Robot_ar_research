import json
import os
import unittest
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock, patch

from app.llm import ClaudeInterpreter
from app.task_protocol import Command, OUTPUT_SCHEMA, build_context, validate

with patch.dict(os.environ, BRIDGE='mock', LLM='keyword'):
    from app.main import Server


class PipelineTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        with patch.dict(os.environ, BRIDGE='mock', LLM='keyword'):
            self.server = Server()
        self.bridge = self.server.bridge
        self.bridge.scene = {'objects': [{'id': 'a_red'}, {'id': 'b_red'}]}
        self.bridge.place_targets = [{'id': 'A'}, {'id': 'B'}]
        self.bridge.send_pick = Mock()
        self.bridge.pick_executor_count = lambda: 1
        self.events = []
        self.server.hub.broadcast = AsyncMock(side_effect=self.events.append)
        self.ws = AsyncMock()

    def test_context(self):
        history = [{'text': str(i), 'candidate_object_ids': ['a_red', 'b_red']} for i in range(8)]
        ctx = json.loads(build_context('左', self.bridge.scene, self.bridge.place_targets, history))
        self.assertEqual(ctx['schema_version'], 1)
        self.assertEqual(ctx['history'][0]['utterance'], '2')
        self.assertEqual(ctx['history'][-1]['your_answer']['candidate_object_ids'], ['a_red', 'b_red'])
        self.assertEqual(ctx['capabilities']['max_actions'], 1)

    def test_bad_decisions(self):
        base = Command('pick', 'a_red').decision()
        for change in [{'action': 'move'}, {'object_id': []}, {'place_id': 'Z'}, {'steps': []},
                       {'reason': 'unclear'}, {'action': 'release'}, {'object_id': 'unknown'},
                       {'candidate_object_ids': ['a_red', 'b_red']}]:
            cmd = validate({**base, **change}, self.bridge.scene, self.bridge.place_targets)
            self.assertIn(cmd.action, ('none', 'clarify'), change)

    async def test_greeting_does_not_move_robot(self):
        await self.server.utterance(self.ws, 'こんにちは！')
        event = self.events[-2]
        self.assertEqual((event['state'], event['reason']), ('ignored', 'non_command'))
        self.assertEqual(event['reply'], 'こんにちは！')
        self.bridge.send_pick.assert_not_called()

    async def test_ambiguity(self):
        for text, reason in [('red', 'ambiguous_object'), ('a_red A B', 'ambiguous_place')]:
            await self.server.utterance(self.ws, text)
            self.assertEqual(self.events[-2]['state'], 'needs_input')
            self.assertEqual(self.events[-1]['reason'], reason)
        self.bridge.send_pick.assert_not_called()

    async def test_scene_change(self):
        async def interpret(*args):
            self.bridge.scene = {'objects': []}
            return Command('pick', 'a_red')
        self.server.interpreter.interpret = interpret
        await self.server.utterance(self.ws, '赤')
        self.assertEqual(self.events[-1]['reason'], 'missing_object')
        self.bridge.send_pick.assert_not_called()

    async def test_status_and_legacy_messages(self):
        await self.server.handle(self.ws, {'type': 'utterance', 'text': 'a_red を B に'})
        req = self.bridge.send_pick.call_args.args[0]
        rid = req['request_id']
        self.assertEqual(req['place_id'], 'B')
        await self.server.on_bridge_event({'type': 'pick_status', 'request_id': rid, 'state': 'failed'})
        events = [e for e in self.events if e['type'] == 'task_event']
        self.assertEqual([e['state'] for e in events], ['interpreting', 'resolved', 'sent', 'failed'])
        self.assertEqual({e['request_id'] for e in self.events}, {rid})
        self.assertIsNone(events[-1]['reason'])
        self.assertEqual(events[-1]['place_id'], 'B')
        self.assertEqual(self.events[-1]['type'], 'pick_status')

    async def test_structured_release(self):
        client = Mock()
        response = SimpleNamespace(stop_reason='end_turn', content=[
            SimpleNamespace(type='text', text=json.dumps(Command('release').decision()))])
        client.messages.create = AsyncMock(return_value=response)
        with patch.dict(os.environ, LLM_FALLBACK='0'):
            self.server.interpreter = ClaudeInterpreter(client)
        await self.server.utterance(self.ws, '離して')
        schema = client.messages.create.call_args.kwargs['output_config']['format']['schema']
        self.assertEqual(schema, OUTPUT_SCHEMA)
        self.assertEqual(self.bridge.send_pick.call_args.args[0]['action'], 'release')

    async def test_claude_code(self):
        from app.llm import make_interpreter
        proc = Mock(returncode=0)
        output = Command('pick', object_id='a_red').decision()
        proc.communicate = AsyncMock(return_value=(json.dumps({'structured_output': output}).encode(), None))
        with patch.dict(os.environ, {'LLM': 'auto', 'CLAUDE_CODE_OAUTH_TOKEN': 'test'}, clear=True), \
                patch('app.llm.shutil.which', return_value='/bin/claude'), \
                patch('app.llm.asyncio.create_subprocess_exec', return_value=proc) as spawn:
            self.server.interpreter = make_interpreter()
            await self.server.utterance(self.ws, '赤い箱を取って')
        args = spawn.call_args.args
        self.assertEqual(args[args.index('--tools') + 1], '')
        self.assertNotIn('test', args)
        self.assertEqual(self.bridge.send_pick.call_args.args[0]['object_id'], 'a_red')

    async def test_claude_code_error_does_not_pick(self):
        from app.llm import ClaudeCodeInterpreter
        self.server.interpreter = ClaudeCodeInterpreter('/bin/claude')
        proc = Mock(returncode=1)
        proc.communicate = AsyncMock(return_value=(b'{"is_error":true}', None))
        with patch('app.llm.asyncio.create_subprocess_exec', return_value=proc):
            await self.server.utterance(self.ws, 'a_red')
        self.bridge.send_pick.assert_not_called()
