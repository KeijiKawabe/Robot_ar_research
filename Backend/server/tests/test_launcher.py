import os
import unittest
from unittest.mock import patch

from fastapi.testclient import TestClient
from starlette.websockets import WebSocketDisconnect

from app import launcher
with patch.dict(os.environ, BRIDGE='mock', LLM='keyword'):
    from app import main


class LauncherTests(unittest.TestCase):
    def setUp(self):
        with_state = patch.multiple(launcher, selected=None, robot_ip='192.0.2.1')
        with_state.start()
        self.addCleanup(with_state.stop)
        self.addCleanup(setattr, launcher.web, 'should_exit', False)
        self.client = TestClient(launcher.app)

    def choose(self, mode, ip=''):
        return self.client.post('/api/runtime', json={'mode': mode, 'confirm_ip': ip})

    def test_only_one_choice(self):
        self.assertIn('Simulation', self.client.get('/real').text)
        self.assertEqual(self.choose('other').status_code, 400)
        self.assertEqual(self.choose('simulation').status_code, 200)
        self.assertEqual(self.choose('real', '192.0.2.1').status_code, 409)
        self.assertEqual(launcher.selected, 'simulation')

    def test_real_requires_current_address(self):
        for address in ('', '192.0.2.2'):
            self.assertEqual(self.choose('real', address).status_code, 400)
            self.assertFalse(launcher.web.should_exit)
        self.assertEqual(self.choose('real', '192.0.2.1').status_code, 200)
        self.assertTrue(launcher.web.should_exit)

    @patch.object(main, 'MODE', 'real')
    def test_stale_controls_cannot_target_real(self):
        with TestClient(main.app) as client:
            run = client.get('/api/runtime').json()['run_id']
            for page in ('/', '/real', '/chat', '/rviz'):
                self.assertIn(run, client.get(page).text)
            for headers in ({}, {'X-MangAR-Run': 'old'}):
                for action in ('pick', 'hover', 'release', 'home', 'jog'):
                    response = client.post('/api/' + action, headers=headers, json={})
                    self.assertEqual(response.status_code, 409)
            for url in ('/ws', '/ws?run=old'):
                with self.assertRaises(WebSocketDisconnect), client.websocket_connect(url):
                    self.fail('stale WebSocket accepted')
            with client.websocket_connect('/ws?run=' + run) as ws:
                self.assertEqual(ws.receive_json()['type'], 'hello')
            with patch.object(main.server, 'home', return_value={'ok': True}):
                response = client.post('/api/home', headers={'X-MangAR-Run': run})
                self.assertEqual(response.status_code, 200)
