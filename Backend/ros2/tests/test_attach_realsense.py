import unittest
from unittest.mock import Mock
from scripts.attach_realsense import attach


class AttachTests(unittest.TestCase):
    def setUp(self):
        self.run = Mock()
        self.run.return_value.returncode = 0
        self.camera = dict(InstanceId=r'USB\VID_8086&PID_0B07\123', BusId='2-3',
                           ClientIPAddress=None, PersistedGuid='shared')

    def test_reconnect(self):
        for bus in ('2-3', '4-6'):
            attach([dict(self.camera, BusId=bus)], self.run)
        self.assertEqual(self.run.call_count, 2)
        self.assertEqual(self.run.call_args.args[0][1:],
                         ['attach', '--wsl', '--hardware-id', '8086:0b07'])

    def test_skip(self):
        for change in (dict(BusId=None), dict(ClientIPAddress='172.0.0.1'),
                       dict(PersistedGuid=None), dict(InstanceId=r'USB\VID_046D&PID_082D\123')):
            attach([dict(self.camera, **change)], self.run)
        attach([self.camera, self.camera], self.run)
        self.run.assert_not_called()
