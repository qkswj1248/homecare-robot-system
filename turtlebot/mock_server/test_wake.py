"""Run with python mock_server/test_wake.py. No ROS or existing server required."""
import json
from pathlib import Path
import threading
import unittest
from types import SimpleNamespace
from urllib.error import HTTPError
from urllib.request import urlopen

import mock_server as server


class WakeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        http = server.ThreadingHTTPServer(('127.0.0.1', 0), server.Handler)
        cls.url = f'http://127.0.0.1:{http.server_port}/mock/wake'
        threading.Thread(target=http.serve_forever, daemon=True).start()
        cls.addClassCleanup(http.server_close)
        cls.addClassCleanup(http.shutdown)

    def setUp(self):
        server.S = server.State()
        server.ARGS = SimpleNamespace(quiet=30, log=None)
        path = Path(__file__).resolve().parents[1] / 'tools/sim/wake_demo.json'
        self.data = dict(json.loads(path.read_text()), run_id='demo')

    def replay(self, **kwargs):
        with urlopen(self.url, json.dumps(dict(self.data, **kwargs)).encode(), timeout=3) as r:
            return json.load(r)

    def test_delay_and_retry(self):
        result = self.replay()
        print(result)
        self.assertEqual(result['mean'], '06:32')
        self.assertEqual([f['state'] for f in result['frames']], ['waiting'] * 4 + ['delayed'])
        self.assertEqual(self.replay(), result)
        self.assertEqual(len(server.S.commands), 1)
        msg = server.handle_heartbeat(dict(boot_id='b', seq=1, robot_id='demo', mode='idle',
                                           nav_state='idle', room='living', battery=90, modules={}, docked=True))
        self.assertEqual(msg['command'], 'check_resident')
        self.assertEqual(msg['command_id'], result['command_id'])

    def test_normal(self):
        result = self.replay(today_first_activity='06:35')
        self.assertEqual(result['frames'][-1]['state'], 'awake')
        self.assertFalse(server.S.commands)

    def test_personalized(self):
        self.assertIsNone(self.replay(first_activity=['08:30'] * 14)['command_id'])
        self.assertIsNone(self.replay(first_activity=['06:30'] * 14, timeline=['07:30'])['command_id'])
        self.assertIsNone(self.replay(first_activity=['05:30', '07:30'] * 7)['command_id'])
        self.assertFalse(server.S.commands)

    def test_invalid(self):
        for override in [dict(first_activity=[]), dict(timeline=['08:00', '07:00']),
                         dict(today_first_activity='25:10')]:
            with self.assertRaises(HTTPError) as err:
                self.replay(**override)
            self.assertEqual(err.exception.code, 400)
        self.assertFalse(server.S.commands)


if __name__ == '__main__':
    unittest.main()
