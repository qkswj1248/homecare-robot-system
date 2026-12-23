import unittest
from unittest.mock import patch

import floor_report as report


class TestFloorReport(unittest.TestCase):
    def setUp(self):
        self.clock = 0
        self.messages = []
        self.eid = 'evt-20261215-0017'
        self.live = True
        self.ended = False
        self.upgrade = 15
        self.inputs = iter(['\n', 'end\n'])

    def events(self, eid):
        found = dict(type='person_found', severity='suspected', detail=dict(stream_id=eid),
                     evidence=dict(surface='floor', posture='unknown'))
        lying = dict(type='assessment_updated', severity='suspected',
                     evidence=dict(surface='floor', posture='lying', activity='stationary'))
        rows = [found]
        if self.clock >= 9:
            rows.append(lying)
        if self.clock >= self.upgrade:
            rows.append(dict(lying, severity='emergency'))
        if self.ended and self.clock >= 20:
            rows.append(dict(type='emergency_ended'))
        return rows

    def sleep(self, seconds):
        self.clock += seconds
        self.assertLess(self.clock, 100)

    def run_scene(self, interactive):
        def path(sid):
            self.assertEqual(sid, self.eid)
            return dict(ready=self.live, readers=['viewer'] if self.clock >= 2 else [])

        with patch.object(report, 'time') as timer, patch.object(report, 'open_watch') as browser, \
                patch.object(report.select, 'select', return_value=([1], [], [])), \
                patch.object(report.sys, 'stdin') as stdin:
            timer.monotonic.side_effect = lambda: self.clock
            timer.sleep.side_effect = self.sleep
            stdin.readline.side_effect = self.inputs
            result = report.floor_report(self.eid, self.events, path, self.messages.append, interactive, 8)
            if interactive and self.live:
                browser.assert_called_once_with('http://localhost:8889/' + self.eid + '/')
            else:
                browser.assert_not_called()
            return result

    def test_unknown_then_lying_then_emergency(self):
        self.assertEqual(self.run_scene(True), (True, False))
        self.assertEqual(self.clock, 15.5)  # Enter alone at 15s did not release
        for word in ['unknown', 'lying', 'emergency', 'MediaMTX', 'Mock']:
            self.assertTrue(any(word in line for line in self.messages))

    def test_external_release_after_late_upgrade(self):
        self.upgrade = 52
        self.ended = True
        self.inputs = iter([])
        with patch.object(report, 'release_requested', return_value=False):
            self.assertEqual(self.run_scene(True), (False, True))

    def test_late_upgrade_keeps_monitoring(self):
        self.upgrade = 52
        with patch.object(report, 'release_requested', side_effect=lambda: self.clock >= 55):
            self.assertEqual(self.run_scene(True), (True, False))
        self.assertEqual(self.clock, 55)

    def test_stream_id_without_video_fails(self):
        self.live = False
        self.assertEqual(self.run_scene(False), (False, False))

    def test_automatic_hold(self):
        self.assertEqual(self.run_scene(False), (True, False))
        self.assertEqual(self.clock, 23)


if __name__ == '__main__':
    unittest.main()
