import importlib.util
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location('sensor_probe', Path(__file__).with_name('run_sensor_probe.py'))
probe = importlib.util.module_from_spec(spec)
spec.loader.exec_module(probe)


class ShutdownReportTests(unittest.TestCase):
    def audit(self, lines):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'simulation.log'
            path.write_text('\n'.join(lines), encoding='utf-8')
            return probe.launch_shutdown_evidence(path)

    def test_clean_children_pass(self):
        report = self.audit([
            '[INFO] [gzserver-1]: process started with pid [101]',
            '[INFO] [camera-2]: process started with pid [102]',
            "[INFO] [gzserver-1]: sending signal 'SIGINT' to process[gzserver-1]",
            '[INFO] [camera-2]: process has finished cleanly [pid 102]',
            '[INFO] [gzserver-1]: process has finished cleanly [pid 101]',
        ])
        self.assertTrue(report['ok'])
        self.assertEqual(report['clean_children'], ['camera-2', 'gzserver-1'])

    def test_internal_escalation_rejects_even_if_child_later_exits_cleanly(self):
        report = self.audit([
            '[INFO] [gzserver-1]: process started with pid [101]',
            "[ERROR] [gzserver-1]: process[gzserver-1] failed to terminate '5' seconds after receiving 'SIGINT', escalating to 'SIGTERM'",
            "[INFO] [gzserver-1]: sending signal 'SIGTERM' to process[gzserver-1]",
            '[INFO] [gzserver-1]: process has finished cleanly [pid 101]',
        ])
        self.assertFalse(report['ok'])
        self.assertEqual([issue['line'] for issue in report['issues']], [2, 3])
        self.assertTrue(all(issue['kind'] == 'internal_escalation' for issue in report['issues']))

    def test_nonzero_child_exit_retains_returncode_and_source_line(self):
        report = self.audit([
            '[INFO] [bt_navigator-1]: process started with pid [101]',
            "[ERROR] [bt_navigator-1]: process has died [pid 101, exit code -15, cmd '/opt/ros/test'].",
        ])
        self.assertFalse(report['ok'])
        self.assertEqual(report['issues'][0]['returncode'], -15)
        self.assertEqual(report['issues'][0]['line'], 2)
        self.assertEqual(len(report['issues']), 1)

    def test_missing_exit_record_is_not_success(self):
        report = self.audit(['[INFO] [camera-2]: process started with pid [102]'])
        self.assertFalse(report['ok'])
        self.assertEqual(report['issues'][0]['kind'], 'unconfirmed_child_exit')

    def test_missing_or_empty_log_is_not_success(self):
        self.assertFalse(self.audit([])['ok'])
        with tempfile.TemporaryDirectory() as directory:
            self.assertFalse(probe.launch_shutdown_evidence(Path(directory) / 'missing')['ok'])

    def test_already_failed_leader_is_not_graceful_without_signals(self):
        group = SimpleNamespace(name='simulation', pgid=123,
                                running=lambda: False, poll=lambda: 7)
        with patch.object(probe.signal, 'SIGKILL', 9, create=True):
            report = probe.stop_group(group)
        self.assertTrue(report['stopped'])
        self.assertFalse(report['graceful'])
        self.assertEqual(report['signals'], [])


if __name__ == '__main__':
    unittest.main(verbosity=2)
