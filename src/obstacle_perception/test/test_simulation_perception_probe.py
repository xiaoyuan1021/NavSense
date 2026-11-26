import contextlib
import enum
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import check_simulation_perception as probe


class SimulationPerceptionProbeTest(unittest.TestCase):
    def test_camera_metadata_keeps_layout_and_calibration(self):
        header = SimpleNamespace(stamp=SimpleNamespace(sec=2, nanosec=7), frame_id='optical')
        image = SimpleNamespace(header=header, width=2, height=3, encoding='16UC1',
                                step=6, is_bigendian=1, data=bytes(18))
        record = probe.message_metadata('depth', image)
        self.assertEqual(record['stamp'], 2_000_000_007)
        self.assertEqual(record['step'], 6)
        self.assertEqual(record['encoding'], '16UC1')
        self.assertEqual(record['is_bigendian'], 1)
        self.assertEqual(record['data_bytes'], 18)
        self.assertEqual(record['expected_data_bytes'], 18)
        info = SimpleNamespace(header=header, width=2, height=3, k=tuple(range(9)),
                               d=(0.1, 0.2), p=tuple(range(12)), distortion_model='plumb_bob')
        metadata = probe.message_metadata('info', info)
        self.assertEqual(metadata['K'], list(range(9)))
        self.assertEqual(metadata['D'], [0.1, 0.2])
        self.assertEqual(metadata['P'], list(range(12)))
        self.assertEqual(metadata['distortion_model'], 'plumb_bob')

    def test_qos_records_profiles_and_tolerates_unavailable_api(self):
        class Policy(enum.IntEnum):
            RELIABLE = 1
            VOLATILE = 2
        endpoint = SimpleNamespace(node_name='camera', node_namespace='/',
                                   qos_profile=SimpleNamespace(reliability=Policy.RELIABLE,
                                                               durability=Policy.VOLATILE, depth=5))
        errors = {}
        node = SimpleNamespace(get_publishers_info_by_topic=lambda _: [endpoint])
        records = probe.publisher_metadata(node, errors)
        self.assertFalse(errors)
        self.assertEqual(records[probe.TOPICS['depth']][0]['qos'],
                         {'reliability': 'RELIABLE', 'durability': 'VOLATILE', 'depth': 5})
        errors = {}
        unavailable = probe.publisher_metadata(object(), errors)
        self.assertTrue(all(value is None for value in unavailable.values()))
        self.assertEqual(len(errors), len(probe.TOPICS))

    def test_duration_rejects_unbounded_or_nonfinite_sampling(self):
        for duration in ('0', '-1', 'nan', 'inf', '61'):
            with self.subTest(duration=duration), patch.object(probe, 'check') as check:
                with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as raised:
                    probe.main(['--duration', duration])
                self.assertEqual(raised.exception.code, 2)
                check.assert_not_called()

    def test_json_output_is_exclusive_and_preserves_check_exit_status(self):
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / 'probe.json'
            report = {'ok': False, 'counts': {'depth': 2}, 'diagnostic_errors': {}}
            with patch.object(probe, 'check', return_value=report) as check:
                with contextlib.redirect_stdout(io.StringIO()) as stdout:
                    self.assertEqual(probe.main(['--duration', '0.5', '--output', str(target)]), 1)
                check.assert_called_once_with(0.5)
                self.assertEqual(json.loads(stdout.getvalue()), report)
                self.assertEqual(json.loads(target.read_text(encoding='utf-8')), report)
            original = target.read_bytes()
            with patch.object(probe, 'check') as check, contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(probe.main(['--output', str(target)]), 2)
                check.assert_not_called()
            self.assertEqual(target.read_bytes(), original)


if __name__ == '__main__':
    unittest.main()
