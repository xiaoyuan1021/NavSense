import copy
from pathlib import Path
import sys
import unittest

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'tools'))
from compare_baselines import compare, load_cases, aggregate
from replay_changes import replay


class BaselineComparisonTests(unittest.TestCase):
    def setUp(self):
        self.cases = load_cases(PACKAGE / 'data/ablation_manifest.json')

    def test_single_frame_new_object_confirmed_immediately(self):
        result = replay(self.cases[0]['observations'], 'single_frame')
        added = [e for e in result['events'] if e['kind'] == 'added']
        self.assertEqual(len(added), 1)
        self.assertEqual(added[0]['timestamp_ns'], 400_000_000)
        self.assertEqual(len(added[0]['supporting_observations']), 1)
        self.assertEqual(result['effective_config']['confirmations'], 1)

    def test_transient_miss_exposes_multiframe_benefit(self):
        data = self.cases[2]['observations']
        single = replay(data, 'single_frame')
        self.assertEqual([e['kind'] for e in single['events']], ['removed', 'reappeared'])
        self.assertFalse(replay(data, 'multiframe')['events'])
        self.assertFalse(replay(data)['events'])

    def test_occlusion_exposes_visibility_benefit(self):
        data = self.cases[1]['observations']
        self.assertEqual(replay(data, 'multiframe')['events'][0]['timestamp_ns'], 300_000_000)
        self.assertEqual(replay(data)['events'][0]['timestamp_ns'], 1_200_000_000)

    def test_all_modes_keep_localization_and_detector_gates(self):
        for gate in ('localization_ok', 'detections_valid'):
            data = copy.deepcopy(self.cases[1]['observations'])
            for frame in data['frames']:
                frame[gate] = False
            for mode in ('single_frame', 'multiframe', 'visibility'):
                with self.subTest(gate=gate, mode=mode):
                    self.assertFalse(replay(data, mode)['events'])

    def test_comparison_is_reproducible_and_does_not_mutate_cases(self):
        original = copy.deepcopy(self.cases)
        result = compare(self.cases)
        self.assertEqual(result, compare(self.cases))
        self.assertEqual(original, self.cases)
        self.assertEqual(result['patrol_count'], 4)
        for mode, counts in [('single_frame', (2, 4, 2)), ('multiframe', (2, 2, 2)),
                             ('visibility', (4, 0, 0))]:
            metrics = result['summary'][mode]['overall']
            self.assertEqual(tuple(metrics[k] for k in ('tp', 'fp', 'fn')), counts)
        self.assertEqual(result['summary']['single_frame']['mean_false_alarms_per_patrol'], 1)

    def test_aggregation_weights_by_events_not_cases(self):
        result = aggregate([{'tp': 1, 'fp': 2, 'fn': 0, 'mean_confirmation_delay_s': .1},
                            {'tp': 3, 'fp': 0, 'fn': 1, 'mean_confirmation_delay_s': .3}])
        self.assertAlmostEqual(result['mean_confirmation_delay_s'], .25)
        self.assertAlmostEqual(result['precision'], 4/6)
        self.assertAlmostEqual(result['recall'], 4/5)

    def test_rejects_empty_or_duplicate_cases_and_unknown_mode(self):
        for cases in ([], [self.cases[0], self.cases[0]]):
            with self.assertRaises(ValueError):
                compare(cases)
        with self.assertRaises(ValueError):
            replay(self.cases[0]['observations'], 'typo')

    def test_multiframe_mode_cannot_silently_become_single_frame(self):
        data = copy.deepcopy(self.cases[0]['observations'])
        data['config'] = {'confirmations': 1}
        for mode in ('multiframe', 'visibility'):
            with self.assertRaises(ValueError):
                replay(data, mode)


if __name__ == '__main__':
    unittest.main()
