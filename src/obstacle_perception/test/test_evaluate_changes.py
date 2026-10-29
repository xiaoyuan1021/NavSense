import copy
import json
from pathlib import Path
import sys
import unittest

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'tools'))
from evaluate_changes import evaluate
from replay_changes import replay


def prediction(stamp=200, x=0):
    return {'kind': 'added', 'category': 'box', 'frame_id': 'map',
            'timestamp_ns': stamp, 'before': None, 'after': [x, 0, 0]}


def annotation(start=100, end=300, x=0):
    return {'kind': 'added', 'category': 'box', 'frame_id': 'map',
            'onset_ns': start, 'deadline_ns': end, 'before': None, 'after': [x, 0, 0]}


def score(predictions, annotations, results=()):
    return evaluate({'schema_version': 1, 'events': predictions, 'results': results},
                    {'schema_version': 1, 'events': annotations})


class EvaluationTests(unittest.TestCase):
    def test_duplicate_prediction_counts_as_false_positive(self):
        result = score([prediction(), prediction()], [annotation()])
        self.assertEqual(result['overall']['tp'], 1)
        self.assertEqual(result['overall']['fp'], 1)
        self.assertEqual(result['overall']['precision'], .5)

    def test_maximum_matching_handles_overlapping_windows(self):
        # First prediction fits both annotations, second fits only first.
        result = score([prediction(200), prediction(250)], [annotation(), annotation(end=210)])
        self.assertEqual(result['overall']['tp'], 2)

    def test_wrong_category_frame_geometry_and_timing_do_not_match(self):
        for key, value in [('category', 'chair'), ('frame_id', 'odom'),
                           ('after', [5, 0, 0]), ('timestamp_ns', 99), ('timestamp_ns', 301)]:
            event = prediction()
            event[key] = value
            with self.subTest(key=key, value=value):
                result = score([event], [annotation()])
                self.assertEqual(result['overall']['fp'], 1)
                self.assertEqual(result['overall']['fn'], 1)

    def test_empty_denominators_are_not_perfect_scores(self):
        result = score([], [])
        self.assertIsNone(result['overall']['precision'])
        self.assertIsNone(result['overall']['recall'])
        self.assertIsNone(result['uncertainty']['ratio'])
        self.assertEqual(score([], [annotation()])['overall']['recall'], 0)

    def test_uncertainty_includes_suspected_missing_excludes_discarded(self):
        results = [{'states': [{'status': s} for s in
                    ('unchanged', 'uncertain', 'suspected_missing', 'discarded')]}]
        result = score([], [], results)
        self.assertEqual(result['uncertainty']['ratio'], 2/3)

    def test_delay_is_seconds_from_change_onset(self):
        result = score([prediction(500_000_000)], [annotation(100_000_000, 600_000_000)])
        self.assertAlmostEqual(result['overall']['mean_confirmation_delay_s'], .4)

    def test_invalid_annotations_rejected(self):
        for key, value in [('onset_ns', -1), ('deadline_ns', 0), ('after', [float('nan'), 0, 0])]:
            event = annotation()
            event[key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                score([], [event])

    def test_fixture_annotations_and_inputs_are_unchanged(self):
        for name, count in [('change_demo', 3), ('depth_change_demo', 1)]:
            data = json.loads((PACKAGE / f'data/observations/{name}.json').read_text(encoding='utf-8'))
            truth = json.loads((PACKAGE / f'data/annotations/{name}.truth.json').read_text(encoding='utf-8'))
            report = replay(data)
            original = copy.deepcopy((report, truth))
            result = evaluate(report, truth)
            self.assertEqual(result['overall']['tp'], count)
            self.assertEqual(result['overall']['fp'], 0)
            self.assertEqual(result['overall']['fn'], 0)
            self.assertAlmostEqual(result['overall']['mean_confirmation_delay_s'], .2)
            self.assertEqual((report, truth), original)


if __name__ == '__main__':
    unittest.main()
