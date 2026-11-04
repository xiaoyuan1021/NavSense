import itertools
from pathlib import Path
import random
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from detection_metrics import match_detections


class DetectionMetricsTests(unittest.TestCase):
    def test_one_detection_cannot_count_for_two_objects(self):
        result = match_detections([(0, 0), (0.2, 0)], [(0.1, 0)], 0.6)
        self.assertEqual(result.true_positives, 1)
        self.assertEqual(result.recall, 0.5)
        self.assertEqual(result.false_negatives, 1)
        self.assertEqual(result.false_positives, 0)

    def test_reassignment_finds_both_objects(self):
        # First truth can match either; second can only match detection zero.
        result = match_detections([(0, 0), (0.8, 0)], [(0.2, 0), (-0.5, 0)], 0.7)
        self.assertEqual({(g, d) for g, d, _ in result.matches}, {(0, 1), (1, 0)})

    def test_minimum_distance_among_full_matchings(self):
        result = match_detections([(0, 0), (1, 0)], [(0.9, 0), (0.1, 0)], 2)
        self.assertEqual({(g, d) for g, d, _ in result.matches}, {(0, 1), (1, 0)})
        self.assertAlmostEqual(sum(d for _, _, d in result.matches), 0.2)

    def test_extra_detection_is_false_positive(self):
        result = match_detections([(0, 0)], [(0, 0), (0.1, 0), (8, 0)], 0.5)
        self.assertEqual(result.false_positives, 2)
        self.assertEqual(result.recall, 1)

    def test_empty_truth_has_undefined_recall(self):
        result = match_detections([], [(1, 1)], 0.5)
        self.assertIsNone(result.recall)
        self.assertEqual(result.false_positives, 1)

    def test_no_detection_means_all_truth_missed(self):
        result = match_detections([(1, 1), (2, 2)], [], 0.5)
        self.assertEqual(result.recall, 0)
        self.assertEqual(result.false_negatives, 2)

    def test_radius_boundary_is_inclusive(self):
        self.assertEqual(match_detections([(0, 0)], [(0.5, 0)], 0.5).true_positives, 1)
        self.assertEqual(match_detections([(0, 0)], [(0.501, 0)], 0.5).true_positives, 0)

    def test_invalid_inputs_rejected(self):
        for radius in (0, -1, float('inf'), float('nan')):
            with self.assertRaises(ValueError):
                match_detections([], [], radius)
        for point in ((float('nan'), 1), (float('inf'), 0), (1, 2, 3)):
            with self.assertRaises(ValueError):
                match_detections([point], [], 0.5)

    def test_matches_exhaustive_optimum_for_small_scenes(self):
        rng = random.Random(42)
        for _ in range(40):
            truth = [(rng.random(), rng.random()) for _ in range(3)]
            detections = [(rng.random(), rng.random()) for _ in range(3)]
            radius = 0.6
            result = match_detections(truth, detections, radius)
            candidates = []
            for count in range(4):
                for gt_ids in itertools.combinations(range(3), count):
                    for det_ids in itertools.permutations(range(3), count):
                        costs = [((truth[g][0] - detections[d][0])**2 +
                                  (truth[g][1] - detections[d][1])**2)**0.5
                                 for g, d in zip(gt_ids, det_ids)]
                        if all(c <= radius for c in costs):
                            candidates.append((-count, sum(costs)))
            expected = min(candidates)
            self.assertEqual(result.true_positives, -expected[0])
            self.assertAlmostEqual(sum(d for _, _, d in result.matches), expected[1])


if __name__ == '__main__':
    unittest.main()
