import copy
import json
from pathlib import Path
import sys
import unittest

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'tools'))
from depth_visibility import DepthView, VisibilityConfig
from replay_changes import replay


def view_data(depth=4.0):
    return {'reference_frame': 'map', 'timestamp_ns': 100, 'evidence': 'synthetic/depth/100',
            'width': 5, 'height': 5, 'fx': 2.0, 'fy': 2.0, 'cx': 2.0, 'cy': 2.0,
            'reference_to_camera': {'rotation': [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
                                    'translation': [0, 0, 0]},
            'depth_m': [[depth] * 5 for _ in range(5)]}


class DepthVisibilityTests(unittest.TestCase):
    def classify(self, depth, position=(0, 0, 2), timestamp=100):
        return DepthView(view_data(depth), 'map').classify(position, timestamp)

    def test_background_is_clear(self):
        result = self.classify(4)
        self.assertEqual(result['status'], 'clear')
        self.assertEqual(result['pixel'], [2, 2])
        self.assertEqual(result['valid_samples'], 9)

    def test_foreground_is_occluded(self):
        self.assertEqual(self.classify(1)['status'], 'occluded')

    def test_surface_at_target_is_not_removal_evidence(self):
        for depth in (1.9, 2, 2.1):
            self.assertEqual(self.classify(depth)['status'], 'unknown')

    def test_single_foreground_sample_blocks_clear(self):
        data = view_data()
        data['depth_m'][1][1] = 1
        self.assertEqual(DepthView(data, 'map').classify((0, 0, 2), 100)['status'], 'occluded')

    def test_invalid_depth_does_not_count_as_background(self):
        for value in (None, 0, -1, float('nan'), float('inf'), 11):
            data = view_data()
            data['depth_m'][2][2] = value
            with self.subTest(value=value):
                self.assertEqual(DepthView(data, 'map').classify((0, 0, 2), 100)['status'],
                                 'invalid_depth')

    def test_behind_outside_and_boundary(self):
        for position in ((0, 0, 0), (0, 0, -1), (10, 0, 2), (-2, 0, 2)):
            with self.subTest(position=position):
                self.assertEqual(self.classify(4, position)['status'], 'out_of_view')

    def test_target_outside_range(self):
        self.assertEqual(self.classify(4, (0, 0, 11))['status'], 'invalid_depth')

    def test_stale_and_future_depth(self):
        for stamp in (0, 200):
            view = DepthView(view_data(), 'map', VisibilityConfig(max_time_offset_ns=10))
            self.assertEqual(view.classify((0, 0, 2), stamp)['reason'], 'depth_time_mismatch')

    def test_reference_to_optical_rotation_and_translation(self):
        data = view_data()
        data['reference_to_camera'] = {
            'rotation': [[0, -1, 0], [0, 0, -1], [1, 0, 0]],
            'translation': [1, 0, -1]}
        result = DepthView(data, 'map').classify((3, 1, 0), 100)
        self.assertEqual(result['camera_position'], [0, 0, 2])
        self.assertEqual(result['pixel'], [2, 2])
        self.assertEqual(result['status'], 'clear')

    def test_depth_is_z_not_radial_distance(self):
        data = view_data(2.25)
        data['fx'] = .5
        result = DepthView(data, 'map').classify((2, 0, 2), 100)
        self.assertEqual(result['status'], 'clear')

    def test_rejects_invalid_calibration(self):
        variants = []
        for key, value in [('reference_frame', 'odom'), ('fx', 0), ('width', 4),
                           ('timestamp_ns', -1), ('evidence', '')]:
            data = view_data()
            data[key] = value
            variants.append(data)
        for rotation in ([[2, 0, 0], [0, 1, 0], [0, 0, 1]],
                         [[-1, 0, 0], [0, 1, 0], [0, 0, 1]]):
            data = view_data()
            data['reference_to_camera']['rotation'] = rotation
            variants.append(data)
        data = view_data()
        data['depth_m'][0][0] = '4'
        variants.append(data)
        for data in variants:
            with self.subTest(data=data), self.assertRaises(ValueError):
                DepthView(data, 'map')

    def test_rejects_invalid_configuration(self):
        for kwargs in ({'patch_radius': -1}, {'max_time_offset_ns': -1},
                       {'depth_margin_m': 0}, {'max_depth_m': float('nan')}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                VisibilityConfig(**kwargs)

    def demo(self):
        return json.loads((PACKAGE / 'data/observations/depth_change_demo.json').read_text(encoding='utf-8'))

    def test_demo_only_removes_after_three_background_frames(self):
        data = self.demo()
        result = replay(data)
        self.assertEqual(len(result['events']), 1)
        event = result['events'][0]
        self.assertEqual(event['kind'], 'removed')
        self.assertEqual(event['timestamp_ns'], 1_200_000_000)
        self.assertEqual([s['timestamp_ns'] for s in event['supporting_observations']],
                         [1_000_000_000, 1_100_000_000, 1_200_000_000])
        statuses = [r['visibility_checks']['obj-0001']['status'] for r in result['results']]
        self.assertEqual(statuses, ['occluded']*3 + ['unknown']*3 + ['invalid_depth']*3 + ['clear']*3)
        self.assertEqual(result, replay(data))

    def test_bad_localization_blocks_depth_based_removal(self):
        data = self.demo()
        data['frames'][-2]['localization_ok'] = False
        self.assertFalse(replay(data)['events'])

    def test_time_mismatch_breaks_clear_streak(self):
        data = self.demo()
        data['frames'][-2]['depth_view']['timestamp_ns'] = 0
        self.assertFalse(replay(data)['events'])

    def test_detection_overrides_clear_negative_evidence(self):
        data = self.demo()
        data['frames'][-2]['detections'] = copy.deepcopy(data['baseline']['detections'])
        self.assertFalse(replay(data)['events'])

    def test_rejects_manual_and_automatic_visibility_together(self):
        data = self.demo()
        data['frames'][0]['visibility'] = {'obj-0001': 'clear'}
        with self.assertRaises(ValueError):
            replay(data)

    def test_one_depth_capture_reused_by_three_frames_does_not_remove(self):
        data = self.demo()
        source = data['frames'][-1]
        data['frames'] = []
        for stamp in (1_000_000_000, 1_010_000_000, 1_020_000_000):
            frame = copy.deepcopy(source)
            frame['timestamp_ns'] = stamp
            frame['depth_view']['timestamp_ns'] = 1_000_000_000
            frame['depth_view']['evidence'] = f'alias/{stamp}'
            data['frames'].append(frame)
        result = replay(data)
        self.assertFalse(result['events'])
        self.assertEqual(result['results'][-1]['states'][0]['reason'], 'reused_or_out_of_order_visibility')
        for stamp in (1_030_000_000, 1_040_000_000):
            frame = copy.deepcopy(source)
            frame['timestamp_ns'] = frame['depth_view']['timestamp_ns'] = stamp
            data['frames'].append(frame)
        event = replay(data)['events'][0]
        self.assertEqual([o['visibility_timestamp_ns'] for o in event['supporting_observations']],
                         [1_000_000_000, 1_030_000_000, 1_040_000_000])

    def test_missing_detections_cannot_silently_remove_object(self):
        data = self.demo()
        del data['frames'][-1]['detections']
        with self.assertRaisesRegex(ValueError, 'explicit list'):
            replay(data)

    def test_detector_outage_breaks_depth_removal_streak(self):
        data = self.demo()
        data['frames'][-2]['detections_valid'] = False
        self.assertFalse(replay(data)['events'])


if __name__ == '__main__':
    unittest.main()
