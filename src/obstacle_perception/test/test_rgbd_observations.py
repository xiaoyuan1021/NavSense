import copy
import json
from pathlib import Path
import sys
import unittest

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'tools'))
from change_detection import ChangeDetector, Detection, Frame
from rgbd_observations import build_frame, ProjectionConfig
from replay_rgbd import replay_rgbd


def raw(stamp=0, depth=2, boxes=True):
    return {'timestamp_ns': stamp, 'frame_id': 'map', 'localization_ok': True,
            'image_width': 8, 'image_height': 8, 'model_version': 'fixture-v1',
            'detections_2d': [{'category': 'chair', 'bbox_xyxy': [0, 0, 8, 8],
                               'confidence': .9, 'evidence': 'fixture/image'}] if boxes else [],
            'depth_view': {'reference_frame': 'map', 'timestamp_ns': stamp,
                           'evidence': 'fixture/depth', 'width': 8, 'height': 8,
                           'fx': 4, 'fy': 4, 'cx': 3.5, 'cy': 3.5,
                           'reference_to_camera': {'rotation': [[0,-1,0],[0,0,-1],[1,0,0]],
                                                   'translation': [0,0,0]},
                           'depth_m': [[depth]*8 for _ in range(8)]}}


class RGBDTests(unittest.TestCase):
    def test_projects_surface_into_reference_and_preserves_metadata(self):
        frame, diagnostic = build_frame(raw())
        self.assertEqual(frame.detections[0].position, (2, 0, 0))
        self.assertEqual(frame.detections[0].confidence, .9)
        self.assertEqual(frame.detections[0].model_version, 'fixture-v1')
        self.assertEqual(diagnostic['boxes'][0]['valid_count'], 16)

    def test_inverse_translation_is_applied(self):
        data = raw()
        data['depth_view']['reference_to_camera']['translation'] = [1, 2, 3]
        frame, _ = build_frame(data)
        self.assertEqual(frame.detections[0].position, (-1, 1, 2))

    def test_single_depth_outlier_is_rejected(self):
        data = raw()
        data['depth_view']['depth_m'][2][2] = 9
        frame, diagnostic = build_frame(data)
        self.assertTrue(frame.detections_valid)
        self.assertEqual(frame.detections[0].position[0], 2)
        self.assertEqual(diagnostic['boxes'][0]['inlier_count'], 15)

    def test_mixed_depth_layers_are_not_averaged_into_fake_object(self):
        data = raw()
        for y in range(2,4):
            for x in range(2,6):
                data['depth_view']['depth_m'][y][x] = 4
        frame, diagnostics = build_frame(data)
        self.assertFalse(frame.detections_valid)
        self.assertFalse(frame.detections)
        self.assertEqual(diagnostics['boxes'][0]['reason'], 'mixed_or_slanted_surfaces')

    def test_invalid_depth_blocks_disappearance_instead_of_empty_success(self):
        base, _ = build_frame(raw())
        detector = ChangeDetector(base)
        for stamp in (100, 200, 300):
            frame, _ = build_frame(raw(stamp, None), detector.visibility_targets())
            result = detector.process(frame)
            self.assertFalse(result['events'])
            self.assertEqual(result['states'][0]['reason'], 'detections_unavailable')

    def test_low_confidence_and_partial_box_do_not_silently_disappear(self):
        for field, value, expected in [('confidence', .1, 'low_confidence'),
                                       ('bbox_xyxy', [-1, 0, 8, 8], 'box_outside_image')]:
            data = raw()
            data['detections_2d'][0][field] = value
            frame, diagnostic = build_frame(data)
            self.assertFalse(frame.detections_valid)
            self.assertEqual(diagnostic['boxes'][0]['reason'], expected)

    def test_rgb_depth_sync_failure_invalidates_frame(self):
        data = raw(100_000_000)
        data['depth_view']['timestamp_ns'] = 0
        frame, diagnostic = build_frame(data)
        self.assertFalse(frame.detections_valid)
        self.assertEqual(diagnostic['reason'], 'rgb_depth_time_mismatch')

    def test_empty_valid_detection_list_produces_visibility_evidence(self):
        base, _ = build_frame(raw())
        detector = ChangeDetector(base)
        frame, _ = build_frame(raw(100, 4, False), detector.visibility_targets())
        self.assertTrue(frame.detections_valid)
        self.assertEqual(frame.visibility['obj-0001'].status, 'clear')
        self.assertEqual(frame.visibility['obj-0001'].timestamp_ns, 100)

    def test_bad_box_among_good_boxes_blocks_entire_frame(self):
        data = raw()
        data['detections_2d'].append(dict(data['detections_2d'][0], confidence=.1))
        frame, diagnostic = build_frame(data)
        self.assertFalse(frame.detections_valid)
        self.assertEqual(frame.detections, ())
        self.assertTrue(diagnostic['boxes'][0]['accepted'])

    def test_alignment_and_missing_model_metadata_are_rejected(self):
        for key, value in [('image_width', 16), ('model_version', ''), ('detections_2d', None)]:
            data = raw()
            data[key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                build_frame(data)

    def test_invalid_score_bounds_and_config(self):
        for confidence in (float('nan'), 2, True):
            with self.assertRaises(ValueError):
                Detection('chair', (0,0,0), 'image', confidence)
        for kwargs in ({'inner_fraction': 0}, {'min_samples': 0}, {'min_inlier_fraction': 2},
                       {'min_depth_m': 20}, {'max_time_offset_ns': -1}):
            with self.assertRaises(ValueError):
                ProjectionConfig(**kwargs)

    def test_model_and_confidence_reach_movement_event(self):
        detector = ChangeDetector(Frame(0, 'map', True, (Detection('chair', (0,0,0), 'old', .8, 'old-model'),)))
        for stamp in (1,2,3):
            result = detector.process(Frame(stamp, 'map', True,
                         (Detection('chair', (.5,0,0), 'new', .9, 'new-model'),)))
        event = result['events'][0]
        self.assertEqual(event['reference_model_version'], 'old-model')
        self.assertEqual(event['model_version'], 'new-model')
        self.assertEqual(event['observation_confidence'], .9)

    def test_rgbd_fixture_reaches_change_detector_without_manual_positions(self):
        data = json.loads((PACKAGE / 'data/rgbd/surface_demo.json').read_text(encoding='utf-8'))
        original = copy.deepcopy(data)
        report = replay_rgbd(data)
        self.assertEqual(len(report['events']), 1)
        self.assertEqual(report['events'][0]['kind'], 'removed')
        self.assertEqual(report['events'][0]['before'], (2,0,0))
        self.assertEqual(report['events'][0]['timestamp_ns'], 600_000_000)
        self.assertEqual(data, original)


if __name__ == '__main__':
    unittest.main()
