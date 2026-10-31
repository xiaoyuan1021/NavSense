import copy
import json
from pathlib import Path
import sys
import unittest
from concurrent.futures import ThreadPoolExecutor

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'tools'))
from rgbd_sync import RGBDSynchronizer, STREAMS, FIELDS
from rgbd_observations import build_frame
from change_detection import ChangeDetector

CONTEXT = dict(session_id='patrol-1', camera_id='camera-1',
               calibration_id='calib-1', reference_frame='map')


class SyncTests(unittest.TestCase):
    def setUp(self):
        self.scene = json.loads((PACKAGE / 'data/rgbd/surface_demo.json').read_text())

    def packet(self, stream, stamp, raw=None):
        raw = copy.deepcopy(raw or self.scene['baseline'])
        raw.setdefault('detections_valid', True)
        source = raw if stream == 'detections' else raw['depth_view']
        if stream == 'pose':
            source = dict(source, localization_ok=raw['localization_ok'])
        return dict(CONTEXT, timestamp_ns=stamp, **{k: source[k] for k in FIELDS[stream]})

    def sync(self, **kwargs):
        return RGBDSynchronizer(**CONTEXT, **kwargs)

    def test_all_arrival_orders_project_to_same_reference_position(self):
        from itertools import permutations
        for order in permutations(STREAMS):
            sync = self.sync()
            for stream in order:
                sync.push(stream, self.packet(stream, 10), 10)
            raw = sync.pop(10)
            frame, _ = build_frame(raw)
            self.assertEqual(frame.detections[0].position, (2, 0, 0))
            self.assertEqual(raw['synchronization']['span_ns'], 0)
            self.assertIsNone(sync.pop(10))

    def test_total_span_not_only_pairwise_anchor_offsets(self):
        sync = self.sync(max_span_ns=5)
        for stream, stamp in zip(STREAMS, (10, 6, 14)):
            sync.push(stream, self.packet(stream, stamp), 14)
        self.assertIsNone(sync.pop(14))

    def test_best_available_pair_and_superseded_accounting(self):
        sync = self.sync(max_span_ns=5)
        sync.push('detections', self.packet('detections', 10), 12)
        for stamp in (6, 9, 12):
            sync.push('depth', self.packet('depth', stamp), 12)
        sync.push('pose', self.packet('pose', 10), 12)
        raw = sync.pop(12)
        self.assertEqual(raw['depth_view']['timestamp_ns'], 9)
        self.assertEqual(sync.stats()['streams']['depth']['superseded'], 1)
        self.assertEqual(sync.stats()['streams']['depth']['queued'], 1)

    def test_unmatchable_anchor_does_not_block_newer_triplet(self):
        sync = self.sync(max_span_ns=0)
        sync.push('detections', self.packet('detections', 1), 1)
        for stream in STREAMS:
            sync.push(stream, self.packet(stream, 20), 20)
        self.assertEqual(sync.pop(20)['timestamp_ns'], 20)
        self.assertEqual(sync.stats()['streams']['detections']['superseded'], 1)

    def test_missing_inputs_never_become_empty_detection_frames(self):
        sync = self.sync(max_age_ns=20, max_span_ns=5)
        for stream in ('depth', 'pose'):
            sync.push(stream, self.packet(stream, 0), 0)
        self.assertIsNone(sync.pop(0))
        self.assertIsNone(sync.pop(21))
        self.assertEqual(sync.stats()['streams']['depth']['stale'], 1)

    def test_overflow_staleness_and_source_watermarks(self):
        sync = self.sync(capacity=2, max_age_ns=20, max_span_ns=5)
        for stamp in (0, 1, 2):
            self.assertTrue(sync.push('depth', self.packet('depth', stamp), stamp))
        self.assertFalse(sync.push('depth', self.packet('depth', 2), 3))
        self.assertFalse(sync.push('depth', self.packet('depth', 3), 24))
        sync.pop(24)
        stats = sync.stats()['streams']['depth']
        self.assertEqual((stats['overflow'], stats['out_of_order'], stats['stale']), (1, 1, 3))
        self.assertFalse(sync.push('depth', self.packet('depth', 1), 24))

    def test_future_worker_snapshot_does_not_consume_newer_capture(self):
        sync = self.sync()
        for stream in STREAMS:
            sync.push(stream, self.packet(stream, 10), 10)
        self.assertIsNone(sync.pop(9))
        self.assertIsNotNone(sync.pop(10))
        with self.assertRaises(ValueError):
            sync.pop(9)

    def test_context_mismatch_requires_new_synchronizer(self):
        sync = self.sync()
        for field in CONTEXT:
            packet = self.packet('depth', 1)
            packet[field] = 'other'
            with self.assertRaises(ValueError):
                sync.push('depth', packet, 1)
        self.assertEqual(sync.stats()['streams']['depth']['accepted'], 0)

    def test_payload_and_statistics_are_detached(self):
        sync = self.sync()
        for stream in STREAMS:
            packet = self.packet(stream, 0)
            sync.push(stream, packet, 0)
            if stream == 'depth':
                packet['depth_m'][0][0] = 999
        self.assertEqual(sync.pop(0)['depth_view']['depth_m'][0][0], 2)
        stats = sync.stats()
        stats['streams']['depth']['accepted'] = 999
        self.assertEqual(sync.stats()['streams']['depth']['accepted'], 1)

    def test_bad_input_and_limits_rejected(self):
        for limits in ({'capacity': True}, {'max_age_ns': 0}, {'max_span_ns': -1},
                       {'max_age_ns': 1, 'max_span_ns': 2}):
            with self.assertRaises(ValueError):
                self.sync(**limits)
        sync = self.sync()
        packet = self.packet('pose', 1)
        with self.assertRaises(ValueError):
            sync.push('pose', packet, 0)
        packet.pop('localization_ok')
        with self.assertRaises(ValueError):
            sync.push('pose', packet, 1)

    def test_unavailable_inference_and_localization_are_not_overridden(self):
        sync = self.sync()
        raw = copy.deepcopy(self.scene['baseline'])
        raw.update(detections_valid=False, detections_2d=[], localization_ok=False)
        for stream in STREAMS:
            sync.push(stream, self.packet(stream, 0, raw), 0)
        frame, _ = build_frame(sync.pop(0))
        self.assertFalse(frame.localization_ok)
        self.assertFalse(frame.detections_valid)

    def test_consumed_depth_cannot_be_reused_for_later_detection(self):
        sync = self.sync()
        for stream in STREAMS:
            sync.push(stream, self.packet(stream, 0), 0)
        self.assertIsNotNone(sync.pop(0))
        for stream in ('detections', 'pose'):
            sync.push(stream, self.packet(stream, 1), 1)
        self.assertFalse(sync.push('depth', self.packet('depth', 0), 1))
        self.assertIsNone(sync.pop(1))

    def test_producers_can_enqueue_concurrently(self):
        sync = self.sync(capacity=20, max_span_ns=0)
        def produce(stream):
            for stamp in range(20):
                sync.push(stream, self.packet(stream, stamp), stamp)
        with ThreadPoolExecutor(max_workers=3) as pool:
            list(pool.map(produce, STREAMS))
        self.assertEqual([sync.pop(20)['timestamp_ns'] for _ in range(20)], list(range(20)))
        self.assertIsNone(sync.pop(20))

    def test_synchronized_scene_preserves_occlusion_and_removal(self):
        sync = self.sync()
        detector = None
        events = []
        for raw in [self.scene['baseline']] + self.scene['frames']:
            stamp = raw['timestamp_ns']
            for stream in ('pose', 'depth', 'detections'):
                sync.push(stream, self.packet(stream, stamp, raw), stamp)
            frame, _ = build_frame(sync.pop(stamp), detector.visibility_targets() if detector else ())
            if detector is None:
                detector = ChangeDetector(frame)
            else:
                events.extend(detector.process(frame)['events'])
        self.assertEqual([e['kind'] for e in events], ['removed'])
        self.assertEqual(events[0]['timestamp_ns'], self.scene['frames'][-1]['timestamp_ns'])


if __name__ == '__main__':
    unittest.main()
