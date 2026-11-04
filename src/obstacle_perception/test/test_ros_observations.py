"""Real-message-shaped observation regression tests, without a ROS installation."""
import math
from pathlib import Path
import struct
import sys
from types import SimpleNamespace as NS
import unittest
from concurrent.futures import Future
try:
    import numpy as np
except ImportError:
    np = None

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from change_detection import ChangeDetector, Frame, Detection, VisibilityTarget
from ros_observations import (ObservationProcessor, NomotionUpdater, RigidTransform, camera_intrinsics,
                              decode_depth_image, transform_from_message, _finite)


T = 1_000_000_000
OPTICAL = 'camera_depth_optical_frame'
IDENTITY = RigidTransform(((1, 0, 0), (0, 1, 0), (0, 0, 1)), (0, 0, 0))


def header(stamp=T, frame='base_link'):
    return NS(stamp=NS(sec=stamp // 1_000_000_000, nanosec=stamp % 1_000_000_000), frame_id=frame)


def obstacles(stamp=T, points=((0, 0, 2),), frame='base_link'):
    return NS(header=header(stamp, frame), obstacles=[NS(
        centroid=NS(x=x, y=y, z=z), confidence=0.8, id=999) for x, y, z in points])


def depth(stamp=T, value=4.0, *, width=5, height=5, encoding='32FC1', bigendian=False, padding=0):
    size, code = (4, 'f') if encoding == '32FC1' else (2, 'H')
    row = struct.pack(('>' if bigendian else '<') + str(width) + code, *([value] * width))
    return NS(header=header(stamp, OPTICAL), width=width, height=height,
              encoding=encoding, is_bigendian=int(bigendian), step=width*size+padding,
              data=(row + b'\xaa'*padding)*height)


def info(stamp=T):
    return NS(header=header(stamp, OPTICAL), width=5, height=5,
              k=[2.0, 0.0, 2.0, 0.0, 2.0, 2.0, 0.0, 0.0, 1.0], d=[],
              binning_x=0, binning_y=0,
              roi=NS(x_offset=0, y_offset=0, width=0, height=0))


def localization(stamp=T, variance=0.05):
    covariance = [0.0] * 36
    covariance[0] = covariance[7] = covariance[35] = variance
    return NS(header=header(stamp, 'map'), pose=NS(covariance=covariance))


class DepthDecodingTests(unittest.TestCase):
    def test_numeric_boundary_rejects_non_real_and_nonfinite_values(self):
        for value in (True, False, '1.0', complex(1, 0), float('nan'), float('inf'), -float('inf')):
            with self.subTest(value=value):
                self.assertFalse(_finite(value))
        self.assertTrue(_finite(1))
        self.assertTrue(_finite(1.5))

    def test_endianness_padding_and_units(self):
        for encoding, raw_value in [('32FC1', 1.25), ('16UC1', 1250)]:
            for bigendian in (False, True):
                with self.subTest(encoding=encoding, bigendian=bigendian):
                    image = depth(value=raw_value, encoding=encoding, bigendian=bigendian, padding=3)
                    self.assertEqual(decode_depth_image(image), [[1.25]*5 for _ in range(5)])

    def test_invalid_depth_samples_do_not_become_free_space(self):
        for value in (0, -1, float('nan'), float('inf')):
            image = depth(value=value)
            self.assertTrue(all(v is None for row in decode_depth_image(image) for v in row))
        self.assertIsNone(decode_depth_image(depth(value=0, encoding='16UC1'))[0][0])

    def test_invalid_layout_encoding_and_size_are_rejected(self):
        for key, value in [('encoding', 'rgb8'), ('step', 1), ('width', 0),
                           ('data', b'\x00'), ('is_bigendian', 7)]:
            image = depth()
            setattr(image, key, value)
            with self.subTest(key=key), self.assertRaises(ValueError):
                decode_depth_image(image)
        with self.assertRaises(ValueError):
            decode_depth_image(depth(), max_pixels=24)

    def test_camera_source_dimensions_and_intrinsic_contract(self):
        for mutate in (lambda m: setattr(m.header, 'frame_id', 'other_camera'),
                       lambda m: setattr(m, 'width', 6), lambda m: setattr(m, 'd', [0.1]),
                       lambda m: setattr(m, 'binning_x', 2),
                       lambda m: setattr(m.roi, 'x_offset', 1),
                       lambda m: m.k.__setitem__(0, 0)):
            calibration = info()
            mutate(calibration)
            with self.assertRaises(ValueError):
                camera_intrinsics(calibration, depth())

    def test_tf_direction_rotation_and_invalid_quaternion(self):
        message = NS(transform=NS(translation=NS(x=10.0, y=2.0, z=0.0),
                                   rotation=NS(x=0.0, y=0.0, z=math.sqrt(.5), w=math.sqrt(.5))))
        result = transform_from_message(message).apply((1, 0, 2))
        for expected, actual in zip((10, 3, 2), result):
            self.assertAlmostEqual(expected, actual)
        message.transform.rotation.z = message.transform.rotation.w = 0.0
        with self.assertRaises(ValueError):
            transform_from_message(message)


@unittest.skipIf(np is None, 'NumPy is required for real rclpy fixed-array regression tests')
class NumpyMessageBoundaryTests(unittest.TestCase):
    def test_numpy_camera_and_covariance_arrays_produce_valid_frame_and_depth(self):
        for dtype in (np.float32, np.float64):
            with self.subTest(dtype=dtype):
                calibration, pose = info(), localization()
                calibration.k = np.array(calibration.k, dtype=dtype)
                calibration.d = np.zeros(5, dtype=dtype)
                pose.pose.covariance = np.array(pose.pose.covariance, dtype=dtype)
                intrinsics = camera_intrinsics(calibration, depth())
                self.assertTrue(all(type(intrinsics[k]) is float for k in ('fx', 'fy', 'cx', 'cy')))
                frames = []
                processor = ObservationProcessor(lambda *args: IDENTITY,
                    lambda frame, received: frames.append(frame),
                    lambda: (VisibilityTarget('obj-0001', (0, 0, 2)),))
                for stream, message in [('localization', pose), ('camera_info', calibration),
                                        ('depth', depth()), ('obstacles', obstacles())]:
                    self.assertTrue(processor.push(stream, message, T))
                self.assertTrue(processor.poll(T))
                self.assertTrue(frames[0].localization_ok)
                self.assertEqual(frames[0].visibility['obj-0001'].status, 'clear')
                self.assertEqual(processor.stats()['last_depth_reason'], 'synchronized_depth')

    def test_numpy_boundary_still_rejects_boolean_strings_and_nonfinite(self):
        for value in (np.bool_(True), np.str_('1'), np.float64('nan'), np.float32('inf')):
            with self.subTest(value=value):
                self.assertFalse(_finite(value))
        for value in (np.float32(1.5), np.float64(1.5), np.int64(1)):
            self.assertTrue(_finite(value))
        calibration = info()
        calibration.k = np.array(calibration.k, dtype=np.float64)
        calibration.k[0] = np.nan
        with self.assertRaises(ValueError):
            camera_intrinsics(calibration, depth())

    def test_numpy_transform_scalars_are_normalized_before_core_schema(self):
        transform = RigidTransform(np.eye(3, dtype=np.float64), np.array([1, 2, 3], dtype=np.float32))
        result = transform.apply(np.array([1, 2, 3], dtype=np.float32))
        self.assertEqual(result, (2.0, 4.0, 6.0))
        self.assertTrue(all(type(value) is float for row in transform.rotation for value in row))
        self.assertTrue(all(type(value) is float for value in result))


class ObservationProcessorTests(unittest.TestCase):
    def setUp(self):
        self.frames, self.lookups = [], []
        self.targets = [VisibilityTarget('obj-0001', (0, 0, 2))]
        self.missing_tf = False
        self.map_transform = IDENTITY

    def lookup(self, target, source, stamp):
        self.lookups.append((target, source, stamp))
        if self.missing_tf:
            raise LookupError('not received yet')
        return self.map_transform if target == 'map' else IDENTITY

    def processor(self, **options):
        return ObservationProcessor(self.lookup, lambda frame, received: self.frames.append((frame, received)),
                                    lambda: tuple(self.targets), **options)

    def feed(self, processor, stamp=T, *, cloud=None, with_depth=True, with_pose=True, now=None):
        now = stamp if now is None else now
        if with_pose:
            processor.push('localization', localization(stamp), now)
        if with_depth:
            processor.push('depth', depth(stamp), now)
            processor.push('camera_info', info(stamp), now)
        processor.push('obstacles', cloud or obstacles(stamp), now)

    def test_frame_preserves_stamp_and_transforms_geometry_not_cluster_id(self):
        processor = self.processor()
        self.map_transform = RigidTransform(IDENTITY.rotation, (3, 4, 0))
        self.feed(processor)
        self.assertTrue(processor.poll(T+10))
        frame, received = self.frames[0]
        self.assertEqual((frame.timestamp_ns, frame.frame_id, received), (T, 'map', T+10))
        self.assertTrue(frame.localization_ok)
        detection = frame.detections[0]
        self.assertEqual(detection.position, (3, 4, 2))
        self.assertEqual((detection.category, detection.model_version), ('geometry_obstacle', 'pcl-cluster-v1'))
        self.assertNotIn('999', detection.evidence)
        self.assertEqual(frame.visibility['obj-0001'].status, 'clear')
        self.assertIn(('map', 'base_link', T), self.lookups)
        self.assertIn((OPTICAL, 'map', T), self.lookups)
        self.assertFalse(processor.poll(T+10))

    def test_depth_uses_its_own_exact_capture_tf_and_evidence(self):
        processor = self.processor()
        processor.push('localization', localization(T), T+20)
        processor.push('obstacles', obstacles(T+10), T+20)
        processor.push('depth', depth(T+20), T+20)
        processor.push('camera_info', info(T+20), T+20)
        processor.poll(T+20)
        self.assertIn(('map', 'base_link', T+10), self.lookups)
        self.assertIn((OPTICAL, 'map', T+20), self.lookups)
        self.assertEqual(self.frames[0][0].visibility['obj-0001'].timestamp_ns, T+20)

    def test_missing_depth_is_unknown_after_short_wait(self):
        processor = self.processor()
        self.feed(processor, with_depth=False)
        self.assertFalse(processor.poll(T+99_000_000))
        self.assertTrue(processor.poll(T+100_000_000))
        frame = self.frames[0][0]
        self.assertEqual(frame.visibility['obj-0001'].status, 'unknown')
        self.assertTrue(frame.detections_valid)
        self.assertEqual(frame.timestamp_ns, T)

    def test_missing_depth_never_confirms_removal(self):
        baseline = Frame(T-1, 'map', True, (Detection('geometry_obstacle', (0, 0, 2), 'baseline'),))
        detector = ChangeDetector(baseline)
        processor = self.processor(depth_wait_ns=0)
        for index in range(4):
            stamp = T+index*100_000_000
            self.feed(processor, stamp, cloud=obstacles(stamp, points=()), with_depth=False)
            processor.poll(stamp)
            result = detector.process(self.frames[-1][0])
            self.assertEqual(result['states'][0]['status'], 'uncertain')
            self.assertFalse(any(event['kind'] == 'removed' for event in result['events']))

    def test_fresh_measured_background_can_confirm_removal(self):
        detector = ChangeDetector(Frame(T-1, 'map', True,
                                        (Detection('geometry_obstacle', (0, 0, 2), 'baseline'),)))
        processor = self.processor()
        for index in range(3):
            stamp = T+index*100_000_000
            self.feed(processor, stamp, cloud=obstacles(stamp, points=()))
            processor.poll(stamp)
            result = detector.process(self.frames[-1][0])
        self.assertEqual(result['states'][0]['status'], 'removed')
        self.assertEqual(result['events'][0]['kind'], 'removed')
        self.assertEqual(len(result['events'][0]['supporting_observations']), 3)

    def test_reusing_one_depth_capture_does_not_count_three_clear_observations(self):
        detector = ChangeDetector(Frame(T-1, 'map', True,
                                        (Detection('geometry_obstacle', (0, 0, 2), 'baseline'),)))
        processor = self.processor()
        processor.push('depth', depth(), T)
        processor.push('camera_info', info(), T)
        for index in range(3):
            stamp = T+index*10_000_000
            self.feed(processor, stamp, cloud=obstacles(stamp, points=()), with_depth=False)
            processor.poll(stamp)
            result = detector.process(self.frames[-1][0])
        self.assertEqual(result['states'][0]['reason'], 'reused_or_out_of_order_visibility')
        self.assertFalse(result['events'])

    def test_foreground_and_invalid_depth_do_not_prove_absence(self):
        for value, expected in [(1.0, 'occluded'), (0.0, 'invalid_depth'), (2.0, 'unknown')]:
            processor = self.processor()
            processor.push('depth', depth(value=value), T)
            processor.push('camera_info', info(), T)
            self.feed(processor, with_depth=False)
            processor.poll(T)
            self.assertEqual(self.frames[-1][0].visibility['obj-0001'].status, expected)

    def test_sync_checks_entire_span_and_camera_source(self):
        processor = self.processor(max_sync_ns=20, depth_wait_ns=0)
        processor.push('depth', depth(T-15), T+15)
        processor.push('camera_info', info(T+15), T+15)
        self.feed(processor, with_depth=False, now=T+15)
        processor.poll(T+15)
        self.assertEqual(self.frames[0][0].visibility['obj-0001'].status, 'unknown')
        wrong = depth(T+100)
        wrong.header.frame_id = 'wrong_optical_frame'
        self.assertFalse(processor.push('depth', wrong, T+100))
        self.assertEqual(processor.stats()['streams']['depth']['invalid'], 1)

    def test_malformed_calibration_falls_back_to_unknown(self):
        processor = self.processor()
        calibration = info()
        calibration.width = 7
        processor.push('camera_info', calibration, T)
        processor.push('depth', depth(), T)
        self.feed(processor, with_depth=False)
        processor.poll(T)
        self.assertEqual(self.frames[0][0].visibility['obj-0001'].status, 'unknown')
        self.assertEqual(processor.stats()['depth_unavailable'], 1)

    def test_tf_wait_uses_capture_age_then_drops_without_restamping(self):
        processor = self.processor()
        self.feed(processor)
        self.missing_tf = True
        self.assertFalse(processor.poll(T+499_999_999))
        self.missing_tf = False
        self.assertFalse(processor.poll(T+500_000_000))
        self.assertFalse(self.frames)
        self.assertEqual(processor.stats()['streams']['obstacles']['stale'], 1)

    def test_optical_tf_can_arrive_late_without_losing_original_stamp(self):
        original = self.lookup
        missing_camera = [True]
        def lookup(target, source, stamp):
            if target == OPTICAL and missing_camera[0]:
                raise LookupError('optical TF delayed')
            return original(target, source, stamp)
        processor = ObservationProcessor(lookup, lambda f, n: self.frames.append((f, n)), lambda: self.targets)
        self.feed(processor)
        self.assertFalse(processor.poll(T))
        missing_camera[0] = False
        self.assertTrue(processor.poll(T+100_000_000))
        self.assertEqual(self.frames[0][0].timestamp_ns, T)

    def test_missing_stale_high_or_invalid_covariance_is_not_localized(self):
        for kind in ('missing', 'stale', 'high', 'nan', 'asymmetric', 'negative'):
            processor = self.processor(localization_max_age_ns=100_000_000)
            if kind != 'missing':
                pose = localization(T-100_000_001 if kind == 'stale' else T,
                                    variance=1.0 if kind == 'high' else 0.05)
                if kind == 'nan': pose.pose.covariance[0] = float('nan')
                if kind == 'asymmetric': pose.pose.covariance[1] = 0.01
                if kind == 'negative': pose.pose.covariance[35] = -0.01
                processor.push('localization', pose, T)
            self.feed(processor, with_pose=False)
            processor.poll(T)
            with self.subTest(kind=kind):
                self.assertFalse(self.frames[-1][0].localization_ok)

    def test_covariance_uses_largest_xy_eigenvalue_and_latest_bad_pose(self):
        processor = self.processor()
        processor.push('localization', localization(T-1), T)
        pose = localization()
        pose.pose.covariance[0] = pose.pose.covariance[7] = 0.2
        pose.pose.covariance[1] = pose.pose.covariance[6] = 0.1
        processor.push('localization', pose, T)
        self.feed(processor, with_pose=False)
        processor.poll(T)
        self.assertFalse(self.frames[0][0].localization_ok)

    def test_invalid_cluster_invalidates_whole_detection_frame(self):
        processor = self.processor()
        cloud = obstacles(points=((0, 0, 2), (float('nan'), 0, 2)))
        self.feed(processor, cloud=cloud)
        processor.poll(T)
        frame = self.frames[0][0]
        self.assertFalse(frame.detections_valid)
        self.assertEqual(frame.detections, ())

    def test_duplicate_out_of_order_expiry_and_bounded_queue_stats(self):
        processor = self.processor(depth_wait_ns=0)
        for index in range(7):
            processor.push('obstacles', obstacles(T+index), T+index)
        self.assertFalse(processor.push('obstacles', obstacles(T+6), T+7))
        self.assertFalse(processor.push('obstacles', obstacles(T+5), T+7))
        self.assertFalse(processor.push('obstacles', obstacles(T+7), T+500_000_007))
        counts = processor.stats()['streams']['obstacles']
        self.assertEqual((counts['queued'], counts['overflow'], counts['duplicate'], counts['out_of_order'], counts['stale']),
                         (5, 2, 1, 1, 1))

    def test_near_future_capture_waits_for_clock_but_far_future_and_zero_are_rejected(self):
        processor = self.processor(depth_wait_ns=0)
        processor.push('obstacles', obstacles(T+10), T)
        self.assertFalse(processor.poll(T))
        self.assertTrue(processor.poll(T+10))
        self.assertEqual(self.frames[0][0].timestamp_ns, T+10)
        self.assertFalse(processor.push('obstacles', obstacles(T+1_000_000_000), T+10))
        self.assertFalse(processor.push('obstacles', obstacles(0), T+10))

    def test_clock_reversal_locks_until_new_session(self):
        processor = self.processor()
        self.feed(processor)
        self.assertFalse(processor.poll(T-1))
        self.assertTrue(processor.stats()['clock_reset'])
        self.assertFalse(processor.push('obstacles', obstacles(T+10), T+10))
        self.assertFalse(processor.poll(T+10))
        self.assertTrue(all(item['queued'] == 0 for item in processor.stats()['streams'].values()))

    def test_close_and_stats_snapshot_cannot_modify_internal_counts(self):
        processor = self.processor()
        self.feed(processor)
        snapshot = processor.stats()
        snapshot['streams']['obstacles']['accepted'] = 123
        self.assertEqual(processor.stats()['streams']['obstacles']['accepted'], 1)
        processor.close()
        self.assertFalse(processor.poll(T))
        self.assertTrue(processor.stats()['closed'])

    def test_limits_are_rejected(self):
        for options in ({'capacity': 6}, {'max_age_ns': 500_000_001}, {'max_sync_ns': 500_000_000},
                        {'depth_wait_ns': -1}, {'max_yaw_variance': float('nan')}):
            with self.subTest(options=options), self.assertRaises(ValueError):
                self.processor(**options)

    def test_covariance_refresh_waits_for_actual_new_pose(self):
        processor = self.processor(localization_max_age_ns=100_000_000)
        self.assertTrue(processor.covariance_refresh_needed(T))
        processor.push('localization', localization(), T)
        self.assertFalse(processor.covariance_refresh_needed(T+99_999_999))
        self.assertTrue(processor.covariance_refresh_needed(T+100_000_000))
        self.assertFalse(processor._localized(T+100_000_000)[0])
        processor.push('localization', localization(T+100_000_000), T+100_000_000)
        self.assertTrue(processor._localized(T+100_000_000)[0])
        self.assertFalse(processor.covariance_refresh_needed(T+100_000_000))

    def test_auto_refresh_wait_never_assigns_new_covariance_to_older_capture(self):
        processor = self.processor(depth_wait_ns=0)
        self.feed(processor, with_pose=False, with_depth=False)
        self.assertFalse(processor.poll(T, defer_missing_localization=True))
        processor.push('localization', localization(T+100_000_000), T+100_000_000)
        self.assertFalse(processor.poll(T+100_000_000, defer_missing_localization=True))
        processor.push('obstacles', obstacles(T+200_000_000), T+200_000_000)
        self.assertTrue(processor.poll(T+500_000_000, defer_missing_localization=True))
        self.assertEqual(self.frames[0][0].timestamp_ns, T+200_000_000)
        self.assertTrue(self.frames[0][0].localization_ok)
        self.assertEqual(processor.stats()['streams']['obstacles']['stale'], 1)


class NomotionUpdaterTests(unittest.TestCase):
    def setUp(self):
        self.wall = 0.0
        self.ready = True
        self.futures, self.removed = [], []
        self.client = NS(service_is_ready=lambda: self.ready, call_async=self.send,
                         remove_pending_request=self.removed.append)
        self.updater = NomotionUpdater(self.client, object, wall_clock=lambda: self.wall)

    def send(self, request):
        future = Future()
        self.futures.append(future)
        return future

    def test_single_future_and_wall_throttle_after_ack(self):
        self.updater.poll(False)
        self.assertFalse(self.futures)
        self.updater.poll(True)
        self.wall = 2.5
        self.updater.poll(True)
        self.assertEqual(len(self.futures), 1)
        self.futures[0].set_result(object())
        self.updater.poll(True)
        self.assertEqual(self.updater.stats()['succeeded'], 1)
        self.wall = 4.49
        self.updater.poll(True)
        self.assertEqual(len(self.futures), 1)
        self.wall = 4.5
        self.updater.poll(True)
        self.assertEqual(len(self.futures), 2)

    def test_timeout_releases_request_without_immediate_retry(self):
        self.updater.poll(True)
        self.wall = 3.0
        self.updater.poll(True)
        self.assertTrue(self.futures[0].cancelled())
        self.assertEqual(self.removed, [self.futures[0]])
        self.assertEqual(self.updater.stats()['timeouts'], 1)
        self.assertFalse(self.updater.stats()['in_flight'])
        self.wall = 4.99
        self.updater.poll(True)
        self.assertEqual(len(self.futures), 1)
        self.wall = 5.0
        self.updater.poll(True)
        self.assertEqual(len(self.futures), 2)

    def test_service_discovery_and_failures_are_bounded(self):
        self.ready = False
        for _ in range(10): self.updater.poll(True)
        self.assertEqual(self.updater.stats()['service_unavailable'], 1)
        self.ready, self.wall = True, 2.0
        self.updater.poll(True)
        self.futures[0].set_exception(RuntimeError('service transport failed'))
        self.wall = 2.1
        self.updater.poll(True)
        self.assertEqual(self.updater.stats()['failures'], 1)
        self.assertIn('transport', self.updater.stats()['last_error'])
        self.wall = 4.1
        self.updater.poll(False)  # Fresh covariance suppresses another request.
        self.assertEqual(len(self.futures), 1)

    def test_service_ack_does_not_create_localization_evidence(self):
        processor = ObservationProcessor(lambda *args: IDENTITY, lambda *args: None, lambda: ())
        self.updater.poll(processor.covariance_refresh_needed(T))
        self.futures[0].set_result(object())
        self.wall = 0.1
        self.updater.poll(processor.covariance_refresh_needed(T))
        self.assertEqual(self.updater.stats()['succeeded'], 1)
        self.assertTrue(processor.covariance_refresh_needed(T))
        self.assertFalse(processor._localized(T)[0])

    def test_close_cancels_pending_and_prevents_new_requests(self):
        self.updater.poll(True)
        self.updater.close()
        self.wall = 20
        self.updater.poll(True)
        self.assertTrue(self.futures[0].cancelled())
        self.assertEqual(len(self.futures), 1)

    def test_interval_cannot_exceed_requested_rate(self):
        for interval in (0, 1.99, float('nan')):
            with self.assertRaises(ValueError):
                NomotionUpdater(self.client, object, interval_s=interval)


if __name__ == '__main__':
    unittest.main()
