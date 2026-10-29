from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import sys
import unittest

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'tools'))
from change_detection import Frame, Detection
from mission_controller import MissionController, MissionConfig
from mission_runtime import MissionRuntime
from observation_buffer import ObservationBuffer
from review_task import Viewpoint, ReviewConfig


def frame(stamp, visibility='occluded', frame_id='map'):
    return Frame(stamp, frame_id, True, visibility={'obj-0001': visibility})


class FakeNavigation:
    def __init__(self):
        self.started, self.cancelled, self.callbacks = [], [], {}
        self.raise_start = self.raise_cancel = False

    def start(self, command, on_terminal):
        self.started.append(command)
        self.callbacks[command['goal_id']] = on_terminal
        if self.raise_start:
            raise RuntimeError('transport failed after possible acceptance')

    def cancel(self, goal_id):
        self.cancelled.append(goal_id)
        if self.raise_cancel:
            raise RuntimeError('cancel transport failed')

    def complete(self, outcome='succeeded', goal=None):
        self.callbacks[goal or self.started[-1]['goal_id']](outcome)


class BufferTests(unittest.TestCase):
    def test_overflow_and_latest_selection_are_accounted(self):
        buffer = ObservationBuffer(capacity=2, max_age_ns=10)
        for stamp in (1, 2, 3):
            buffer.push(frame(stamp), stamp)
        self.assertEqual(buffer.pop_latest(4).timestamp_ns, 3)
        stats = buffer.stats()
        self.assertEqual((stats['overflow'], stats['superseded'], stats['consumed']), (1, 1, 1))
        self.assertEqual(stats['last_latency_ns'], 1)

    def test_old_and_duplicate_frames_are_rejected(self):
        buffer = ObservationBuffer(max_age_ns=10)
        self.assertFalse(buffer.push(frame(1), 20))
        self.assertTrue(buffer.push(frame(21), 21))
        self.assertFalse(buffer.push(frame(21), 22))
        self.assertFalse(buffer.push(frame(20), 22))
        self.assertIsNone(buffer.pop_latest(32))
        self.assertEqual(buffer.stats()['stale'], 2)

    def test_future_relative_to_worker_clock_remains_queued(self):
        buffer = ObservationBuffer()
        buffer.push(frame(11), 11)
        self.assertIsNone(buffer.pop_latest(10))
        self.assertEqual(buffer.stats()['queued'], 1)
        self.assertEqual(buffer.pop_latest(11).timestamp_ns, 11)

    def test_concurrent_producers_keep_queue_bounded(self):
        buffer = ObservationBuffer(capacity=3)
        def produce(start):
            for stamp in range(start, start+100):
                buffer.push(frame(stamp), stamp)
        with ThreadPoolExecutor(max_workers=4) as pool:
            list(pool.map(produce, (0, 100, 200, 300)))
        stats = buffer.stats()
        self.assertLessEqual(stats['queued'], 3)
        self.assertEqual(stats['accepted']+stats['out_of_order'], 400)
        self.assertEqual(buffer.pop_latest(400).timestamp_ns, 399)

    def test_invalid_buffer_arguments(self):
        with self.assertRaises(ValueError):
            ObservationBuffer(capacity=0)
        with self.assertRaises(ValueError):
            ObservationBuffer().push(frame(10), 9)


class RuntimeTests(unittest.TestCase):
    def runtime(self, **kwargs):
        mission = MissionController('runtime-test',
            [Viewpoint('view', (0, 0, 0), 0, True, 1, ('obj-0001',))],
            MissionConfig(sensor_timeout_ns=100, max_observation_age_ns=50),
            review_config=ReviewConfig(cancellation_timeout_ns=20))
        mission.establish_baseline(Frame(0, 'map', True, (Detection('chair', (0, 0, 2), 'ref'),)), 0)
        port = FakeNavigation()
        return MissionRuntime(mission, port, **kwargs), port

    def dispatch(self, runtime):
        runtime.submit_frame(frame(10), 10)
        runtime.step(10)
        runtime.finish_patrol(11)
        runtime.step(12)

    def test_async_result_and_observation_complete_mission(self):
        runtime, port = self.runtime()
        self.dispatch(runtime)
        port.complete()
        self.assertEqual(runtime.mission.active.state, 'navigating')
        runtime.step(13)
        self.assertEqual(runtime.mission.active.state, 'observing')
        for stamp in (14, 15, 16):
            runtime.submit_frame(frame(stamp, 'clear'), stamp)
            runtime.step(stamp)
        self.assertEqual(runtime.mission.state, 'completed')
        self.assertTrue(runtime.report()['navigation_stop_confirmed'])

    def test_latest_frame_policy_does_not_fake_multiframe_confirmation(self):
        runtime, port = self.runtime()
        self.dispatch(runtime)
        port.complete()
        runtime.step(13)
        for stamp in (14, 15, 16):
            runtime.submit_frame(frame(stamp, 'clear'), stamp)
        runtime.step(16)
        self.assertFalse(runtime.mission.events)
        self.assertEqual(runtime.frames.stats()['superseded'], 2)

    def test_cancel_request_does_not_fake_stop_ack(self):
        runtime, port = self.runtime()
        self.dispatch(runtime)
        runtime.cancel(13)
        self.assertEqual(len(port.cancelled), 1)
        self.assertEqual(runtime.mission.state, 'stopping')
        self.assertFalse(runtime.report()['navigation_stop_confirmed'])
        port.complete('cancelled')
        runtime.step(14)
        self.assertEqual(runtime.mission.state, 'cancelled')

    def test_driver_exception_requests_stop_and_preserves_unknown_state(self):
        runtime, port = self.runtime()
        port.raise_start = True
        self.dispatch(runtime)
        self.assertEqual(len(port.cancelled), 1)
        self.assertEqual(runtime.mission.state, 'stopping')
        self.assertFalse(runtime.report()['navigation_stop_confirmed'])
        port.complete('cancelled')
        runtime.step(13)
        self.assertEqual(runtime.mission.reason, 'navigation_driver_error')

    def test_failed_cancel_times_out_without_recursive_retry(self):
        runtime, port = self.runtime()
        self.dispatch(runtime)
        port.raise_cancel = True
        runtime.cancel(13)
        self.assertEqual(len(port.cancelled), 1)
        runtime.step(33)
        self.assertEqual(runtime.mission.reason, 'navigation_stop_unconfirmed')
        self.assertFalse(runtime.report()['navigation_stop_confirmed'])

    def test_callback_overflow_is_visible_failure(self):
        runtime, port = self.runtime(callback_capacity=1)
        self.dispatch(runtime)
        port.complete()
        port.complete()
        runtime.step(13)
        self.assertEqual(runtime.report()['callback_overflows'], 1)
        self.assertEqual(runtime.mission.reason, 'navigation_callback_overflow')

    def test_duplicate_terminal_callback_is_ignored(self):
        runtime, port = self.runtime()
        self.dispatch(runtime)
        port.complete()
        port.complete()
        runtime.step(13)
        self.assertEqual(runtime.report()['stale_navigation_results'], 1)
        self.assertEqual(runtime.mission.active.state, 'observing')

    def test_invalid_navigation_status_requests_cancel(self):
        runtime, port = self.runtime()
        self.dispatch(runtime)
        port.complete('accepted')
        runtime.step(13)
        self.assertEqual(len(port.cancelled), 1)
        self.assertFalse(runtime.report()['navigation_stop_confirmed'])

    def test_invalid_observation_aborts_active_navigation(self):
        runtime, port = self.runtime()
        self.dispatch(runtime)
        runtime.submit_frame(frame(13, frame_id='odom'), 13)
        runtime.step(13)
        self.assertEqual(len(port.cancelled), 1)
        self.assertEqual(runtime.mission.reason, 'observation_processing_error')

    def test_tick_without_frames_triggers_sensor_timeout(self):
        runtime, port = self.runtime()
        self.dispatch(runtime)
        runtime.step(110)
        self.assertEqual(len(port.cancelled), 1)
        port.complete('cancelled')
        runtime.step(111)
        self.assertEqual(runtime.mission.reason, 'sensor_timeout')


if __name__ == '__main__':
    unittest.main()
