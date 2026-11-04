from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from change_detection import Config, Detection, Frame
from mission_controller import MissionConfig
from patrol_route import PatrolConfig, RoutePoint
from review_task import ReviewConfig
from system_coordinator import LiveSystemCoordinator


POINTS = [RoutePoint('first', (1., 2., 0.), .4), RoutePoint('second', (3., 4., 0.), -.7)]


class Navigation:
    def __init__(self):
        self.active_goal = None
        self.started, self.cancelled, self.callbacks = [], [], {}

    def start(self, command, on_terminal):
        if self.active_goal is not None:
            raise AssertionError('navigation owners overlapped')
        self.active_goal = command['goal_id']
        self.started.append(command)
        self.callbacks[self.active_goal] = on_terminal

    def cancel(self, goal_id):
        self.cancelled.append(goal_id)

    def complete(self, outcome='succeeded'):
        goal, self.active_goal = self.active_goal, None
        self.callbacks[goal](outcome)


def capture(stamp, position=(0., 0., 2.), **kwargs):
    detections = () if position is None else (Detection('chair', position, f'image:{stamp}'),)
    return Frame(stamp, kwargs.pop('frame_id', 'map'), kwargs.pop('localization_ok', True),
                 detections, **kwargs)


class SystemTests(unittest.TestCase):
    def system(self, **kwargs):
        navigation = Navigation()
        coordinator = LiveSystemCoordinator(navigation, 'room-v1',
            mission_config=kwargs.pop('mission_config', MissionConfig(
                sensor_timeout_ns=100, max_observation_age_ns=50, total_timeout_ns=1000)),
            detector_config=Config(max_gap_ns=100, candidate_ttl_ns=200),
            patrol_config=PatrolConfig(navigation_timeout_ns=500,
                                      cancellation_timeout_ns=20, total_timeout_ns=1000),
            review_config=ReviewConfig(navigation_timeout_ns=100, observation_timeout_ns=100,
                                       cancellation_timeout_ns=20, total_timeout_ns=500), **kwargs)
        return coordinator, navigation

    def feed(self, system, frame, now=None):
        now = frame.timestamp_ns if now is None else now
        self.assertTrue(system.submit_frame(frame, now))
        system.step(now)

    def learn(self, system, nav):
        system.start_reference(POINTS, 0)
        self.assertFalse(nav.started)  # Await actual localization/sensor capture.
        for stamp in (1, 2, 3):
            self.feed(system, capture(stamp))
        self.assertFalse(system.report()['reference_ready'])  # Route still running.
        nav.complete()
        system.step(4)
        nav.complete()
        system.step(5)
        self.assertEqual(system.stage, 'reference_ready')

    def reviewing(self):
        system, nav = self.system()
        self.learn(system, nav)
        system.start_patrol(POINTS, 10)
        self.feed(system, capture(11, None, visibility={'obj-0001': 'occluded'}))
        nav.complete()
        system.step(12)
        self.assertEqual(system.stage, 'patrolling')
        nav.complete()
        system.step(13)
        self.assertEqual(system.stage, 'reviewing')
        return system, nav

    def new_cluster(self, stamp, ambiguous=False):
        detections = capture(stamp).detections + (Detection('table', (4., 0., 2.), f'table:{stamp}'),)
        if ambiguous:
            detections += (Detection('table', (4.05, 0., 2.), f'neighbor:{stamp}'),)
        return Frame(stamp, 'map', True, detections)

    def candidate_settling(self, **config):
        system, nav = self.system(**config)
        self.learn(system, nav)
        system.start_patrol(POINTS[:1], 10)
        self.feed(system, self.new_cluster(11))
        nav.complete()
        system.step(12)
        self.assertEqual((system.stage, system.reason), ('patrolling', 'confirming_new_candidates'))
        self.assertEqual(system.route.state, 'completed')
        self.assertEqual(system.runtime.mission.state, 'patrolling')
        self.assertTrue(system.busy)
        self.assertIsNone(nav.active_goal)
        return system, nav

    def test_reference_requires_independent_captures_and_entire_route(self):
        system, nav = self.system()
        self.learn(system, nav)
        report = system.report()
        self.assertTrue(report['can_handoff'] and report['reference_ready'])
        self.assertEqual(len(report['reference_objects']), 1)
        self.assertEqual([s['evidence'] for s in report['events'][0]['supporting_observations']],
                         ['image:1', 'image:2', 'image:3'])
        self.assertEqual(report['reference_objects'][0]['detection']['evidence'], 'image:3')

    def test_single_capture_and_empty_survey_never_become_reference(self):
        for frame in (capture(1), capture(1, None)):
            with self.subTest(detections=frame.detections):
                system, nav = self.system()
                system.start_reference(POINTS[:1], 0)
                self.feed(system, frame)
                nav.complete()
                system.step(2)
                self.assertEqual((system.stage, system.reason), ('failed', 'no_confirmed_reference'))
                self.assertFalse(system.report()['reference_ready'])
                self.assertTrue(system.report()['can_handoff'])

    def test_real_route_handoff_and_postarrival_review_observation(self):
        system, nav = self.reviewing()
        command = nav.started[-1]
        self.assertEqual((command['viewpoint'], command['position'], command['yaw']),
                         ('second', POINTS[1].position, POINTS[1].yaw))
        self.assertEqual([p.name for p in system.runtime.mission.points], ['first', 'second'])
        self.feed(system, capture(14))  # A pre-arrival match is not review completion.
        self.assertEqual(system.runtime.mission.active.state, 'navigating')
        nav.complete()
        system.step(15)
        self.assertEqual(system.runtime.mission.active.state, 'observing')
        self.feed(system, capture(16))
        report = system.report()
        self.assertEqual(report['stage'], 'completed')
        self.assertTrue(report['can_handoff'])
        self.assertEqual(report['runtime']['mission']['reviews'][0]['resolution']['observation_timestamp_ns'], 16)
        self.assertNotEqual(report['session_id'], system.reference.source_session_id)

    def test_sensor_timeout_stops_patrol_owner_even_when_mission_has_no_goal(self):
        system, nav = self.system()
        self.learn(system, nav)
        system.start_patrol(POINTS, 10)
        self.feed(system, capture(11))
        goal = nav.active_goal
        system.step(111)
        self.assertIn(goal, nav.cancelled)
        self.assertEqual(system.stage, 'stopping')
        self.assertFalse(system.report()['can_handoff'])
        system.step(132)
        self.assertEqual(system.route.reason, 'navigation_stop_unconfirmed')
        self.assertTrue(system.busy)
        nav.complete('cancelled')
        system.step(133)
        self.assertEqual((system.stage, system.reason), ('failed', 'sensor_timeout'))
        self.assertTrue(system.report()['can_handoff'])

    def test_second_patrol_reports_real_confirmed_change_without_mutating_reference(self):
        system, nav = self.system()
        self.learn(system, nav)
        system.start_patrol(POINTS, 10)
        for stamp in (11, 12, 13):
            self.feed(system, capture(stamp, (.5, 0., 2.)))
        nav.complete()
        system.step(14)
        nav.complete()
        system.step(15)
        report = system.report()
        self.assertEqual(report['stage'], 'completed')
        self.assertEqual([event['kind'] for event in report['events']], ['moved'])
        self.assertEqual(report['events'][0]['timestamp_ns'], 13)
        self.assertEqual(report['reference_objects'][0]['detection']['position'], (0., 0., 2.))
        self.assertFalse(report['runtime']['mission']['reviews'])

    def test_object_capacity_failure_stops_navigation(self):
        system, nav = self.system(object_capacity=1)
        system.start_reference(POINTS, 0)
        for stamp in (1, 2, 3):
            self.feed(system, capture(stamp))
        self.feed(system, Frame(4, 'map', True, (Detection('table', (4, 0, 2), 'table:4'),)))
        self.assertEqual(system.reason, 'object_capacity_exceeded')
        self.assertTrue(system.busy and nav.cancelled)
        nav.complete('cancelled')
        system.step(5)
        self.assertTrue(system.report()['can_handoff'])

    def test_bad_sensor_data_cancels_active_reference_motion(self):
        cases = [(capture(2, localization_ok=False), 'localization_unreliable'),
                 (capture(2, None, detections_valid=False), 'detections_unavailable'),
                 (capture(2, frame_id='odom'), 'reference_frame_changed'),
                 ({'bad': 'frame'}, 'invalid_observation')]
        for frame, reason in cases:
            with self.subTest(reason=reason):
                system, nav = self.system()
                system.start_reference(POINTS, 0)
                self.feed(system, capture(1))
                system.submit_frame(frame, 2)
                system.step(2)
                self.assertEqual(system.reason, reason)
                self.assertTrue(system.busy and nav.cancelled)
                nav.complete('cancelled')
                system.step(3)
                self.assertEqual(system.stage, 'failed')
                self.assertTrue(system.report()['can_handoff'])

    def test_review_cancel_requires_terminal_even_after_cancel_timeout(self):
        system, nav = self.reviewing()
        system.cancel(14)
        self.assertTrue(system.busy)
        self.assertEqual(len(nav.cancelled), 1)
        system.step(35)
        self.assertEqual(system.runtime.mission.reason, 'navigation_stop_unconfirmed')
        self.assertFalse(system.report()['can_handoff'])
        nav.complete('succeeded')  # Racing success confirms stop, never mission success.
        system.step(36)
        self.assertEqual(system.stage, 'cancelled')
        self.assertTrue(system.report()['can_handoff'])

    def test_cancel_during_dwell_never_dispatches_next_point_or_review(self):
        system, nav = self.system()
        system.start_reference([RoutePoint('dwell', (0, 0, 0), 0, 10), POINTS[1]], 0)
        self.feed(system, capture(1))
        nav.complete()
        system.step(2)
        self.assertTrue(system.busy)
        system.cancel(3)
        system.step(20)
        self.assertEqual(system.stage, 'cancelled')
        self.assertEqual(len(nav.started), 1)
        self.assertTrue(system.report()['can_handoff'])

    def test_clock_reset_stops_old_session_and_allows_fresh_session_after_ack(self):
        system, nav = self.system()
        system.start_reference(POINTS, 100)
        self.feed(system, capture(101))
        system.step(0)
        self.assertTrue(system.report()['diagnostics']['clock_reset'])
        self.assertTrue(system.busy and nav.cancelled)
        with self.assertRaises(RuntimeError):
            system.start_reference(POINTS, 0)
        nav.complete('cancelled')
        system.step(1)
        self.assertEqual((system.stage, system.reason), ('failed', 'clock_reset'))
        system.start_reference(POINTS, 1)
        self.feed(system, capture(2))
        self.assertEqual(system.stage, 'reference')
        self.assertFalse(system.report()['diagnostics']['clock_reset'])

    def test_processing_exception_stops_motion_and_keeps_previous_reference(self):
        system, nav = self.system()
        self.learn(system, nav)
        original = system.reference
        system.start_reference(POINTS, 10)
        self.feed(system, capture(11))
        def broken(frame):
            raise RuntimeError('detector broke')
        system.detector.process = broken
        self.feed(system, capture(12))
        self.assertTrue(system.busy and nav.cancelled)
        nav.complete('cancelled')
        system.step(13)
        self.assertEqual(system.reason, 'coordinator_error')
        self.assertIs(system.reference, original)

    def test_buffer_losses_are_visible_and_do_not_manufacture_confirmations(self):
        system, nav = self.system(frame_capacity=2)
        system.start_reference(POINTS[:1], 0)
        for stamp in (1, 2, 3):
            self.assertTrue(system.submit_frame(capture(stamp), stamp))
        system.step(3)
        nav.complete()
        system.step(4)
        report = system.report()
        self.assertEqual((report['observations']['overflow'], report['observations']['superseded']), (1, 1))
        self.assertFalse(report['reference_ready'])
        self.assertFalse(report['events'])

    def test_event_bounds_and_reports_are_detached(self):
        system, nav = self.system(event_capacity=2)
        system.start_reference(POINTS, 0)
        for stamp in range(1, 10):
            self.feed(system, capture(stamp, (.3*((stamp-1)//3), 0., 2.)))
        report = system.report()
        self.assertEqual(len(report['events']), 2)
        self.assertEqual(report['diagnostics']['events_dropped'], 1)
        report['latest_states'].clear()
        report['events'].clear()
        self.assertTrue(system.report()['latest_states'])
        self.assertEqual(len(system.report()['events']), 2)

    def test_reference_roundtrip_new_session_and_map_identity(self):
        system, nav = self.system()
        self.learn(system, nav)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'reference.json'
            system.save_reference(path)
            with self.assertRaises(FileExistsError):
                system.save_reference(path)
            restored, other_nav = self.system()
            restored.load_reference(path)
            self.assertEqual(restored.reference, system.reference)
            self.assertEqual(len(restored.visibility_targets()), 1)
            restored.start_patrol(POINTS, 0)
            with self.assertRaises(RuntimeError):
                restored.load_reference(path)
            self.feed(restored, capture(1))
            self.assertIsNotNone(other_nav.active_goal)
            wrong = LiveSystemCoordinator(Navigation(), 'another-map')
            with self.assertRaises(ValueError):
                wrong.load_reference(path)

    def test_pending_sensor_timeout_and_foreign_navigation_are_safe(self):
        system, nav = self.system()
        nav.active_goal = 'manual-goal'
        self.assertFalse(system.busy)
        self.assertFalse(system.report()['can_handoff'])
        with self.assertRaises(RuntimeError):
            system.start_reference(POINTS, 0)
        self.assertFalse(nav.cancelled)
        nav.active_goal = None
        system.start_reference(POINTS, 0)
        system.step(100)
        self.assertEqual((system.stage, system.reason), ('failed', 'sensor_timeout'))
        self.assertTrue(system.report()['can_handoff'])
        self.assertFalse(nav.started)

    def test_last_capture_candidate_gets_real_confirmation_without_new_navigation(self):
        system, nav = self.candidate_settling()
        starts = len(nav.started)
        self.feed(system, self.new_cluster(13))
        self.assertEqual(system.reason, 'confirming_new_candidates')
        self.assertFalse(system.report()['events'])
        self.feed(system, self.new_cluster(14))
        report = system.report()
        self.assertEqual(report['stage'], 'completed')
        self.assertTrue(report['can_handoff'])
        self.assertEqual(len(nav.started), starts)
        self.assertEqual([e['kind'] for e in report['events']], ['added'])
        self.assertEqual([s['timestamp_ns'] for s in report['events'][0]['supporting_observations']], [11, 13, 14])

    def test_last_capture_candidate_can_disappear_on_a_real_capture(self):
        system, nav = self.candidate_settling()
        starts = len(nav.started)
        self.feed(system, capture(13))  # No table in this actual subsequent frame.
        report = system.report()
        self.assertEqual(report['stage'], 'completed')
        self.assertFalse(report['events'])
        self.assertNotIn('obj-0002', system.detector.records)
        self.assertEqual(len(nav.started), starts)

    def test_ambiguous_candidates_reach_fixed_deadline_and_remain_unresolved(self):
        system, nav = self.candidate_settling()
        starts = len(nav.started)
        deadline = system.report()['diagnostics']['candidate_settle_until_ns']
        self.assertEqual(deadline, 312)
        # The original candidate expires and new ambiguous candidates arise.
        # Neither replacement nor fresh captures may extend this deadline.
        for stamp in (13, 50, 100, 150, 200, 250, 300, 311):
            self.feed(system, self.new_cluster(stamp, ambiguous=True))
            self.assertEqual(system.reason, 'confirming_new_candidates')
            self.assertEqual(system.report()['diagnostics']['candidate_settle_until_ns'], deadline)
        self.feed(system, self.new_cluster(deadline, ambiguous=True))
        report = system.report()
        self.assertEqual((report['stage'], report['reason']), ('failed', 'unresolved_reviews'))
        self.assertTrue(report['runtime']['mission']['unresolved_objects'])
        self.assertTrue(report['diagnostics']['candidate_settle_timed_out'])
        self.assertFalse(report['events'])
        self.assertEqual(len(nav.started), starts)

    def test_cancelling_candidate_observation_does_not_dispatch_review_or_route(self):
        system, nav = self.candidate_settling()
        starts = len(nav.started)
        system.cancel(13)
        system.step(14)
        self.assertEqual(system.stage, 'cancelled')
        self.assertTrue(system.report()['can_handoff'])
        self.assertFalse(nav.cancelled)  # Route already has a real terminal result.
        self.assertEqual(len(nav.started), starts)

    def test_confirmation_after_settling_deadline_does_not_turn_failure_into_success(self):
        system, nav = self.candidate_settling()
        starts = len(nav.started)
        # Keep the candidate alive but ambiguous, then supply two unique hits
        # immediately before the deadline and the final hit after it.
        for stamp in (13, 50, 100, 150, 190):
            self.feed(system, self.new_cluster(stamp, ambiguous=True))
        self.feed(system, self.new_cluster(200))
        self.feed(system, self.new_cluster(250))
        self.feed(system, self.new_cluster(313))
        self.assertEqual((system.stage, system.reason), ('failed', 'unresolved_reviews'))
        self.assertTrue(system.report()['diagnostics']['candidate_settle_timed_out'])
        self.assertFalse(system.report()['events'])
        self.assertEqual(len(nav.started), starts)

    def test_candidate_observation_keeps_sensor_watchdog(self):
        system, nav = self.candidate_settling()
        starts = len(nav.started)
        system.step(111)
        self.assertEqual((system.stage, system.reason), ('failed', 'sensor_timeout'))
        self.assertTrue(system.report()['can_handoff'])
        self.assertEqual(len(nav.started), starts)

    def test_candidate_observation_keeps_total_watchdog_despite_fresh_frames(self):
        system, nav = self.candidate_settling(mission_config=MissionConfig(
            sensor_timeout_ns=100, max_observation_age_ns=50, total_timeout_ns=30))
        starts = len(nav.started)
        for stamp in (13, 20, 30):
            self.feed(system, self.new_cluster(stamp, ambiguous=True))
        self.feed(system, self.new_cluster(40, ambiguous=True))
        self.assertEqual((system.stage, system.reason), ('failed', 'mission_timeout'))
        self.assertEqual(len(nav.started), starts)


if __name__ == '__main__':
    unittest.main()
