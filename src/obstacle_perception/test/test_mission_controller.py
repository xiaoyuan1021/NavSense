from pathlib import Path
import sys
import unittest
import tempfile

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'tools'))
from mission_controller import MissionController, MissionConfig
from review_task import Viewpoint, ReviewConfig
from change_detection import Frame, Detection, ChangeDetector, Config
from reference_store import save_reference, load_reference


def detection():
    return Detection('chair', (0, 0, 2), 'fixture/chair')


def frame(stamp, seen=False, visibility='occluded', localized=True, valid=True):
    return Frame(stamp, 'map', localized, (detection(),) if seen else (),
                 {'obj-0001': visibility}, valid)


class MissionTests(unittest.TestCase):
    def reference(self):
        detector = ChangeDetector(Frame(1000, 'map', True, (detection(),)),
                                  Config(confirmations=2))
        return detector.export_reference('room-v1', 'previous-patrol')

    def load_mission(self, mission, reference=None, **overrides):
        context = dict(map_id='room-v1', frame_id='map', session_id='new-patrol',
                       localization_ok=True, now_ns=0)
        context.update(overrides)
        return mission.establish_reference(reference or self.reference(), **context)

    def test_saved_reference_roundtrip_drives_review_and_next_export(self):
        mission = self.mission()
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'objects.json'
            save_reference(self.reference(), path)
            self.load_mission(mission, load_reference(path))
        self.assertIsNone(mission.latest)
        self.assertIsNone(mission.last_capture_ns)
        mission.ingest(frame(10), 10)
        mission.finish_patrol(11)
        goal = mission.tick(12)[0]['goal_id']
        mission.navigation_result(goal, 'succeeded', 13)
        for stamp in (14, 15):
            mission.ingest(frame(stamp, visibility='clear'), stamp)
        mission.tick(16)
        report = mission.report()
        self.assertEqual(report['state'], 'completed')
        self.assertEqual(report['detector_config']['confirmations'], 2)
        self.assertEqual(report['events'][0]['kind'], 'removed')
        self.assertEqual(report['events'][0]['reference_context']['source_session_id'], 'previous-patrol')
        next_reference = mission.detector.export_reference('room-v1', 'new-patrol')
        self.assertFalse(next_reference.objects[0].present)
        report['reference_context']['map_id'] = 'tampered'
        self.assertEqual(mission.report()['reference_context']['map_id'], 'room-v1')

    def test_saved_reference_alone_cannot_complete_patrol(self):
        mission = self.mission()
        self.load_mission(mission)
        mission.finish_patrol(1)
        self.assertEqual(mission.reason, 'no_patrol_observations')

    def test_saved_reference_does_not_disable_sensor_watchdog(self):
        mission = self.mission(sensor_timeout_ns=100, max_observation_age_ns=30)
        self.load_mission(mission)
        mission.ingest(frame(0, seen=True), 1)
        self.assertEqual(mission.dropped_observations, 1)
        mission.tick(100)
        self.assertEqual(mission.reason, 'sensor_timeout')

    def test_invalid_reference_context_leaves_mission_uninitialized(self):
        for overrides in ({'map_id': 'other'}, {'frame_id': 'odom'},
                          {'session_id': 'previous-patrol'}, {'localization_ok': False},
                          {'now_ns': -1}):
            with self.subTest(overrides=overrides):
                mission = self.mission()
                before = mission.report()
                with self.assertRaises(ValueError):
                    self.load_mission(mission, **overrides)
                self.assertEqual(mission.report(), before)
                self.assertIsNone(mission.detector)

    def test_reference_initialization_cannot_replace_running_mission(self):
        mission = self.mission()
        self.load_mission(mission)
        with self.assertRaises(ValueError):
            self.load_mission(mission, now_ns=1)
        with self.assertRaises(ValueError):
            self.begin(mission)

    def test_loading_reference_does_not_reset_existing_deadline(self):
        mission = self.mission(sensor_timeout_ns=100, max_observation_age_ns=30)
        mission.tick(0)
        self.load_mission(mission, now_ns=100)
        self.assertEqual(mission.reason, 'sensor_timeout')
        self.assertIsNone(mission.detector)

    def mission(self, reachable=True, **limits):
        return MissionController('mission-1', [Viewpoint('view', (0, 0, 0), 0,
                                                         reachable, 1, ('obj-0001',))],
                                 MissionConfig(**limits),
                                 review_config=ReviewConfig(cancellation_timeout_ns=20))

    def begin(self, mission):
        mission.establish_baseline(Frame(0, 'map', True, (detection(),)), 0)

    def navigating(self, mission):
        self.begin(mission)
        mission.ingest(frame(10), 10)
        mission.finish_patrol(11)
        return mission.tick(12)[0]['goal_id']

    def test_baseline_patrol_review_completed(self):
        mission = self.mission()
        goal = self.navigating(mission)
        self.assertEqual(mission.state, 'reviewing')
        self.assertEqual(mission.navigation_result(goal, 'succeeded', 13)[0]['command'], 'observe')
        for stamp in (14, 15, 16):
            mission.ingest(frame(stamp, visibility='clear'), stamp)
        mission.tick(17)
        report = mission.report()
        self.assertEqual(report['state'], 'completed')
        self.assertEqual(report['events'][0]['kind'], 'removed')
        self.assertEqual(report['reviews'][0]['resolution']['status'], 'removed')

    def test_no_change_completes_without_navigation(self):
        mission = self.mission()
        self.begin(mission)
        mission.ingest(frame(10, seen=True), 10)
        mission.finish_patrol(11)
        self.assertEqual(mission.tick(12), [])
        self.assertEqual(mission.state, 'completed')

    def test_unreachable_review_is_not_success(self):
        mission = self.mission(reachable=False)
        self.begin(mission)
        mission.ingest(frame(10), 10)
        mission.finish_patrol(11)
        self.assertFalse(mission.tick(12))
        mission.tick(13)
        self.assertEqual(mission.reason, 'unresolved_reviews')
        self.assertEqual(mission.report()['unresolved_objects'], ['obj-0001'])

    def test_sensor_timeout_cancels_then_waits_for_ack(self):
        mission = self.mission(sensor_timeout_ns=100, max_observation_age_ns=50)
        goal = self.navigating(mission)
        self.assertEqual(mission.tick(110), [{'command': 'cancel_navigation', 'goal_id': goal}])
        self.assertEqual(mission.state, 'stopping')
        mission.navigation_result(goal, 'cancelled', 111)
        self.assertEqual(mission.state, 'failed')
        self.assertEqual(mission.reason, 'sensor_timeout')

    def test_unconfirmed_stop_prevents_any_followup(self):
        mission = self.mission(sensor_timeout_ns=100, max_observation_age_ns=50)
        self.navigating(mission)
        mission.tick(110)
        self.assertFalse(mission.tick(130))
        self.assertEqual(mission.reason, 'navigation_stop_unconfirmed')
        self.assertFalse(mission.tick(200))

    def test_localization_loss_cancels_active_navigation(self):
        mission = self.mission()
        goal = self.navigating(mission)
        self.assertEqual(mission.ingest(frame(13, localized=False), 13)[0]['command'], 'cancel_navigation')
        mission.navigation_result(goal, 'cancelled', 14)
        self.assertEqual(mission.reason, 'localization_unreliable')

    def test_user_cancel_while_navigating(self):
        mission = self.mission()
        goal = self.navigating(mission)
        self.assertEqual(mission.cancel(13)[0]['goal_id'], goal)
        mission.navigation_result(goal, 'cancelled', 14)
        self.assertEqual(mission.state, 'cancelled')

    def test_stale_and_duplicate_frames_do_not_refresh_watchdog(self):
        mission = self.mission(sensor_timeout_ns=100, max_observation_age_ns=30)
        self.begin(mission)
        mission.ingest(frame(10, seen=True), 10)
        mission.ingest(frame(10, seen=True), 20)
        mission.ingest(frame(20, seen=True), 60)
        self.assertEqual(mission.dropped_observations, 2)
        mission.tick(110)
        self.assertEqual(mission.reason, 'sensor_timeout')

    def test_empty_invalid_patrol_cannot_claim_success(self):
        mission = self.mission()
        mission.establish_baseline(Frame(0, 'map', True), 0)
        mission.ingest(Frame(10, 'map', True, detections_valid=False), 10)
        mission.finish_patrol(11)
        self.assertEqual(mission.reason, 'invalid_patrol_observations')

    def test_requires_patrol_observations(self):
        mission = self.mission()
        self.begin(mission)
        mission.finish_patrol(1)
        self.assertEqual(mission.reason, 'no_patrol_observations')

    def test_unconfirmed_new_candidate_remains_unresolved(self):
        mission = self.mission()
        mission.establish_baseline(Frame(0, 'map', True), 0)
        mission.ingest(Frame(10, 'map', True, (detection(),)), 10)
        mission.finish_patrol(11)
        mission.tick(12)
        self.assertEqual(mission.reason, 'unresolved_reviews')

    def test_baseline_and_mission_deadlines(self):
        mission = self.mission(sensor_timeout_ns=100, max_observation_age_ns=50)
        mission.tick(0)
        mission.tick(100)
        self.assertEqual(mission.reason, 'sensor_timeout')
        mission = self.mission(total_timeout_ns=20)
        self.begin(mission)
        mission.ingest(frame(10, seen=True), 10)
        mission.tick(20)
        self.assertEqual(mission.reason, 'mission_timeout')

    def test_invalid_future_and_time_reversal_rejected(self):
        mission = self.mission()
        self.begin(mission)
        with self.assertRaises(ValueError):
            mission.ingest(frame(20), 10)
        self.assertEqual(mission.now_ns, 0)
        mission.tick(10)
        with self.assertRaises(ValueError):
            mission.tick(9)

    def test_report_is_detached_and_terminal_elapsed_frozen(self):
        mission = self.mission()
        self.begin(mission)
        mission.cancel(10)
        report = mission.report()
        report['history'].clear()
        mission.tick(100)
        self.assertTrue(mission.report()['history'])
        self.assertEqual(mission.report()['elapsed_s'], 10/1e9)

    def test_pending_review_waits_for_valid_detector_before_dispatch(self):
        mission = self.mission()
        self.begin(mission)
        mission.ingest(frame(10), 10)
        mission.finish_patrol(11)
        mission.ingest(frame(12, valid=False), 12)
        self.assertFalse(mission.tick(13))
        self.assertIsNone(mission.active)
        mission.ingest(frame(14), 14)
        self.assertEqual(mission.tick(15)[0]['command'], 'navigate')

    def test_queue_is_bounded_and_never_launches_parallel_navigation(self):
        points = [Viewpoint('view', (0, 0, 0), 0, True, 1, ('obj-0001', 'obj-0002'))]
        mission = MissionController('two', points, MissionConfig(max_reviews=1))
        baseline = Frame(0, 'map', True, (detection(), Detection('box', (5, 0, 2), 'fixture/box')))
        mission.establish_baseline(baseline, 0)
        mission.ingest(Frame(10, 'map', True, visibility={'obj-0001': 'occluded', 'obj-0002': 'occluded'}), 10)
        mission.finish_patrol(11)
        self.assertEqual(mission.pending, ['obj-0001'])
        self.assertEqual(mission.unresolved, ['obj-0002'])
        self.assertEqual(len(mission.tick(12)), 1)
        self.assertEqual(mission.tick(13), [])

    def test_pending_target_resolved_by_new_observation_is_not_dispatched(self):
        mission = self.mission()
        self.begin(mission)
        mission.ingest(frame(10), 10)
        mission.finish_patrol(11)
        mission.ingest(frame(12, seen=True), 12)
        self.assertFalse(mission.tick(13))
        self.assertEqual(mission.state, 'completed')
        self.assertFalse(mission.review_reports)


if __name__ == '__main__':
    unittest.main()
