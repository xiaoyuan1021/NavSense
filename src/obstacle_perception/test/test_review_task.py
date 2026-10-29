import json
from pathlib import Path
import sys
import unittest

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'tools'))
from review_task import ReviewTask, Viewpoint, ReviewConfig
from replay_changes import replay


def point(name='a', cost=1, reachable=True, targets=('obj-0001',)):
    return Viewpoint(name, (0, 0, 0), 0, reachable, cost, targets)


def observation(stamp, status='unchanged', target='obj-0001'):
    return {'timestamp_ns': stamp, 'frame_id': 'map', 'states': [
        {'object_id': target, 'status': status, 'reason': 'test_evidence'}]}


class ReviewTaskTests(unittest.TestCase):
    def task(self, points=None, **limits):
        return ReviewTask('review-1', 'obj-0001', 'map', points or [point(), point('b', 2)],
                          ReviewConfig(**limits))

    def test_selects_only_reachable_covering_point_by_cost(self):
        task = self.task([point('blocked', 0, False), point('other', .1, targets=('obj-0002',)),
                          point('far', 5), point('near', 1)])
        self.assertEqual(task.tick(0)[0]['viewpoint'], 'near')

    def test_no_reachable_point_is_explicit_failure(self):
        task = self.task([point(reachable=False)])
        self.assertEqual(task.tick(0), [])
        self.assertEqual(task.reason, 'no_reachable_viewpoint')

    def test_arrival_then_fresh_observation_completes(self):
        task = self.task()
        goal = task.tick(0)[0]['goal_id']
        self.assertEqual(task.navigation_result(goal, 'succeeded', 10)[0]['command'], 'observe')
        task.observation_result(goal, observation(10), 11)
        self.assertEqual(task.state, 'observing')
        task.observation_result(goal, observation(12), 12)
        self.assertEqual(task.state, 'completed')

    def test_uncertain_and_wrong_target_cannot_complete(self):
        task = self.task()
        goal = task.tick(0)[0]['goal_id']
        task.navigation_result(goal, 'succeeded', 10)
        task.observation_result(goal, observation(11, 'uncertain'), 11)
        task.observation_result(goal, observation(12, target='obj-0002'), 12)
        self.assertEqual(task.state, 'observing')

    def test_navigation_timeout_requires_terminal_ack_before_retry(self):
        task = self.task(navigation_timeout_ns=10, cancellation_timeout_ns=20)
        goal = task.tick(0)[0]['goal_id']
        self.assertEqual(task.tick(10), [{'command': 'cancel_navigation', 'goal_id': goal}])
        self.assertEqual(task.tick(11), [])
        self.assertEqual(task.attempts, 1)
        task.navigation_result(goal, 'cancelled', 12)
        self.assertEqual(task.tick(13)[0]['viewpoint'], 'b')

    def test_missing_cancel_ack_fails_without_another_navigation(self):
        task = self.task(navigation_timeout_ns=10, cancellation_timeout_ns=5)
        goal = task.tick(0)[0]['goal_id']
        task.tick(10)
        self.assertEqual(task.tick(15), [])
        self.assertEqual(task.reason, 'navigation_stop_unconfirmed')
        self.assertEqual(task.navigation_result(goal, 'cancelled', 16), [])
        self.assertEqual(task.attempts, 1)

    def test_user_cancel_waits_for_navigation_stop(self):
        task = self.task()
        goal = task.tick(0)[0]['goal_id']
        self.assertEqual(task.cancel(1)[0]['command'], 'cancel_navigation')
        self.assertEqual(task.state, 'cancelling')
        self.assertEqual(task.cancel(2), [])
        task.navigation_result(goal, 'cancelled', 3)
        self.assertEqual(task.state, 'cancelled')
        self.assertEqual(task.tick(4), [])

    def test_cancel_pending_and_observing_needs_no_navigation_cancel(self):
        task = self.task()
        self.assertEqual(task.cancel(0), [])
        self.assertEqual(task.state, 'cancelled')
        task = self.task()
        goal = task.tick(0)[0]['goal_id']
        task.navigation_result(goal, 'succeeded', 1)
        self.assertEqual(task.cancel(2), [])
        self.assertEqual(task.state, 'cancelled')

    def test_observation_timeout_tries_different_point(self):
        task = self.task(observation_timeout_ns=10)
        goal = task.tick(0)[0]['goal_id']
        task.navigation_result(goal, 'succeeded', 1)
        self.assertEqual(task.tick(11)[0]['viewpoint'], 'b')

    def test_navigation_failure_and_attempt_limit(self):
        task = self.task(max_attempts=1)
        goal = task.tick(0)[0]['goal_id']
        task.navigation_result(goal, 'failed', 1)
        self.assertEqual(task.tick(2), [])
        self.assertEqual(task.reason, 'attempt_limit')

    def test_total_deadline_while_cancelling_prevents_retry(self):
        task = self.task(navigation_timeout_ns=10, total_timeout_ns=12, cancellation_timeout_ns=10)
        goal = task.tick(0)[0]['goal_id']
        task.tick(10)
        task.tick(12)
        task.navigation_result(goal, 'cancelled', 13)
        self.assertEqual(task.state, 'failed')
        self.assertEqual(task.reason, 'total_timeout')
        self.assertFalse(task.tick(14))

    def test_stale_goal_result_does_not_complete_new_goal(self):
        task = self.task()
        old = task.tick(0)[0]['goal_id']
        task.navigation_result(old, 'failed', 1)
        new = task.tick(2)[0]['goal_id']
        self.assertNotEqual(old, new)
        self.assertEqual(task.navigation_result(old, 'succeeded', 3), [])
        self.assertEqual(task.state, 'navigating')
        task.navigation_result(new, 'succeeded', 4)
        task.observation_result(old, observation(5), 5)
        self.assertEqual(task.state, 'observing')

    def test_invalid_time_and_config_do_not_advance_task(self):
        task = self.task()
        task.tick(10)
        with self.assertRaises(ValueError):
            task.tick(9)
        self.assertEqual(task.now_ns, 10)
        with self.assertRaises(ValueError):
            ReviewConfig(max_attempts=0)
        with self.assertRaises(ValueError):
            self.task([point(), point()])

    def test_terminal_elapsed_time_is_frozen(self):
        task = self.task()
        task.tick(0)
        task.cancel(10)
        task.navigation_result(task.goal_id, 'cancelled', 20)
        task.tick(100)
        self.assertEqual(task.report()['elapsed_s'], 20/1e9)

    def test_old_conclusion_and_wrong_reference_frame_do_not_resolve(self):
        task = self.task()
        goal = task.tick(0)[0]['goal_id']
        task.navigation_result(goal, 'succeeded', 10)
        result = observation(11, 'removed')
        result['states'][0]['reason'] = 'previously_confirmed'
        task.observation_result(goal, result, 11)
        self.assertEqual(task.state, 'observing')
        result['frame_id'] = 'odom'
        with self.assertRaises(ValueError):
            task.observation_result(goal, result, 12)
        self.assertEqual(task.now_ns, 11)

    def test_real_detector_results_close_controller_loop(self):
        data = json.loads((PACKAGE / 'data/observations/depth_change_demo.json').read_text(encoding='utf-8'))
        results = replay(data)['results']
        task = self.task()
        goal = task.tick(0)[0]['goal_id']
        task.navigation_result(goal, 'succeeded', 500_000_000)
        for result in results[5:]:
            task.observation_result(goal, result, result['timestamp_ns'])
        self.assertEqual(task.state, 'completed')
        self.assertEqual(task.report()['resolution']['status'], 'removed')
        self.assertEqual(task.report()['resolution']['observation_timestamp_ns'], 1_200_000_000)


if __name__ == '__main__':
    unittest.main()
