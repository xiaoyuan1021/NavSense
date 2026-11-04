"""Action state-machine tests without importing ROS or requiring a simulator."""
import copy
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from nav2_navigation import Nav2NavigationPort, populate_goal


class Future:
    def __init__(self):
        self.callbacks = []
        self.value = None
        self.error = None

    def add_done_callback(self, callback):
        self.callbacks.append(callback)

    def result(self):
        if self.error:
            raise self.error
        return self.value

    def resolve(self, value=None, error=None):
        self.value, self.error = value, error
        for callback in self.callbacks:
            callback(self)


class Handle:
    def __init__(self, accepted=True, goal_id='uuid-1'):
        self.accepted, self.goal_id = accepted, goal_id
        self.results, self.cancels = [], []

    def get_result_async(self):
        future = Future()
        self.results.append(future)
        return future

    def cancel_goal_async(self):
        future = Future()
        self.cancels.append(future)
        return future


class Client:
    def __init__(self, ready=True):
        self.ready = ready
        self.requests = []
        self.send_error = None

    def server_is_ready(self):
        return self.ready

    def send_goal_async(self, goal):
        if self.send_error:
            raise self.send_error
        future = Future()
        self.requests.append((goal, future))
        return future


def command(goal_id='mission:review:1:1'):
    return {'command': 'navigate', 'goal_id': goal_id, 'frame_id': 'map',
            'viewpoint': 'chair_side', 'position': (1, 2, 0), 'yaw': math.pi / 2}


class Nav2NavigationTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.client = Client()
        self.outcomes = []
        self.port = Nav2NavigationPort(client=self.client, goal_factory=copy.deepcopy,
                                       clock=lambda: self.now)

    def accept(self, goal_id='uuid-1'):
        handle = Handle(goal_id=goal_id)
        self.client.requests[-1][1].resolve(handle)
        return handle

    def test_maps_actual_review_command_to_humble_pose(self):
        goal = NS(pose=NS(header=NS(), pose=NS(position=NS(), orientation=NS())))
        self.assertIs(populate_goal(goal, command(), 'ros-stamp'), goal)
        self.assertEqual(goal.pose.header.frame_id, 'map')
        self.assertEqual(goal.pose.header.stamp, 'ros-stamp')
        self.assertEqual((goal.pose.pose.position.x, goal.pose.pose.position.y, goal.pose.pose.position.z), (1, 2, 0))
        self.assertAlmostEqual(goal.pose.pose.orientation.z, math.sqrt(.5))
        self.assertAlmostEqual(goal.pose.pose.orientation.w, math.sqrt(.5))
        self.assertEqual(goal.behavior_tree, '')

    def test_server_discovery_is_nonblocking_then_sends_once(self):
        self.client.ready = False
        original = command()
        self.port.start(original, self.outcomes.append)
        original['position'] = (999, 999, 0)
        self.assertFalse(self.client.requests)
        self.now = 1
        self.client.ready = True
        self.port.poll()
        self.port.poll()
        self.assertEqual(len(self.client.requests), 1)
        self.assertEqual(self.client.requests[0][0]['position'], (1, 2, 0))
        handle = self.accept()
        handle.results[0].resolve(NS(status=4))
        self.assertEqual(self.outcomes, ['succeeded'])
        self.assertIsNone(self.port.active_goal)

    def test_server_absent_timeout_is_failed_without_sent_goal(self):
        self.client.ready = False
        self.port.start(command(), self.outcomes.append)
        self.now = 5
        self.port.poll()
        self.assertEqual(self.outcomes, ['failed'])
        self.assertFalse(self.client.requests)
        self.assertTrue(self.port.diagnostics()['stop_confirmed'])

    def test_cancel_before_discovery_does_not_submit(self):
        self.client.ready = False
        self.port.start(command(), self.outcomes.append)
        self.port.cancel(command()['goal_id'])
        self.client.ready = True
        self.port.poll()
        self.assertEqual(self.outcomes, ['cancelled'])
        self.assertFalse(self.client.requests)

    def test_cancel_before_acceptance_waits_for_real_terminal_result(self):
        self.port.start(command(), self.outcomes.append)
        self.port.cancel(command()['goal_id'])
        self.assertFalse(self.outcomes)
        handle = self.accept()
        self.assertEqual(len(handle.cancels), 1)
        handle.cancels[0].resolve(NS(return_code=0, goals_canceling=[NS(goal_id=handle.goal_id)]))
        self.assertTrue(self.port.diagnostics()['cancel_accepted'])
        self.assertFalse(self.port.diagnostics()['stop_confirmed'])
        self.assertFalse(self.outcomes)
        handle.results[0].resolve(NS(status=5))
        handle.results[0].resolve(NS(status=5))  # A duplicated delivery is ignored.
        self.assertEqual(self.outcomes, ['cancelled'])

    def test_acceptance_timeout_latches_cancellation_without_faking_stop(self):
        self.port.start(command(), self.outcomes.append)
        self.now = 6
        self.port.poll()
        self.assertFalse(self.outcomes)
        self.assertEqual(self.port.diagnostics()['fault'], 'goal_acceptance_timeout')
        handle = self.accept()
        self.assertEqual(len(handle.cancels), 1)
        handle.results[0].resolve(NS(status=4))  # Finished just before cancellation.
        self.assertEqual(self.outcomes, ['succeeded'])

    def test_rejection_and_aborted_result_fail_exactly_once(self):
        self.port.start(command(), self.outcomes.append)
        self.client.requests[0][1].resolve(Handle(accepted=False))
        self.assertEqual(self.outcomes, ['failed'])
        self.port.start(command('second'), self.outcomes.append)
        handle = self.accept()
        handle.results[0].resolve(NS(status=6))
        self.assertEqual(self.outcomes, ['failed', 'failed'])

    def test_stale_result_and_wrong_cancel_do_not_touch_next_goal(self):
        self.port.start(command(), self.outcomes.append)
        old = self.accept()
        old.results[0].resolve(NS(status=4))
        self.port.start(command('second'), self.outcomes.append)
        new = self.accept('uuid-2')
        old.results[0].resolve(NS(status=5))
        self.port.cancel(command()['goal_id'])
        self.assertFalse(new.cancels)
        self.assertEqual(self.port.active_goal, 'second')
        self.assertEqual(self.outcomes, ['succeeded'])

    def test_overlap_invalid_command_and_premature_destroy_are_rejected(self):
        for change in ({'yaw': float('nan')}, {'position': [True, 0, 0]}, {'goal_id': ''}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.port.start(dict(command(), **change), self.outcomes.append)
        self.port.start(command(), self.outcomes.append)
        with self.assertRaises(RuntimeError):
            self.port.start(command('second'), self.outcomes.append)
        with self.assertRaises(RuntimeError):
            self.port.destroy()

    def test_result_transport_failure_requests_stop_then_recovers_result(self):
        self.port.start(command(), self.outcomes.append)
        handle = self.accept()
        handle.results[0].resolve(error=RuntimeError('result link lost'))
        self.now = 1
        self.port.poll()
        self.assertEqual(len(handle.results), 2)
        self.assertEqual(len(handle.cancels), 1)
        self.assertFalse(self.outcomes)
        handle.results[1].resolve(NS(status=5))
        self.assertEqual(self.outcomes, ['cancelled'])

    def test_rejected_cancel_retries_without_reporting_completion(self):
        self.port.start(command(), self.outcomes.append)
        handle = self.accept()
        self.port.cancel(command()['goal_id'])
        handle.cancels[0].resolve(NS(return_code=1, goals_canceling=[]))
        self.assertFalse(self.outcomes)
        self.now = 1
        self.port.poll()
        self.assertEqual(len(handle.cancels), 2)
        handle.cancels[1].resolve(NS(return_code=0, goals_canceling=[NS(goal_id='different-uuid')]))
        self.assertFalse(self.port.diagnostics()['cancel_accepted'])
        handle.results[0].resolve(NS(status=6))
        self.assertEqual(self.outcomes, ['failed'])

    def test_unknown_transport_outcome_keeps_slot_reserved(self):
        self.client.send_error = RuntimeError('submission link lost')
        self.port.start(command(), self.outcomes.append)
        self.assertFalse(self.outcomes)
        self.assertFalse(self.port.diagnostics()['stop_confirmed'])
        self.assertIn('goal_submission_unconfirmed', self.port.diagnostics()['fault'])
        self.now = 100
        self.port.poll()
        self.assertFalse(self.outcomes)
        with self.assertRaises(RuntimeError):
            self.port.start(command('second'), self.outcomes.append)


if __name__ == '__main__':
    unittest.main()
