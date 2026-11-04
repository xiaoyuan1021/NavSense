from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from patrol_route import PatrolRoute, RoutePoint, PatrolConfig


class Navigation:
    def __init__(self):
        self.started, self.cancelled, self.callbacks = [], [], {}
        self.raise_start = self.raise_cancel = False
        self.synchronous_outcome = None
        self.active_goal = None

    def start(self, command, callback):
        if self.active_goal is not None:
            raise RuntimeError('overlap')
        self.started.append(command)
        self.active_goal = command['goal_id']
        self.callbacks[self.active_goal] = callback
        if self.raise_start:
            raise RuntimeError('submission outcome unknown')
        if self.synchronous_outcome:
            self.complete(self.synchronous_outcome)

    def cancel(self, goal_id):
        self.cancelled.append(goal_id)
        if self.raise_cancel:
            raise RuntimeError('cancel transport failed')

    def complete(self, outcome='succeeded', goal_id=None):
        goal_id = goal_id or self.active_goal
        if goal_id == self.active_goal and outcome in ('succeeded', 'failed', 'cancelled'):
            self.active_goal = None
        self.callbacks[goal_id](outcome)


class PatrolRouteTests(unittest.TestCase):
    def route(self, dwell=0, **config):
        nav = Navigation()
        points = [RoutePoint('first', (1, 2, 0), 0.2, dwell),
                  RoutePoint('second', (3, 4, 0), -0.5)]
        route = PatrolRoute('patrol-1', 'map', points, nav,
                            PatrolConfig(navigation_timeout_ns=100, cancellation_timeout_ns=20,
                                         total_timeout_ns=config.pop('total_timeout_ns', 1000), **config))
        return route, nav

    def test_route_reaches_each_point_only_after_terminal_and_dwell(self):
        route, nav = self.route(dwell=10)
        route.start(0)
        self.assertEqual(nav.started[0], dict(command='navigate', goal_id='patrol-1:patrol:1',
                                             frame_id='map', viewpoint='first', position=(1, 2, 0), yaw=0.2))
        route.step(5)
        self.assertEqual(len(nav.started), 1)
        nav.complete()
        self.assertEqual(route.report()['reached_waypoints'], 0)
        route.step(6)
        self.assertEqual(route.state, 'dwelling')
        self.assertFalse(route.report()['can_handoff'])
        route.step(15)
        self.assertEqual(len(nav.started), 1)
        route.step(16)
        self.assertEqual(nav.started[-1]['viewpoint'], 'second')
        nav.complete()
        route.step(20)
        report = route.report()
        self.assertEqual((report['state'], report['reached_waypoints']), ('completed', 2))
        self.assertTrue(report['can_handoff'])
        self.assertEqual([a['arrived_ns'] for a in report['arrivals']], [6, 20])

    def test_cancel_waits_for_terminal_even_if_goal_succeeds_during_cancel(self):
        route, nav = self.route()
        route.start(0)
        route.cancel(1)
        route.cancel(2)
        route.step(3)
        self.assertEqual(route.state, 'stopping')
        self.assertFalse(route.report()['navigation_stop_confirmed'])
        self.assertEqual(len(nav.cancelled), 1)
        nav.complete('succeeded')
        route.step(4)
        self.assertEqual(route.state, 'cancelled')
        self.assertTrue(route.report()['can_handoff'])
        self.assertEqual(len(nav.started), 1)
        self.assertEqual(route.report()['reached_waypoints'], 0)

    def test_navigation_rejection_failure_or_unsolicited_cancel_stops_route(self):
        for result in ('failed', 'cancelled'):
            with self.subTest(result=result):
                route, nav = self.route()
                route.start(0)
                nav.complete(result)  # Nav2 maps rejected acceptance to failed.
                route.step(1)
                self.assertEqual(route.state, 'failed')
                self.assertTrue(route.report()['can_handoff'])
                self.assertEqual(len(nav.started), 1)

    def test_timeout_requests_cancel_then_requires_real_stop(self):
        route, nav = self.route()
        route.start(0)
        route.step(100)
        self.assertEqual((route.state, route.reason), ('stopping', 'navigation_timeout'))
        route.step(120)
        self.assertEqual(route.reason, 'navigation_stop_unconfirmed')
        self.assertFalse(route.report()['can_handoff'])
        self.assertIsNotNone(route.active_goal)
        nav.complete('cancelled')
        route.step(121)
        self.assertEqual(route.state, 'failed')
        self.assertEqual(route.reason, 'navigation_stop_unconfirmed')
        self.assertTrue(route.report()['can_handoff'])
        self.assertEqual(len(nav.started), 1)

    def test_terminal_queued_at_deadline_never_launches_next_waypoint(self):
        route, nav = self.route()
        route.start(0)
        nav.complete()
        route.step(100)
        self.assertEqual((route.state, route.reason), ('failed', 'navigation_timeout'))
        self.assertTrue(route.report()['can_handoff'])
        self.assertEqual(len(nav.started), 1)

    def test_total_timeout_during_dwell_has_no_goal_to_cancel(self):
        route, nav = self.route(dwell=100, total_timeout_ns=20)
        route.start(0)
        nav.complete()
        route.step(5)
        route.step(20)
        self.assertEqual((route.state, route.reason), ('failed', 'total_timeout'))
        self.assertTrue(route.report()['navigation_stop_confirmed'])
        self.assertFalse(nav.cancelled)

    def test_pending_and_dwell_cancel_do_not_dispatch_navigation(self):
        route, nav = self.route()
        route.cancel(0)
        self.assertEqual(route.state, 'cancelled')
        self.assertFalse(nav.started)
        with self.assertRaises(RuntimeError):
            route.start(1)
        route, nav = self.route(dwell=10)
        route.start(0)
        nav.complete()
        route.step(1)
        route.cancel(2)
        route.step(20)
        self.assertEqual(route.state, 'cancelled')
        self.assertEqual(len(nav.started), 1)
        self.assertFalse(nav.cancelled)

    def test_duplicate_threaded_and_stale_results_cannot_skip_waypoint(self):
        route, nav = self.route()
        route.start(0)
        first = route.active_goal
        nav.complete()
        with ThreadPoolExecutor(max_workers=4) as pool:
            list(pool.map(lambda _: nav.callbacks[first]('succeeded'), range(30)))
        route.step(1)
        self.assertEqual(route.report()['reached_waypoints'], 1)
        self.assertEqual(route.report()['duplicate_terminal_results'], 30)
        nav.callbacks[first]('succeeded')
        route.step(2)
        self.assertEqual(route.report()['stale_terminal_results'], 1)
        self.assertEqual(len(nav.started), 2)
        self.assertEqual(route.state, 'navigating')

    def test_sync_callback_advances_only_on_owner_step(self):
        route, nav = self.route()
        nav.synchronous_outcome = 'succeeded'
        route.start(0)
        self.assertEqual(len(nav.started), 1)
        route.step(1)
        self.assertEqual(len(nav.started), 2)
        self.assertEqual(route.report()['reached_waypoints'], 1)
        route.step(2)
        self.assertEqual(route.state, 'completed')

    def test_unknown_submission_and_cancel_transport_failure_never_fake_stop(self):
        route, nav = self.route()
        nav.raise_start = nav.raise_cancel = True
        route.start(0)
        self.assertEqual((route.state, route.reason), ('stopping', 'navigation_driver_error'))
        self.assertFalse(route.report()['navigation_stop_confirmed'])
        route.step(20)
        self.assertEqual(route.reason, 'navigation_stop_unconfirmed')
        nav.complete('failed')
        route.step(21)
        self.assertTrue(route.report()['can_handoff'])

    def test_invalid_callback_cancels_without_releasing_goal(self):
        route, nav = self.route()
        route.start(0)
        nav.complete('accepted')
        route.step(1)
        self.assertEqual(route.reason, 'invalid_navigation_result')
        self.assertFalse(route.report()['navigation_stop_confirmed'])
        nav.complete('cancelled')
        route.step(2)
        self.assertEqual(route.state, 'failed')
        self.assertTrue(route.report()['can_handoff'])

    def test_does_not_take_over_port_from_another_owner(self):
        route, nav = self.route()
        nav.active_goal = 'manual-goal'
        with self.assertRaisesRegex(RuntimeError, 'already in use'):
            route.start(0)
        self.assertEqual(route.state, 'pending')
        self.assertFalse(nav.started or nav.cancelled)

    def test_validation_clock_and_reports_are_defensive(self):
        for args in [('', (0, 0, 0), 0), ('a', (0, 1), 0), ('a', (0, 0, float('nan')), 0),
                     ('a', (0, 0, 0), True), ('a', (0, 0, 0), 0, -1)]:
            with self.assertRaises(ValueError):
                RoutePoint(*args)
        with self.assertRaises(ValueError):
            PatrolConfig(cancellation_timeout_ns=0)
        with self.assertRaises(ValueError):
            PatrolRoute('route', 'map', [], Navigation())
        point = RoutePoint('a', [0, 0, 0], 0)
        with self.assertRaises(ValueError):
            PatrolRoute('route', 'map', [point, point], Navigation())
        with self.assertRaises(ValueError):
            PatrolRoute('route', 'map', [point], Navigation(), config=False)
        route, nav = self.route()
        route.start(10)
        for invalid in (True, -1, 9):
            with self.assertRaises(ValueError):
                route.step(invalid)
        nav.complete()
        route.step(11)
        report = route.report()
        report['arrivals'].clear()
        self.assertEqual(len(route.report()['arrivals']), 1)
        with self.assertRaises(RuntimeError):
            route.start(12)


if __name__ == '__main__':
    unittest.main()
