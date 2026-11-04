"""Sequential patrol motion over the existing NavigationPort contract.

One owner thread calls start/step/cancel with monotonic nanoseconds. Navigation
callbacks may arrive on another thread and only enqueue a terminal result. The
caller must give this executor exclusive use of the navigation port, keep the
ROS executor spinning, and keep calling step even after a stop timeout until a
late terminal result confirms that navigation has stopped.

This module does not produce sensor observations or execute review tasks. After
state == 'completed' and can_handoff, an outer coordinator can transfer the port
to MissionRuntime and call finish_patrol. Do not call finish_patrol on a failed
or cancelled route. For simulation, use the same /clock timeline as the mission;
world reset/time reversal requires cancelling and creating a new session.
"""
from copy import deepcopy
from dataclasses import asdict, dataclass
import math
from threading import Lock


TERMINAL = {'completed', 'failed', 'cancelled'}


def _nonempty(value):
    return isinstance(value, str) and bool(value.strip())


@dataclass(frozen=True)
class RoutePoint:
    name: str
    position: tuple
    yaw: float
    dwell_ns: int = 0

    def __post_init__(self):
        if not _nonempty(self.name):
            raise ValueError('waypoint name must be nonempty')
        if (not isinstance(self.position, (tuple, list)) or len(self.position) != 3
                or any(type(x) not in (int, float) or not math.isfinite(x) for x in self.position)):
            raise ValueError('waypoint position must contain three finite numbers')
        if type(self.yaw) not in (int, float) or not math.isfinite(self.yaw):
            raise ValueError('waypoint yaw must be finite')
        if type(self.dwell_ns) is not int or self.dwell_ns < 0:
            raise ValueError('dwell_ns must be a nonnegative integer')
        object.__setattr__(self, 'position', tuple(self.position))


@dataclass(frozen=True)
class PatrolConfig:
    navigation_timeout_ns: int = 120_000_000_000
    cancellation_timeout_ns: int = 10_000_000_000
    total_timeout_ns: int = 600_000_000_000

    def __post_init__(self):
        if any(type(value) is not int or value <= 0 for value in asdict(self).values()):
            raise ValueError('patrol deadlines must be positive integer nanoseconds')


class PatrolRoute:
    """Single-run route; reuse requires a new unique route_id and executor."""

    def __init__(self, route_id, frame_id, points, navigation, config=None):
        if not _nonempty(route_id) or not _nonempty(frame_id):
            raise ValueError('route_id and frame_id must be nonempty')
        self.points = tuple(points)
        if not self.points or any(not isinstance(point, RoutePoint) for point in self.points):
            raise ValueError('route must contain RoutePoint instances')
        if len({point.name for point in self.points}) != len(self.points):
            raise ValueError('waypoint names must be unique')
        if not callable(getattr(navigation, 'start', None)) or not callable(getattr(navigation, 'cancel', None)):
            raise ValueError('navigation must implement start and cancel')
        self.route_id, self.frame_id, self.navigation = route_id, frame_id, navigation
        self.config = config if config is not None else PatrolConfig()
        if not isinstance(self.config, PatrolConfig):
            raise ValueError('config must be PatrolConfig')
        self.state, self.reason = 'pending', 'awaiting_start'
        self.now_ns = self.started_ns = self.finished_ns = None
        self.active_goal = None
        self._index = 0
        self._goal_started_ns = self._dwell_until_ns = self._stop_started_ns = None
        self._stop_outcome = None
        self._driver_error = ''
        self._arrivals = []
        # Only one goal can be outstanding: one result slot is sufficient and
        # bounded. The first callback wins; duplicates cannot advance the route.
        self._lock = Lock()
        self._callback_goal = None
        self._pending_result = None
        self._duplicate_results = self._stale_results = 0

    def _clock(self, now_ns):
        if type(now_ns) is not int or now_ns < 0 or (self.now_ns is not None and now_ns < self.now_ns):
            raise ValueError('patrol clock must be monotonic nonnegative nanoseconds')
        self.now_ns = now_ns

    def _finish(self, state, reason):
        self.state, self.reason, self.finished_ns = state, reason, self.now_ns

    def _enqueue(self, goal_id, outcome):
        with self._lock:
            if goal_id != self._callback_goal:
                self._stale_results += 1
            elif self._pending_result is not None:
                self._duplicate_results += 1
            else:
                self._pending_result = (goal_id, outcome)

    def _dispatch(self):
        point = self.points[self._index]
        self.active_goal = f'{self.route_id}:patrol:{self._index+1}'
        self._goal_started_ns = self.now_ns
        self.state, self.reason = 'navigating', 'waypoint_dispatched'
        with self._lock:
            self._callback_goal = self.active_goal
        command = {'command': 'navigate', 'goal_id': self.active_goal,
                   'frame_id': self.frame_id, 'viewpoint': point.name,
                   'position': point.position, 'yaw': point.yaw}
        try:
            # Reserve before calling the driver: start may synchronously return
            # a result, or throw after the goal has actually been submitted.
            goal_id = self.active_goal
            self.navigation.start(command, lambda outcome: self._enqueue(goal_id, outcome))
        except Exception as exc:
            self._driver_error = str(exc)
            self._request_stop('failed', 'navigation_driver_error')

    def _request_stop(self, outcome, reason):
        if self._stop_outcome is not None:
            return
        self._stop_outcome = (outcome, reason)
        if self.active_goal is None:
            self._finish(outcome, reason)
            return
        self.state, self.reason, self._stop_started_ns = 'stopping', reason, self.now_ns
        try:
            self.navigation.cancel(self.active_goal)
        except Exception as exc:
            # No fabricated terminal notification when transport failed.
            self._driver_error = str(exc)

    def start(self, now_ns):
        if self.state != 'pending':
            raise RuntimeError('patrol route can only be started once')
        # Nav2NavigationPort exposes active_goal. Do not cancel a goal belonging
        # to manual control/review when the outer coordinator missed a handoff.
        if getattr(self.navigation, 'active_goal', None) is not None:
            raise RuntimeError('navigation port is already in use')
        self._clock(now_ns)
        self.started_ns = now_ns
        self._dispatch()

    def step(self, now_ns):
        self._clock(now_ns)
        if self.state in {'navigating', 'dwelling'}:
            if now_ns-self.started_ns >= self.config.total_timeout_ns:
                self._request_stop('failed', 'total_timeout')
            elif self.state == 'navigating' and now_ns-self._goal_started_ns >= self.config.navigation_timeout_ns:
                self._request_stop('failed', 'navigation_timeout')

        with self._lock:
            result, self._pending_result = self._pending_result, None
            if result is not None and result[1] in ('succeeded', 'failed', 'cancelled'):
                # Retire this callback atomically with consuming its result:
                # a racing duplicate must not occupy the next goal's slot.
                self._callback_goal = None
        if result is not None:
            goal_id, outcome = result
            if goal_id != self.active_goal:
                with self._lock:
                    self._stale_results += 1
            elif outcome not in ('succeeded', 'failed', 'cancelled'):
                self._request_stop('failed', 'invalid_navigation_result')
            else:
                self.active_goal = None
                if self.state == 'failed':
                    # A late terminal releases ownership after an unconfirmed
                    # stop; it must not turn the failed run into success.
                    pass
                elif self._stop_outcome is not None:
                    self._finish(*self._stop_outcome)
                elif outcome != 'succeeded':
                    self._finish('failed', 'navigation_' + outcome)
                else:
                    point = self.points[self._index]
                    self._arrivals.append({'waypoint': point.name, 'goal_id': goal_id,
                                           'arrived_ns': now_ns})
                    self._index += 1
                    self._dwell_until_ns = now_ns + point.dwell_ns
                    self.state, self.reason = 'dwelling', 'waypoint_reached'

        if self.state == 'stopping' and now_ns-self._stop_started_ns >= self.config.cancellation_timeout_ns:
            self._finish('failed', 'navigation_stop_unconfirmed')
        elif self.state == 'dwelling' and now_ns >= self._dwell_until_ns:
            if self._index == len(self.points):
                self._finish('completed', 'route_finished')
            else:
                self._dispatch()

    def cancel(self, now_ns):
        self._clock(now_ns)
        if self.state in TERMINAL or self.state == 'stopping':
            return
        self._request_stop('cancelled', 'user_cancelled')

    def report(self):
        with self._lock:
            pending = self._pending_result is not None
            duplicate, stale = self._duplicate_results, self._stale_results
        return deepcopy({
            'route_id': self.route_id, 'frame_id': self.frame_id,
            'state': self.state, 'reason': self.reason,
            'started_ns': self.started_ns, 'finished_ns': self.finished_ns,
            'total_waypoints': len(self.points), 'reached_waypoints': self._index,
            'current_waypoint': self.points[self._index].name
                if self.active_goal is not None and self._index < len(self.points) else None,
            'active_navigation_goal': self.active_goal,
            'navigation_stop_confirmed': self.active_goal is None,
            'can_handoff': self.state in TERMINAL and self.active_goal is None,
            'dwell_until_ns': self._dwell_until_ns if self.state == 'dwelling' else None,
            'arrivals': self._arrivals, 'pending_terminal_result': pending,
            'stop_requested_reason': self._stop_outcome[1] if self._stop_outcome else None,
            'driver_error': self._driver_error,
            'duplicate_terminal_results': duplicate, 'stale_terminal_results': stale,
        })
