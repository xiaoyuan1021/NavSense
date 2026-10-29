"""Serialized mission worker and asynchronous navigation port contract.

Only submit_frame and navigation result callbacks are producer-thread APIs.
step / finish_patrol / cancel must be called by one owner thread, periodically.
Ports must return promptly; cancellation acceptance is NOT a terminal result.
"""
from collections import deque
from copy import deepcopy
from threading import Lock
from typing import Protocol, Callable

from observation_buffer import ObservationBuffer
from review_task import TERMINAL


class NavigationPort(Protocol):
    def start(self, command: dict, on_terminal: Callable[[str], None]) -> None:
        """Invoke callback once with succeeded/failed/cancelled after actual termination."""

    def cancel(self, goal_id: str) -> None:
        """Request stop; start's callback later reports terminal status."""


class MissionRuntime:
    def __init__(self, mission, navigation: NavigationPort, frame_capacity=5, callback_capacity=32, log_capacity=100):
        if any(type(v) is not int or v <= 0 for v in (callback_capacity, log_capacity)):
            raise ValueError('runtime capacities must be positive integers')
        self.mission, self.navigation = mission, navigation
        self.frames = ObservationBuffer(frame_capacity, mission.config.max_observation_age_ns)
        self._callbacks = deque()
        self._callback_lock = Lock()
        self._callback_capacity = callback_capacity
        self._overflow = False
        self._callback_overflows = 0
        self._stale_callbacks = 0
        self._log = deque(maxlen=log_capacity)
        self.active_goal = None
        self.now_ns = None

    def submit_frame(self, frame, received_ns):
        return self.frames.push(frame, received_ns)

    def _enqueue_terminal(self, goal_id, outcome):
        with self._callback_lock:
            if len(self._callbacks) >= self._callback_capacity:
                # Losing control events is never silently tolerated.
                self._overflow = True
                self._callback_overflows += 1
                return
            self._callbacks.append((goal_id, outcome))

    def _clock(self, now_ns):
        if type(now_ns) is not int or now_ns < 0 or (self.now_ns is not None and now_ns < self.now_ns):
            raise ValueError('runtime clock must be monotonic nonnegative nanoseconds')
        self.now_ns = now_ns

    def _fail(self, reason, detail=''):
        self._log.append({'timestamp_ns': self.now_ns, 'fault': reason, 'detail': detail})
        self._dispatch(self.mission.abort(reason, self.now_ns))

    def _dispatch(self, commands):
        for command in commands:
            self._log.append({'timestamp_ns': self.now_ns, 'command': deepcopy(command)})
            kind = command['command']
            if kind == 'observe':
                # Sensors run continuously; ReviewTask enforces post-arrival captures.
                continue
            if kind == 'navigate':
                if self.mission.state in TERMINAL or self.mission.state == 'stopping':
                    continue
                if self.active_goal is not None:
                    self._fail('navigation_overlap')
                    continue
                goal = command['goal_id']
                self.active_goal = goal  # reserve BEFORE port call: failure may be partial
                try:
                    self.navigation.start(deepcopy(command),
                                          lambda outcome, goal=goal: self._enqueue_terminal(goal, outcome))
                except Exception as exc:
                    self._fail('navigation_driver_error', str(exc))
            elif kind == 'cancel_navigation':
                if command['goal_id'] != self.active_goal:
                    continue  # terminal result already drained; no running goal to cancel
                try:
                    self.navigation.cancel(command['goal_id'])
                except Exception as exc:
                    self._fail('navigation_cancel_error', str(exc))
            else:
                self._fail('unsupported_execution_command', kind)

    def step(self, now_ns):
        self._clock(now_ns)
        with self._callback_lock:
            callbacks = list(self._callbacks)
            self._callbacks.clear()
            overflow, self._overflow = self._overflow, False
        if overflow:
            self._fail('navigation_callback_overflow')
        for goal, outcome in callbacks:
            if goal != self.active_goal:
                self._stale_callbacks += 1
                continue
            if outcome not in {'succeeded', 'failed', 'cancelled'}:
                self._fail('invalid_navigation_result')
                continue
            self.active_goal = None
            self._dispatch(self.mission.navigation_result(goal, outcome, now_ns))
        frame = self.frames.pop_latest(now_ns)
        if frame is not None and self.mission.state not in TERMINAL and self.mission.state != 'stopping':
            try:
                self._dispatch(self.mission.ingest(frame, now_ns))
            except (ValueError, KeyError, TypeError) as exc:
                self._fail('observation_processing_error', str(exc))
        self._dispatch(self.mission.tick(now_ns))

    def finish_patrol(self, now_ns):
        self._clock(now_ns)
        self._dispatch(self.mission.finish_patrol(now_ns))

    def cancel(self, now_ns):
        self._clock(now_ns)
        self._dispatch(self.mission.cancel(now_ns))

    def report(self):
        with self._callback_lock:
            queued = len(self._callbacks)
            overflows = self._callback_overflows
        return {'mission': self.mission.report(), 'observations': self.frames.stats(),
                'active_navigation_goal': self.active_goal,
                'navigation_stop_confirmed': self.active_goal is None,
                'queued_navigation_results': queued, 'callback_overflows': overflows,
                'stale_navigation_results': self._stale_callbacks,
                'recent_execution_log': deepcopy(list(self._log))}
