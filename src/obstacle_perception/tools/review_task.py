"""Bounded review task with explicit navigation commands and cancellation ACKs.

No hardware is controlled here. An adapter executes returned commands and feeds
terminal navigation results / detector observations back into this controller.
All timestamps use one injected monotonic nanosecond timeline.
"""
from dataclasses import dataclass, asdict
import math

TERMINAL = {'completed', 'failed', 'cancelled'}
RESOLVED = {'unchanged', 'added', 'moved', 'removed', 'reappeared'}


def nonempty(value):
    return isinstance(value, str) and bool(value.strip())


@dataclass(frozen=True)
class Viewpoint:
    name: str
    position: tuple
    yaw: float
    reachable: bool
    path_cost_m: float
    target_ids: tuple

    def __post_init__(self):
        if not nonempty(self.name) or type(self.reachable) is not bool:
            raise ValueError('viewpoint requires name and boolean reachability')
        if len(self.position) != 3 or not all(type(x) in (int, float) and math.isfinite(x) for x in self.position):
            raise ValueError('viewpoint position must contain three finite numbers')
        for value in (self.yaw, self.path_cost_m):
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError('viewpoint yaw and cost must be finite numbers')
        if self.path_cost_m < 0 or any(not nonempty(x) for x in self.target_ids):
            raise ValueError('invalid viewpoint cost or targets')
        object.__setattr__(self, 'position', tuple(self.position))
        object.__setattr__(self, 'target_ids', tuple(self.target_ids))


@dataclass(frozen=True)
class ReviewConfig:
    max_attempts: int = 3
    navigation_timeout_ns: int = 30_000_000_000
    observation_timeout_ns: int = 5_000_000_000
    cancellation_timeout_ns: int = 5_000_000_000
    total_timeout_ns: int = 90_000_000_000

    def __post_init__(self):
        if any(type(v) is not int or v <= 0 for v in asdict(self).values()):
            raise ValueError('review limits must be positive integers')


class ReviewTask:
    def __init__(self, task_id, object_id, frame_id, viewpoints, config=None):
        if not all(nonempty(v) for v in (task_id, object_id, frame_id)):
            raise ValueError('task, object and reference frame IDs are required')
        self.points = tuple(viewpoints)
        if any(not isinstance(p, Viewpoint) for p in self.points):
            raise ValueError('viewpoints must contain Viewpoint instances')
        if len({p.name for p in self.points}) != len(self.points):
            raise ValueError('viewpoint names must be unique')
        self.task_id, self.object_id, self.frame_id = task_id, object_id, frame_id
        self.config = config or ReviewConfig()
        self.state = 'pending'
        self.reason = 'awaiting_dispatch'
        self.started_ns = self.now_ns = None
        self.finished_ns = None
        self.phase_started_ns = None
        self.arrived_ns = None
        self.goal_id = None
        self.active_point = None
        self.attempts = 0
        self.visited = set()
        self.history = []
        self.resolution = None
        self.cancel_outcome = None

    def _clock(self, now_ns):
        if type(now_ns) is not int or now_ns < 0 or (self.now_ns is not None and now_ns < self.now_ns):
            raise ValueError('review time must be nonnegative and monotonic')
        self.now_ns = now_ns
        if self.started_ns is None:
            self.started_ns = now_ns

    def _transition(self, state, reason):
        self.state, self.reason = state, reason
        if state in TERMINAL:
            self.finished_ns = self.now_ns
        self.phase_started_ns = self.now_ns
        self.history.append({'timestamp_ns': self.now_ns, 'state': state, 'reason': reason,
                             'goal_id': self.goal_id})

    def _cancel_navigation(self, outcome, reason):
        self.cancel_outcome = (outcome, reason)
        self._transition('cancelling', reason)
        return [{'command': 'cancel_navigation', 'goal_id': self.goal_id}]

    def _timeouts(self):
        if self.state in TERMINAL:
            return []
        if self.state == 'cancelling':
            if self.now_ns - self.phase_started_ns >= self.config.cancellation_timeout_ns:
                self._transition('failed', 'navigation_stop_unconfirmed')
            elif self.now_ns - self.started_ns >= self.config.total_timeout_ns and self.cancel_outcome[0] == 'pending':
                self.cancel_outcome = ('failed', 'total_timeout')
            return []
        if self.now_ns - self.started_ns >= self.config.total_timeout_ns:
            if self.state == 'navigating':
                return self._cancel_navigation('failed', 'total_timeout')
            self._transition('failed', 'total_timeout')
        elif self.state == 'navigating' and self.now_ns - self.phase_started_ns >= self.config.navigation_timeout_ns:
            return self._cancel_navigation('pending', 'navigation_timeout')
        elif self.state == 'observing' and self.now_ns - self.phase_started_ns >= self.config.observation_timeout_ns:
            self._transition('pending', 'observation_timeout')
        return []

    def tick(self, now_ns):
        self._clock(now_ns)
        commands = self._timeouts()
        if self.state != 'pending':
            return commands
        if self.attempts >= self.config.max_attempts:
            self._transition('failed', 'attempt_limit')
            return commands
        eligible = [p for p in self.points if p.reachable and self.object_id in p.target_ids
                    and p.name not in self.visited]
        if not eligible:
            self._transition('failed', 'no_reachable_viewpoint' if not self.attempts else 'viewpoints_exhausted')
            return commands
        point = min(eligible, key=lambda p: (p.path_cost_m, p.name))
        self.active_point = point
        self.visited.add(point.name)
        self.attempts += 1
        self.goal_id = f'{self.task_id}:{self.attempts}'
        self._transition('navigating', 'viewpoint_selected')
        return commands + [{'command': 'navigate', 'goal_id': self.goal_id, 'frame_id': self.frame_id,
                            'viewpoint': point.name, 'position': point.position, 'yaw': point.yaw}]

    def navigation_result(self, goal_id, outcome, now_ns):
        if outcome not in {'succeeded', 'failed', 'cancelled'}:
            raise ValueError('navigation result must be terminal')
        self._clock(now_ns)
        commands = self._timeouts()
        if goal_id != self.goal_id or self.state not in {'navigating', 'cancelling'}:
            return commands
        if self.state == 'cancelling':
            # Any terminal result confirms the old goal is no longer executing.
            state, reason = self.cancel_outcome
            self._transition(state, reason)
        elif outcome == 'succeeded':
            self.arrived_ns = now_ns
            self._transition('observing', 'viewpoint_reached')
            commands.append({'command': 'observe', 'goal_id': goal_id, 'object_id': self.object_id,
                             'after_timestamp_ns': now_ns})
        else:
            self._transition('pending', f'navigation_{outcome}')
        return commands

    def observation_result(self, goal_id, result, now_ns):
        if result['frame_id'] != self.frame_id:
            raise ValueError('observation reference frame differs from review task')
        stamp = result['timestamp_ns']
        if type(stamp) is not int or stamp < 0 or stamp > now_ns:
            raise ValueError('observation must have a valid nonfuture timestamp')
        states = result['states']
        if not isinstance(states, list):
            raise ValueError('observation states must be a list')
        targets = [s for s in states if s['object_id'] == self.object_id]
        if len(targets) > 1:
            raise ValueError('duplicate target states')
        if targets and (not nonempty(targets[0]['status']) or not nonempty(targets[0]['reason'])):
            raise ValueError('target status and reason must be nonempty')
        self._clock(now_ns)
        commands = self._timeouts()
        if (self.state != 'observing' or goal_id != self.goal_id or stamp <= self.arrived_ns):
            return commands
        if (targets and targets[0]['status'] in RESOLVED and
                targets[0]['reason'] != 'previously_confirmed'):
            self.resolution = {'status': targets[0]['status'], 'observation_timestamp_ns': stamp,
                               'reason': targets[0]['reason']}
            self._transition('completed', 'observation_resolved')
        return commands

    def cancel(self, now_ns):
        self._clock(now_ns)
        if self.state in TERMINAL:
            return []
        if self.state == 'cancelling':
            self.cancel_outcome = ('cancelled', 'user_cancelled')
            return self._timeouts()
        if self.state == 'navigating':
            return self._cancel_navigation('cancelled', 'user_cancelled')
        self._transition('cancelled', 'user_cancelled')
        return []

    def report(self):
        return {'task_id': self.task_id, 'object_id': self.object_id, 'frame_id': self.frame_id,
                'state': self.state, 'reason': self.reason, 'attempts': self.attempts,
                'elapsed_s': ((self.finished_ns if self.finished_ns is not None else self.now_ns)
                              - self.started_ns)/1e9 if self.started_ns is not None else 0,
                'resolution': dict(self.resolution) if self.resolution else None,
                'history': [dict(item) for item in self.history], 'config': asdict(self.config),
                'execution': 'controller_only'}
