"""Mission orchestration above change detection and sequential review tasks.

Patrol motion is owned by a future route adapter; finish_patrol is its explicit
completion signal. This controller does not claim to execute a patrol route.
"""
from dataclasses import dataclass, asdict

from change_detection import ChangeDetector, Config, Frame
from review_task import ReviewTask, ReviewConfig, Viewpoint, TERMINAL, RESOLVED, nonempty

@dataclass(frozen=True)
class MissionConfig:
    sensor_timeout_ns: int = 5_000_000_000
    max_observation_age_ns: int = 500_000_000
    total_timeout_ns: int = 600_000_000_000
    max_reviews: int = 10

    def __post_init__(self):
        if any(type(v) is not int or v <= 0 for v in asdict(self).values()):
            raise ValueError('mission limits must be positive integers')
        if self.max_observation_age_ns >= self.sensor_timeout_ns:
            raise ValueError('observation age must be less than sensor timeout')


class MissionController:
    def __init__(self, mission_id, viewpoints, config=None, detector_config=None, review_config=None):
        if not nonempty(mission_id):
            raise ValueError('mission ID must be nonempty and unique per run')
        self.mission_id = mission_id
        self.points = tuple(viewpoints)
        if any(not isinstance(p, Viewpoint) for p in self.points) or len({p.name for p in self.points}) != len(self.points):
            raise ValueError('viewpoints must have unique names')
        self.config = config or MissionConfig()
        self.detector_config = detector_config or Config()
        self.review_config = review_config or ReviewConfig()
        self.state, self.reason = 'building_baseline', 'awaiting_reference'
        self.detector = None
        self.now_ns = self.started_ns = self.finished_ns = self.last_capture_ns = None
        self.latest = None
        self.latest_valid = False
        self.pending = []
        self.active = None
        self.review_reports = []
        self.events = []
        self.history = []
        self.stop_outcome = None
        self.dropped_observations = 0
        self.unresolved = []

    def _clock(self, now_ns):
        if type(now_ns) is not int or now_ns < 0 or (self.now_ns is not None and now_ns < self.now_ns):
            raise ValueError('mission clock must be monotonic nonnegative nanoseconds')
        self.now_ns = now_ns
        if self.started_ns is None:
            self.started_ns = now_ns

    def _transition(self, state, reason):
        self.state, self.reason = state, reason
        self.history.append({'timestamp_ns': self.now_ns, 'state': state, 'reason': reason})
        if state in TERMINAL:
            self.finished_ns = self.now_ns

    def _fresh(self, frame, now_ns):
        if not isinstance(frame, Frame) or frame.timestamp_ns > now_ns:
            raise ValueError('expected a nonfuture Frame')
        return now_ns-frame.timestamp_ns <= self.config.max_observation_age_ns

    def establish_baseline(self, frame, now_ns):
        if self.state != 'building_baseline':
            raise ValueError('baseline can only be established once')
        if not self._fresh(frame, now_ns):
            raise ValueError('baseline capture is stale')
        detector = ChangeDetector(frame, self.detector_config)
        self._clock(now_ns)
        commands = self._watchdog()
        if self.state in TERMINAL:
            return commands
        self.detector = detector
        self.last_capture_ns = frame.timestamp_ns
        self._transition('patrolling', 'reference_ready')
        return commands

    def establish_reference(self, reference, *, map_id, frame_id, session_id,
                            localization_ok, now_ns):
        """Start a new patrol against a saved map after upstream relocalization.

        Loading is not a sensor observation or a mission checkpoint. Subsequent
        captures must be newer than now_ns; without them the watchdog expires.
        The saved detector configuration takes precedence over constructor defaults.
        """
        if self.state != 'building_baseline':
            raise ValueError('reference can only be established once')
        detector = ChangeDetector.from_reference(
            reference, map_id=map_id, frame_id=frame_id, session_id=session_id,
            timestamp_ns=now_ns, localization_ok=localization_ok)
        self._clock(now_ns)
        commands = self._watchdog()
        if self.state in TERMINAL:
            return commands
        self.detector = detector
        self.detector_config = detector.config
        self._transition('patrolling', 'saved_reference_ready')
        return commands

    def _stop(self, state, reason):
        self.stop_outcome = (state, reason)
        self.pending.clear()
        commands = []
        if self.active and self.active.state not in TERMINAL:
            commands = self.active.cancel(self.now_ns)
            if self.active.state not in TERMINAL:
                self._transition('stopping', reason)
                return commands
        if self.active:
            self._settle_review()
        else:
            self._transition(state, reason)
        return commands

    def _watchdog(self):
        if self.state in TERMINAL or self.state == 'stopping':
            return []
        if self.now_ns-self.started_ns >= self.config.total_timeout_ns:
            return self._stop('failed', 'mission_timeout')
        reference = self.last_capture_ns if self.last_capture_ns is not None else self.started_ns
        if self.now_ns-reference >= self.config.sensor_timeout_ns:
            return self._stop('failed', 'sensor_timeout')
        return []

    def _settle_review(self):
        if not self.active or self.active.state not in TERMINAL:
            return
        report = self.active.report()
        self.review_reports.append(report)
        self.active = None
        if report['reason'] == 'navigation_stop_unconfirmed':
            self.pending.clear()
            self._transition('failed', 'navigation_stop_unconfirmed')
        elif self.stop_outcome:
            self._transition(*self.stop_outcome)
        else:
            if report['state'] != 'completed':
                self.unresolved.append(report['object_id'])
            self._transition('review_pending', 'review_finished')

    def ingest(self, frame, now_ns):
        fresh = self._fresh(frame, now_ns)
        if self.detector is None:
            raise ValueError('establish a baseline before ingesting observations')
        self._clock(now_ns)
        commands = self._watchdog()
        if self.state in TERMINAL or self.state == 'stopping':
            return commands
        if not fresh or frame.timestamp_ns <= self.detector.last_timestamp_ns:
            self.dropped_observations += 1
            return commands
        result = self.detector.process(frame)
        self.last_capture_ns = frame.timestamp_ns
        self.latest = result
        self.latest_valid = frame.localization_ok and frame.detections_valid
        self.events.extend(result['events'])
        if self.state in {'review_pending', 'reviewing'} and not frame.localization_ok:
            return commands + self._stop('failed', 'localization_unreliable')
        if self.active:
            commands += self.active.observation_result(self.active.goal_id, result, now_ns)
            self._settle_review()
        return commands

    def finish_patrol(self, now_ns):
        if self.state != 'patrolling':
            raise ValueError('patrol completion requires patrolling state')
        self._clock(now_ns)
        commands = self._watchdog()
        if self.state in TERMINAL:
            return commands
        if self.latest is None:
            return self._stop('failed', 'no_patrol_observations')
        if not self.latest_valid:
            return self._stop('failed', 'invalid_patrol_observations')
        confirmed_ids = {t.object_id for t in self.detector.visibility_targets()}
        uncertain = {s['object_id'] for s in self.latest['states']
                     if s['status'] in {'uncertain', 'suspected_missing'}}
        targets = sorted(uncertain & confirmed_ids)
        self.unresolved.extend(sorted(uncertain - confirmed_ids))
        self.pending = targets[:self.config.max_reviews]
        self.unresolved.extend(targets[self.config.max_reviews:])
        self._transition('review_pending', 'patrol_finished')
        return commands

    def tick(self, now_ns):
        self._clock(now_ns)
        commands = self._watchdog()
        if self.state in TERMINAL:
            return commands
        if self.active:
            commands += self.active.tick(now_ns)
            self._settle_review()
            return commands
        if self.state != 'review_pending':
            return commands
        if not self.latest_valid:
            return commands
        current = {s['object_id']: s['status'] for s in self.latest['states']}
        while self.pending and current.get(self.pending[0]) in RESOLVED:
            target = self.pending.pop(0)
            self.history.append({'timestamp_ns': now_ns, 'state': self.state,
                                 'reason': 'review_no_longer_needed', 'object_id': target})
        if not self.pending:
            self._transition('failed' if self.unresolved else 'completed',
                             'unresolved_reviews' if self.unresolved else 'mission_finished')
            return commands
        target = self.pending.pop(0)
        self.active = ReviewTask(f'{self.mission_id}:review:{len(self.review_reports)+1}',
                                 target, self.detector.frame_id, self.points, self.review_config)
        self._transition('reviewing', 'review_dispatched')
        commands += self.active.tick(now_ns)
        self._settle_review()
        return commands

    def navigation_result(self, goal_id, outcome, now_ns):
        self._clock(now_ns)
        commands = self._watchdog()
        if self.active and self.state not in TERMINAL:
            commands += self.active.navigation_result(goal_id, outcome, now_ns)
            self._settle_review()
        return commands

    def cancel(self, now_ns):
        self._clock(now_ns)
        if self.state in TERMINAL:
            return []
        return self._stop('cancelled', 'user_cancelled')

    def abort(self, reason, now_ns):
        """Execution adapter fault: request stop without inventing a stop ACK."""
        if not nonempty(reason):
            raise ValueError('abort reason must be nonempty')
        self._clock(now_ns)
        if self.state in TERMINAL:
            return []
        return self._stop('failed', reason)

    def report(self):
        from copy import deepcopy
        end = self.finished_ns if self.finished_ns is not None else self.now_ns
        return deepcopy({'mission_id': self.mission_id, 'state': self.state, 'reason': self.reason,
                         'elapsed_s': (end-self.started_ns)/1e9 if end is not None else 0,
                         'events': self.events, 'reviews': self.review_reports,
                         'active_review': self.active.report() if self.active else None,
                         'pending_objects': self.pending, 'unresolved_objects': self.unresolved,
                         'history': self.history, 'dropped_observations': self.dropped_observations,
                         'config': asdict(self.config),
                         'detector_config': asdict(self.detector_config),
                         'reference_context': self.detector.reference_context if self.detector else None,
                         'execution': 'controller_only'})
