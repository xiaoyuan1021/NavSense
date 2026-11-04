"""Live reference learning, patrol and review over one navigation owner.

Only submit_frame is a producer-thread API. All other methods belong to one
owner loop, using ROS nanoseconds and actual capture timestamps. Starting arms
the run; its first navigation waits for a fresh valid capture newer than start.
Keep stepping after cancellation/failure until report()['can_handoff'] is true.
This module neither synthesizes detections nor marks cancellation as a stop ACK.
"""
from collections import deque
from copy import deepcopy
import math
from threading import Lock
import uuid

from change_detection import ChangeDetector, Config, Frame, VisibilityTarget
from mission_controller import MissionConfig, MissionController
from mission_runtime import MissionRuntime
from observation_buffer import ObservationBuffer
from patrol_route import PatrolConfig, PatrolRoute
from reference_store import load_reference, save_reference
from review_task import ReviewConfig, Viewpoint, TERMINAL


class LiveSystemCoordinator:
    def __init__(self, navigation, map_id, frame_id='map', *, mission_config=None,
                 detector_config=None, review_config=None, patrol_config=None,
                 frame_capacity=5, event_capacity=100, object_capacity=512):
        if any(not isinstance(v, str) or not v.strip() for v in (map_id, frame_id)):
            raise ValueError('map and frame identities are required')
        if not all(callable(getattr(navigation, key, None)) for key in ('start', 'cancel')):
            raise ValueError('navigation must implement start and cancel')
        if any(type(v) is not int or v <= 0 for v in (frame_capacity, event_capacity, object_capacity)):
            raise ValueError('coordinator capacities must be positive integers')
        self.mission_config = mission_config if mission_config is not None else MissionConfig()
        self.detector_config = detector_config if detector_config is not None else Config()
        self.review_config = review_config if review_config is not None else ReviewConfig()
        self.patrol_config = patrol_config if patrol_config is not None else PatrolConfig()
        for value, cls in ((self.mission_config, MissionConfig), (self.detector_config, Config),
                           (self.review_config, ReviewConfig), (self.patrol_config, PatrolConfig)):
            if not isinstance(value, cls):
                raise ValueError(f'expected {cls.__name__}')
        if self.detector_config.confirmations < 2:
            raise ValueError('reference learning requires multiple confirming captures')
        self.navigation, self.map_id, self.frame_id = navigation, map_id, frame_id
        self.frame_capacity, self.event_capacity, self.object_capacity = frame_capacity, event_capacity, object_capacity
        self._input_lock = Lock()
        self.frames = self._new_buffer()
        self._input_fault = None
        self._input_errors = self._ignored_frames = 0
        self.reference = self.route = self.runtime = self.detector = None
        self.stage, self.reason = 'idle', 'awaiting_reference'
        self.now_ns = self.started_ns = self._last_capture_ns = None
        self._running = self._activated = False
        self._mode = self._session_id = None
        self._stop_outcome = None
        self._latest = None
        self._events = deque(maxlen=event_capacity)
        self._events_dropped = 0
        self._last_error = ''
        self._clock_reset = False
        self._candidate_settle_until_ns = None
        self._candidate_settle_timed_out = False

    def _new_buffer(self):
        return ObservationBuffer(self.frame_capacity, self.mission_config.max_observation_age_ns)

    @staticmethod
    def _valid_time(now_ns):
        if type(now_ns) is not int or now_ns < 0:
            raise ValueError('time must be nonnegative integer nanoseconds')

    def _goals_stopped(self):
        return ((self.route is None or self.route.active_goal is None)
                and (self.runtime is None or self.runtime.active_goal is None)
                and getattr(self.navigation, 'active_goal', None) is None)

    @property
    def busy(self):
        # A manual/standalone patrol goal is another owner's activity. Do not
        # claim it here, or a GUI may route its cancel button to this idle run.
        return (self._running
                or (self.route is not None and self.route.active_goal is not None)
                or (self.runtime is not None and self.runtime.active_goal is not None))

    def _require_idle(self):
        if self.busy or getattr(self.navigation, 'active_goal', None) is not None:
            raise RuntimeError('wait for the current navigation owner to stop')

    def _start(self, mode, points, now_ns):
        self._valid_time(now_ns)
        self._require_idle()
        if mode == 'patrol' and self.reference is None:
            raise RuntimeError('a completed reference survey or loaded reference is required')
        session = mode + '-' + uuid.uuid4().hex
        # Validate the complete route before changing the previous run's report.
        route = PatrolRoute(session, self.frame_id, points, self.navigation, self.patrol_config)
        runtime = None
        if mode == 'patrol':
            mission = MissionController(session, (), self.mission_config,
                                        self.detector_config, self.review_config)
            runtime = MissionRuntime(mission, self.navigation, frame_capacity=self.frame_capacity,
                                     log_capacity=self.event_capacity)
        with self._input_lock:
            self.frames = self._new_buffer()
            self._input_fault = None
            self._input_errors = self._ignored_frames = 0
        self.route, self.runtime, self.detector = route, runtime, None
        self.now_ns = self.started_ns = now_ns
        self._last_capture_ns = None
        self._mode, self._session_id = mode, session
        self._running, self._activated = True, False
        self._stop_outcome = None
        self._latest = None
        self._events.clear()
        self._events_dropped = 0
        self._last_error, self._clock_reset = '', False
        self._candidate_settle_until_ns = None
        self._candidate_settle_timed_out = False
        self.stage = 'reference' if mode == 'reference' else 'patrolling'
        self.reason = 'waiting_for_observation'

    def start_reference(self, points, now_ns):
        self._start('reference', points, now_ns)

    def start_patrol(self, points, now_ns):
        self._start('patrol', points, now_ns)

    def submit_frame(self, frame, received_ns):
        """Enqueue without retiming. Malformed input becomes an owner-loop fault."""
        with self._input_lock:
            if not self._running or self._stop_outcome is not None:
                self._ignored_frames += 1
                return False
            try:
                return self.frames.push(frame, received_ns)
            except (ValueError, TypeError) as exc:
                self._input_errors += 1
                if self._input_fault is None:
                    self._input_fault = ('invalid_observation', str(exc)[:1000])
                return False

    def _stop(self, outcome, reason, detail=''):
        if self._stop_outcome is None:
            self._stop_outcome = (outcome, reason)
            self.stage, self.reason = 'stopping', reason
            self._last_error = str(detail)[:1000]
            # MissionRuntime does not own patrol motion. Both must be stopped.
            for owner in (self.route, self.runtime):
                if owner is not None:
                    try:
                        owner.cancel(self.now_ns)
                    except Exception as exc:
                        self._last_error = str(exc)[:1000]
                        goal = owner.active_goal
                        if goal is not None:
                            try:
                                self.navigation.cancel(goal)
                            except Exception as cancel_exc:
                                self._last_error = str(cancel_exc)[:1000]
        self._finish_stop()

    def _finish_stop(self):
        if self._stop_outcome and self._goals_stopped():
            self.stage, self.reason = self._stop_outcome
            self._running = False

    def _clock(self, now_ns):
        self._valid_time(now_ns)
        if self._running and self.now_ns is not None and now_ns < self.now_ns:
            self._clock_reset = True
            self._stop('failed', 'clock_reset')
            # Drain callbacks on the old timeline. Never retime sensor captures.
            return self.now_ns
        self.now_ns = now_ns
        return now_ns

    def cancel(self, now_ns):
        self._clock(now_ns)
        if self._running:
            self._stop('cancelled', 'user_cancelled')

    def abort(self, reason, now_ns):
        if not isinstance(reason, str) or not reason.strip():
            raise ValueError('abort reason must be nonempty')
        self._clock(now_ns)
        if self._running:
            self._stop('failed', reason)

    def _capture_result(self, result):
        if result is self._latest:
            return
        self._latest = result
        for event in result['events']:
            if len(self._events) == self.event_capacity:
                self._events_dropped += 1
            self._events.append(deepcopy(event))

    def _trim_runtime(self):
        if self.runtime is None:
            return
        mission = self.runtime.mission
        del mission.events[:-self.event_capacity]
        del mission.history[:-self.event_capacity]
        if mission.latest is not None:
            self._capture_result(mission.latest)

    def _activate(self, frame):
        if self._mode == 'reference':
            # An empty structural baseline does not confirm the first detection.
            self.detector = ChangeDetector(Frame(self.started_ns, self.frame_id, True), self.detector_config)
        else:
            self.runtime.mission.establish_reference(self.reference, map_id=self.map_id,
                frame_id=self.frame_id, session_id=self._session_id,
                localization_ok=frame.localization_ok, now_ns=self.started_ns)
            self.detector = self.runtime.mission.detector
        self._activated = True
        self.reason = 'survey_running' if self._mode == 'reference' else 'patrol_running'

    def _consume(self, frame):
        if frame.timestamp_ns <= self.started_ns:
            with self._input_lock:
                self._ignored_frames += 1
            return
        if frame.frame_id != self.frame_id:
            self._stop('failed', 'reference_frame_changed')
        elif not frame.localization_ok:
            self._stop('failed', 'localization_unreliable')
        elif not frame.detections_valid:
            self._stop('failed', 'detections_unavailable')
        elif len(frame.detections) > self.object_capacity:
            self._stop('failed', 'object_capacity_exceeded')
        if self._stop_outcome:
            return
        if not self._activated:
            self._activate(frame)
        if frame.timestamp_ns <= self.detector.last_timestamp_ns:
            return
        self._last_capture_ns = frame.timestamp_ns
        if self._mode == 'reference':
            self._capture_result(self.detector.process(frame))
        else:
            self.runtime.submit_frame(frame, self.now_ns)

    def _review_points(self):
        arrived = {a['waypoint'] for a in self.route.report()['arrivals']}
        points = [p for p in self.route.points if p.name in arrived]
        targets = tuple(t.object_id for t in self.detector.visibility_targets())
        # Reachability was demonstrated by this patrol. Cost is only Euclidean
        # distance from its last point, not a fabricated Nav2 planner result.
        anchor = points[-1].position if points else (0, 0, 0)
        return tuple(Viewpoint(p.name, p.position, p.yaw, True,
                               math.dist(anchor, p.position), targets) for p in points)

    def _begin_reviews(self):
        self.runtime.mission.points = self._review_points()
        self.stage, self.reason = 'reviewing', 'patrol_finished'
        self.runtime.finish_patrol(self.now_ns)

    def _advance(self):
        if self.runtime is not None and self._activated:
            self.runtime.step(self.now_ns)
            self._trim_runtime()
            mission = self.runtime.mission
            if mission.state in {'failed', 'cancelled', 'stopping'}:
                self._stop('failed' if mission.state != 'cancelled' else 'cancelled', mission.reason)
                return
        if self.detector is not None and len(self.detector.records) > self.object_capacity:
            self._stop('failed', 'object_capacity_exceeded')
            return
        if self.stage in {'reference', 'patrolling'} and self._activated:
            if self.route.state == 'pending':
                self.route.start(self.now_ns)
            self.route.step(self.now_ns)
            route_report = self.route.report()
            if self.route.state in {'failed', 'cancelled', 'stopping'}:
                self._stop('failed', self.route.reason)
                return
            if self.route.state == 'completed' and route_report['can_handoff']:
                if self._mode == 'reference':
                    reference = self.detector.export_reference(self.map_id, self._session_id)
                    if not any(obj.present for obj in reference.objects):
                        self._stop('failed', 'no_confirmed_reference')
                        return
                    self.reference = reference
                    self.stage, self.reason, self._running = 'reference_ready', 'reference_survey_finished', False
                else:
                    # A new cluster in the route's last capture is still only
                    # a candidate. Give real subsequent captures a bounded
                    # opportunity to confirm it or make it disappear before
                    # MissionController snapshots its unresolved objects.
                    candidates = any(not record.confirmed for record in self.detector.records.values())
                    if candidates:
                        if self._candidate_settle_until_ns is None:
                            config = self.detector.config  # Saved reference config wins.
                            duration = max(config.candidate_ttl_ns, config.confirmations * config.max_gap_ns)
                            self._candidate_settle_until_ns = self.now_ns + duration
                        if self.now_ns < self._candidate_settle_until_ns:
                            self.reason = 'confirming_new_candidates'
                            return
                    self._begin_reviews()
                    self.runtime.step(self.now_ns)
                    self._trim_runtime()
        if self.stage == 'reviewing':
            mission = self.runtime.mission
            if mission.state in TERMINAL or mission.state == 'stopping':
                if mission.state == 'completed' and self._goals_stopped():
                    self.stage, self.reason, self._running = 'completed', mission.reason, False
                else:
                    self._stop('failed' if mission.state != 'cancelled' else 'cancelled', mission.reason)

    def step(self, now_ns):
        self._clock(now_ns)
        if not self._running:
            return
        try:
            if self._stop_outcome is None:
                with self._input_lock:
                    fault, self._input_fault = self._input_fault, None
                    frame = self.frames.pop_latest(self.now_ns)
                if fault:
                    self._stop('failed', *fault)
                elif self.now_ns-self.started_ns >= self.mission_config.total_timeout_ns:
                    self._stop('failed', 'mission_timeout')
                elif self.now_ns-(self._last_capture_ns if self._last_capture_ns is not None
                                  else self.started_ns) >= self.mission_config.sensor_timeout_ns:
                    self._stop('failed', 'sensor_timeout')
                elif (self.stage == 'patrolling' and self._candidate_settle_until_ns is not None
                      and self.now_ns >= self._candidate_settle_until_ns):
                    # Deadline first, as for the existing navigation/watchdog
                    # limits. A late owner-loop tick must not use an after-limit
                    # capture to convert an unresolved candidate into success.
                    self._candidate_settle_timed_out = True
                    if frame is not None:
                        with self._input_lock:
                            self._ignored_frames += 1
                    self._begin_reviews()
                elif frame is not None:
                    self._consume(frame)
                if self._stop_outcome is None:
                    self._advance()
            if self._stop_outcome is not None:
                # Late true terminal callbacks still release ownership after a
                # route/review cancellation timeout. They cannot change failure.
                if self.route is not None:
                    self.route.step(self.now_ns)
                if self.runtime is not None:
                    self.runtime.step(self.now_ns)
                    self._trim_runtime()
                self._finish_stop()
        except Exception as exc:
            self._stop('failed', 'coordinator_error', str(exc))

    def visibility_targets(self):
        if self.detector is not None:
            return self.detector.visibility_targets()
        if self.reference is not None and self._mode != 'reference':
            return tuple(VisibilityTarget(obj.object_id, obj.detection.position)
                         for obj in self.reference.objects if obj.present)
        return ()

    def save_reference(self, path):
        self._require_idle()
        if self.reference is None:
            raise RuntimeError('no completed reference survey to save')
        save_reference(self.reference, path)

    def load_reference(self, path):
        self._require_idle()
        reference = load_reference(path)
        if reference.map_id != self.map_id or reference.frame_id != self.frame_id:
            raise ValueError('reference map/frame identity does not match')
        if len(reference.objects) > self.object_capacity or not any(obj.present for obj in reference.objects):
            raise ValueError('reference requires present objects within the capacity limit')
        self.reference = reference
        self.route = self.runtime = self.detector = None
        self._mode = self._session_id = None
        self._latest = None
        self._events.clear()
        self._events_dropped = 0
        self._stop_outcome = None
        self._activated = self._clock_reset = False
        self._candidate_settle_until_ns = None
        self._candidate_settle_timed_out = False
        self.now_ns = self.started_ns = self._last_capture_ns = None
        self._last_error = ''
        with self._input_lock:
            self.frames = self._new_buffer()
            self._input_fault = None
            self._input_errors = self._ignored_frames = 0
        self.stage, self.reason = 'reference_ready', 'reference_loaded'

    def report(self):
        with self._input_lock:
            observations = self.frames.stats()
            observations.update(invalid=self._input_errors, ignored=self._ignored_frames)
        return deepcopy({
            'stage': self.stage, 'reason': self.reason, 'busy': self.busy,
            'can_handoff': not self.busy and self._goals_stopped(),
            'map_id': self.map_id, 'frame_id': self.frame_id,
            'session_id': self._session_id, 'reference_ready': self.reference is not None,
            'reference_objects': self.reference.to_dict()['objects'] if self.reference else [],
            'latest_states': self._latest['states'] if self._latest else [],
            'events': list(self._events),
            'route': self.route.report() if self.route else None,
            'runtime': self.runtime.report() if self.runtime else None,
            'observations': observations,
            'diagnostics': {'last_error': self._last_error, 'clock_reset': self._clock_reset,
                            'events_dropped': self._events_dropped,
                            'navigation_stop_confirmed': self._goals_stopped(),
                            'last_capture_ns': self._last_capture_ns,
                            'candidate_settle_until_ns': self._candidate_settle_until_ns,
                            'candidate_settle_timed_out': self._candidate_settle_timed_out,
                            'reference_confirmed_objects': sum(r.confirmed for r in self.detector.records.values())
                                if self.detector is not None and self._mode == 'reference' else 0},
        })
