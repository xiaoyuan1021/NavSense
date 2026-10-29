"""Conservative offline change baseline. Standard library only; no ROS imports.

Positions must already share one stable reference frame. Visibility is supplied
evidence about each record's last confirmed position, not inferred from misses.
"""

from dataclasses import dataclass, field, asdict
import math
from types import MappingProxyType


VISIBILITY = {'clear', 'occluded', 'out_of_view', 'invalid_depth', 'unknown'}


@dataclass(frozen=True)
class VisibilityEvidence:
    status: str
    source_id: str
    timestamp_ns: int
    reference: str

    def __post_init__(self):
        if self.status not in VISIBILITY:
            raise ValueError('invalid visibility status')
        if type(self.timestamp_ns) is not int or self.timestamp_ns < 0:
            raise ValueError('evidence timestamp must be a nonnegative integer')
        if any(not isinstance(v, str) or not v.strip() for v in (self.source_id, self.reference)):
            raise ValueError('evidence source and reference must be nonempty')


@dataclass(frozen=True)
class VisibilityTarget:
    object_id: str
    position: tuple


@dataclass(frozen=True)
class Detection:
    category: str
    position: tuple
    evidence: str
    confidence: float = 1.0
    model_version: str = 'unspecified'

    def __post_init__(self):
        if not isinstance(self.category, str) or not self.category.strip():
            raise ValueError('category must be nonempty')
        if len(self.position) != 3 or any(
                isinstance(x, bool) or not isinstance(x, (int, float)) or
                not math.isfinite(x) for x in self.position):
            raise ValueError('position must contain three finite numbers')
        if not isinstance(self.evidence, str) or not self.evidence.strip():
            raise ValueError('evidence reference must be nonempty')
        if type(self.confidence) not in (int, float) or not math.isfinite(self.confidence) or not 0 <= self.confidence <= 1:
            raise ValueError('confidence must be a finite number in [0, 1]')
        if not isinstance(self.model_version, str) or not self.model_version.strip():
            raise ValueError('model_version must be nonempty')
        object.__setattr__(self, 'position', tuple(self.position))


@dataclass(frozen=True)
class Frame:
    timestamp_ns: int
    frame_id: str
    localization_ok: bool
    detections: tuple = ()
    visibility: dict = field(default_factory=dict)
    detections_valid: bool = True

    def __post_init__(self):
        if type(self.timestamp_ns) is not int or self.timestamp_ns < 0:
            raise ValueError('timestamp_ns must be a nonnegative integer')
        if not isinstance(self.frame_id, str) or not self.frame_id.strip():
            raise ValueError('frame_id must be nonempty')
        if type(self.localization_ok) is not bool:
            raise ValueError('localization_ok must be boolean')
        if type(self.detections_valid) is not bool:
            raise ValueError('detections_valid must be boolean')
        if not self.detections_valid and self.detections:
            raise ValueError('unavailable detection results must be empty')
        if any(not isinstance(d, Detection) for d in self.detections):
            raise ValueError('detections must contain Detection instances')
        evidence = {}
        for key, value in self.visibility.items():
            if not isinstance(key, str):
                raise ValueError('visibility object id must be a string')
            if isinstance(value, str):
                value = VisibilityEvidence(value, 'annotation', self.timestamp_ns,
                                           f'visibility:{key}:{self.timestamp_ns}:{value}')
            elif isinstance(value, dict):
                value = VisibilityEvidence(**value)
            if not isinstance(value, VisibilityEvidence):
                raise ValueError('invalid visibility evidence')
            evidence[key] = value
        object.__setattr__(self, 'detections', tuple(self.detections))
        object.__setattr__(self, 'visibility', MappingProxyType(evidence))

    @classmethod
    def from_dict(cls, data):
        if 'detections' not in data or not isinstance(data['detections'], list):
            raise ValueError('detections must be an explicit list; use detections_valid=false for unavailable inference')
        return cls(data['timestamp_ns'], data['frame_id'], data['localization_ok'],
                   tuple(Detection(**d) for d in data['detections']),
                   data.get('visibility', {}), data.get('detections_valid', True))


@dataclass(frozen=True)
class Config:
    association_distance: float = 1.0
    movement_distance: float = 0.2
    candidate_tolerance: float = 0.15
    confirmations: int = 3
    max_gap_ns: int = 1_000_000_000
    candidate_ttl_ns: int = 2_000_000_000

    def __post_init__(self):
        for value in (self.association_distance, self.movement_distance,
                      self.candidate_tolerance):
            if isinstance(value, bool) or not math.isfinite(value) or value <= 0:
                raise ValueError('distance thresholds must be finite and positive')
        if self.movement_distance >= self.association_distance:
            raise ValueError('movement_distance must be below association_distance')
        if type(self.confirmations) is not int or self.confirmations < 1:
            raise ValueError('confirmations must be an integer >= 1')
        if type(self.max_gap_ns) is not int or self.max_gap_ns <= 0:
            raise ValueError('max_gap_ns must be a positive integer')
        if type(self.candidate_ttl_ns) is not int or self.candidate_ttl_ns <= 0:
            raise ValueError('candidate_ttl_ns must be a positive integer')


@dataclass
class Record:
    object_id: str
    category: str
    position: tuple
    evidence: str
    confidence: float = 1.0
    model_version: str = 'unspecified'
    confirmed: bool = True
    present: bool = True
    candidate: tuple | None = None
    candidate_kind: str = ''
    hits: int = 0
    misses: int = 0
    supporting_observations: list = field(default_factory=list)
    last_unique_match_ns: int = 0
    evidence_watermarks: dict = field(default_factory=dict)
    last_clear_observation_ns: int | None = None

    def reset(self):
        self.candidate = None
        self.candidate_kind = ''
        self.hits = self.misses = 0
        self.supporting_observations.clear()
        self.last_clear_observation_ns = None


class ChangeDetector:
    def __init__(self, baseline, config=None):
        if not baseline.localization_ok or not baseline.detections_valid:
            raise ValueError('baseline requires reliable localization and valid detections')
        self.config = config or Config()
        self.frame_id = baseline.frame_id
        self.last_timestamp_ns = baseline.timestamp_ns
        self.records = {}
        self.next_id = 1
        self.reference_context = None
        # Baseline is a curated reference capture, not an automatically confirmed map.
        for detection in baseline.detections:
            self._new_record(detection, confirmed=True)

    def _new_record(self, detection, confirmed):
        object_id = f'obj-{self.next_id:04d}'
        self.next_id += 1
        record = Record(object_id, detection.category, detection.position,
                        detection.evidence, confidence=detection.confidence,
                        model_version=detection.model_version, confirmed=confirmed,
                        last_unique_match_ns=self.last_timestamp_ns)
        self.records[object_id] = record
        return record

    def visibility_targets(self):
        """Immutable snapshots; callers need no access to tracking internals."""
        return tuple(VisibilityTarget(r.object_id, r.position)
                     for r in self.records.values() if r.confirmed and r.present)

    def export_reference(self, map_id, session_id):
        """Export confirmed objects only; event history remains in patrol reports."""
        from reference_store import ReferenceMap, ReferenceObject
        if self.reference_context and (map_id != self.reference_context['map_id'] or
                                       session_id != self.reference_context['session_id']):
            raise ValueError('cannot relabel loaded reference map or active session')
        objects = tuple(ReferenceObject(r.object_id,
                        Detection(r.category, r.position, r.evidence, r.confidence, r.model_version), r.present)
                        for r in self.records.values() if r.confirmed)
        return ReferenceMap(map_id, session_id, self.frame_id, self.last_timestamp_ns,
                            self.next_id, self.config, objects)

    @classmethod
    def from_reference(cls, reference, *, map_id, frame_id, session_id, timestamp_ns, localization_ok):
        """Start a NEW patrol after verified relocalization in the same map.

        This is not crash recovery: candidate counters and capture watermarks
        are reset for a new sensor/clock session, never inferred from old time.
        """
        from reference_store import ReferenceMap
        if not isinstance(reference, ReferenceMap):
            raise ValueError('expected validated ReferenceMap')
        if map_id != reference.map_id or frame_id != reference.frame_id:
            raise ValueError('map identity or reference frame changed; explicit registration is required')
        if not isinstance(session_id, str) or not session_id.strip() or session_id == reference.source_session_id:
            raise ValueError('loading a reference requires a distinct new session ID')
        detector = cls(Frame(timestamp_ns, frame_id, localization_ok), reference.config)
        for obj in reference.objects:
            d = obj.detection
            detector.records[obj.object_id] = Record(obj.object_id, d.category, d.position, d.evidence,
                confidence=d.confidence, model_version=d.model_version, present=obj.present,
                last_unique_match_ns=timestamp_ns)
        detector.next_id = reference.next_object_id
        detector.reference_context = {'map_id': map_id, 'session_id': session_id,
            'source_session_id': reference.source_session_id,
            'reference_timestamp_ns': reference.captured_timestamp_ns}
        return detector

    def _advance(self, record, detection, kind):
        record.last_unique_match_ns = self.last_timestamp_ns
        if (record.candidate_kind != kind or record.candidate is None or
                math.dist(record.candidate, detection.position) > self.config.candidate_tolerance):
            record.candidate = detection.position
            record.candidate_kind = kind
            record.hits = 0
            record.supporting_observations.clear()
        record.hits += 1
        record.misses = 0
        record.supporting_observations.append({
            'timestamp_ns': self.last_timestamp_ns,
            'position': detection.position, 'evidence': detection.evidence,
            'confidence': detection.confidence, 'model_version': detection.model_version})
        return record.hits >= self.config.confirmations

    def process(self, frame):
        if frame.frame_id != self.frame_id:
            raise ValueError('reference frame changed; transform observations before processing')
        if frame.timestamp_ns <= self.last_timestamp_ns:
            raise ValueError('timestamps must strictly increase')
        if set(frame.visibility) - self.records.keys():
            raise ValueError('visibility refers to an unknown object id')
        if frame.timestamp_ns - self.last_timestamp_ns > self.config.max_gap_ns:
            for record in self.records.values():
                record.reset()
        self.last_timestamp_ns = frame.timestamp_ns
        states, events = [], []

        def state(record, status, reason):
            states.append({'object_id': record.object_id, 'category': record.category,
                           'position': record.position, 'status': status, 'reason': reason})

        def event(record, kind, before, after, evidence, detection=None):
            events.append({'object_id': record.object_id, 'category': record.category,
                           'kind': kind, 'timestamp_ns': frame.timestamp_ns,
                           'frame_id': self.frame_id, 'before': before, 'after': after,
                           'reference_evidence': record.evidence, 'evidence': evidence,
                           'reference_model_version': record.model_version,
                           'model_version': detection.model_version if detection else record.model_version,
                           'reference_confidence': record.confidence,
                           'observation_confidence': detection.confidence if detection else None,
                           'supporting_observations': list(record.supporting_observations),
                           'algorithm_version': 'offline-baseline-v2',
                           'reference_context': dict(self.reference_context) if self.reference_context else None,
                           'config': asdict(self.config)})

        for object_id, record in list(self.records.items()):
            if (not record.confirmed and
                    frame.timestamp_ns - record.last_unique_match_ns >= self.config.candidate_ttl_ns):
                state(record, 'discarded', 'candidate_expired')
                del self.records[object_id]

        if not frame.localization_ok or not frame.detections_valid:
            for record in self.records.values():
                record.reset()
                state(record, 'uncertain', 'localization_unreliable' if not frame.localization_ok
                      else 'detections_unavailable')
            return {'timestamp_ns': frame.timestamp_ns, 'frame_id': self.frame_id, 'states': states, 'events': events}

        # Require a unique edge on BOTH ends. Never choose arbitrarily among
        # same-class neighbours; all involved observations remain unresolved.
        edges = {}
        reverse = {i: [] for i in range(len(frame.detections))}
        for object_id, record in self.records.items():
            anchor = record.position if record.confirmed else (record.candidate or record.position)
            edges[object_id] = [i for i, d in enumerate(frame.detections)
                                if d.category == record.category and
                                math.dist(anchor, d.position) <= self.config.association_distance]
            for i in edges[object_id]:
                reverse[i].append(object_id)

        for object_id, record in list(self.records.items()):
            candidates = edges[object_id]
            if candidates and (len(candidates) != 1 or len(reverse[candidates[0]]) != 1):
                record.reset()
                state(record, 'uncertain', 'ambiguous_association')
                continue
            if candidates:
                detection = frame.detections[candidates[0]]
                if not record.confirmed:
                    kind = 'added'
                elif not record.present:
                    kind = 'reappeared'
                elif math.dist(record.position, detection.position) >= self.config.movement_distance:
                    kind = 'moved'
                else:
                    record.reset()
                    state(record, 'unchanged', 'matched_reference')
                    continue
                if self._advance(record, detection, kind):
                    before = record.position if record.confirmed else None
                    event(record, kind, before, detection.position, detection.evidence, detection)
                    record.position = detection.position
                    record.evidence = detection.evidence
                    record.confidence = detection.confidence
                    record.model_version = detection.model_version
                    record.confirmed = record.present = True
                    record.reset()
                    state(record, kind, 'consecutive_observations')
                else:
                    state(record, 'uncertain', f'pending_{kind}')
                continue

            if record.hits:
                record.supporting_observations.clear()
            record.hits = 0
            record.candidate = None
            record.candidate_kind = ''
            if not record.confirmed:
                del self.records[object_id]
                continue
            evidence = frame.visibility.get(object_id)
            visibility = evidence.status if evidence is not None else 'unknown'
            if not record.present:
                record.misses = 0
                state(record, 'removed', 'previously_confirmed')
            elif visibility != 'clear':
                record.reset()
                state(record, 'uncertain', visibility)
            else:
                if (record.last_clear_observation_ns is not None and
                        frame.timestamp_ns - record.last_clear_observation_ns > self.config.max_gap_ns):
                    record.reset()
                watermark = record.evidence_watermarks.get(evidence.source_id, -1)
                if evidence.timestamp_ns <= watermark:
                    state(record, 'uncertain', 'reused_or_out_of_order_visibility')
                    continue
                # Watermarks survive streak resets and object movement/reappearance.
                record.evidence_watermarks[evidence.source_id] = evidence.timestamp_ns
                record.last_clear_observation_ns = frame.timestamp_ns
                record.misses += 1
                record.supporting_observations.append({
                    'timestamp_ns': frame.timestamp_ns, 'position': record.position,
                    'visibility': 'clear',
                    'evidence': evidence.reference,
                    'visibility_source_id': evidence.source_id,
                    'visibility_timestamp_ns': evidence.timestamp_ns})
                if record.misses >= self.config.confirmations:
                    event(record, 'removed', record.position, None,
                          evidence.reference)
                    record.present = False
                    record.reset()
                    state(record, 'removed', 'consecutive_clear_misses')
                else:
                    state(record, 'suspected_missing', 'pending_clear_misses')

        for i, detection in enumerate(frame.detections):
            if not reverse[i]:
                record = self._new_record(detection, confirmed=False)
                if self._advance(record, detection, 'added'):
                    event(record, 'added', None, detection.position, detection.evidence, detection)
                    record.confirmed = True
                    record.reset()
                    state(record, 'added', 'single_observation')
                else:
                    state(record, 'uncertain', 'pending_added')
        return {'timestamp_ns': frame.timestamp_ns, 'frame_id': self.frame_id, 'states': states, 'events': events}
