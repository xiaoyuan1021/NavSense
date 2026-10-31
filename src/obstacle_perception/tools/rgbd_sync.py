"""Bounded timestamp join before RGB-D projection; no interpolation or inference.

Call push from producers and pop from one consumer. Every packet carries capture
time in one session clock, not inference completion time. Poses describe the
reference-to-optical-camera transform. The caller must provide aligned depth.
"""
from collections import deque
from copy import deepcopy
from threading import Lock
from types import MappingProxyType


STREAMS = ('detections', 'depth', 'pose')
CONTEXT = ('session_id', 'camera_id', 'calibration_id', 'reference_frame')
FIELDS = {
    'detections': ('image_width', 'image_height', 'model_version',
                   'detections_valid', 'detections_2d'),
    'depth': ('width', 'height', 'fx', 'fy', 'cx', 'cy', 'depth_m', 'evidence'),
    'pose': ('reference_to_camera', 'localization_ok'),
}


class RGBDSynchronizer:
    def __init__(self, *, session_id, camera_id, calibration_id, reference_frame,
                 capacity=5, max_age_ns=500_000_000, max_span_ns=50_000_000):
        self.context = MappingProxyType(dict(session_id=session_id, camera_id=camera_id,
                            calibration_id=calibration_id, reference_frame=reference_frame))
        if any(not isinstance(v, str) or not v.strip() for v in self.context.values()):
            raise ValueError('synchronizer context must contain nonempty strings')
        if any(type(v) is not int or v <= 0 for v in (capacity, max_age_ns)):
            raise ValueError('capacity and maximum age must be positive integers')
        if type(max_span_ns) is not int or not 0 <= max_span_ns <= max_age_ns:
            raise ValueError('time span must be nonnegative and no larger than maximum age')
        self.capacity, self.max_age_ns, self.max_span_ns = capacity, max_age_ns, max_span_ns
        self._queues = {s: deque() for s in STREAMS}
        self._watermarks = {s: -1 for s in STREAMS}
        self._counts = {s: dict(accepted=0, stale=0, out_of_order=0, overflow=0,
                               superseded=0, consumed=0) for s in STREAMS}
        self._lock = Lock()
        self._last_pop = -1
        self._emitted = 0

    def push(self, stream, packet, received_ns):
        if stream not in STREAMS or not isinstance(packet, dict):
            raise ValueError('expected a known stream and packet dictionary')
        if any(packet.get(k) != v for k, v in self.context.items()):
            raise ValueError('camera, calibration, reference frame or session mismatch')
        stamp = packet.get('timestamp_ns')
        if (type(stamp) is not int or stamp < 0 or type(received_ns) is not int
                or received_ns < stamp):
            raise ValueError('expected nonnegative capture time no later than receipt')
        if any(k not in packet for k in FIELDS[stream]):
            raise ValueError('packet is missing required stream fields')
        # Detach arrays/dicts from producer-owned memory before publication.
        sample = deepcopy({k: packet[k] for k in ('timestamp_ns',) + FIELDS[stream]})
        with self._lock:
            counts = self._counts[stream]
            if stamp <= self._watermarks[stream]:
                counts['out_of_order'] += 1
                return False
            if received_ns - stamp > self.max_age_ns:
                counts['stale'] += 1
                return False
            queue = self._queues[stream]
            if len(queue) == self.capacity:
                queue.popleft()
                counts['overflow'] += 1
            queue.append(sample)
            self._watermarks[stream] = stamp
            counts['accepted'] += 1
            return True

    def pop(self, now_ns):
        """Emit the oldest currently matchable detection anchor, or None.

        Choose the smallest span among currently queued depth/pose pairs, breaking
        ties by depth then pose time. This is an online greedy join, not a globally
        optimal matcher. Packets are consumed once; missing inputs emit no frame.
        """
        with self._lock:
            if type(now_ns) is not int or now_ns < 0 or now_ns < self._last_pop:
                raise ValueError('consumer time must be monotonic nonnegative nanoseconds')
            self._last_pop = now_ns
            for stream, queue in self._queues.items():
                while queue and now_ns - queue[0]['timestamp_ns'] > self.max_age_ns:
                    queue.popleft()
                    self._counts[stream]['stale'] += 1
            choice = None
            for anchor in self._queues['detections']:
                if anchor['timestamp_ns'] > now_ns:
                    break
                candidates = []
                for depth in self._queues['depth']:
                    for pose in self._queues['pose']:
                        times = (anchor['timestamp_ns'], depth['timestamp_ns'], pose['timestamp_ns'])
                        span = max(times) - min(times)
                        if max(times) <= now_ns and span <= self.max_span_ns:
                            candidates.append((span, times[1], times[2], depth, pose))
                if candidates:
                    span, _, _, depth, pose = min(candidates, key=lambda c: c[:3])
                    choice = anchor, depth, pose
                    break
            if choice is None:
                return None
            for stream, sample in zip(STREAMS, choice):
                queue = self._queues[stream]
                while queue[0] is not sample:
                    queue.popleft()
                    self._counts[stream]['superseded'] += 1
                queue.popleft()
                self._counts[stream]['consumed'] += 1
            self._emitted += 1
            anchor, depth, pose = choice
            depth_view = dict(depth, reference_frame=self.context['reference_frame'],
                              reference_to_camera=pose['reference_to_camera'])
            return dict(anchor, frame_id=self.context['reference_frame'],
                        localization_ok=pose['localization_ok'], depth_view=depth_view,
                        synchronization=dict(self.context, span_ns=span,
                            pose_timestamp_ns=pose['timestamp_ns'],
                            depth_timestamp_ns=depth['timestamp_ns'],
                            detection_timestamp_ns=anchor['timestamp_ns']))

    def stats(self):
        with self._lock:
            return dict(emitted=self._emitted, capacity_per_stream=self.capacity,
                        max_age_ns=self.max_age_ns, max_span_ns=self.max_span_ns,
                        streams={s: dict(c, queued=len(self._queues[s]))
                                 for s, c in self._counts.items()})
