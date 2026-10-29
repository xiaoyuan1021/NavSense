"""Thread-safe latest-frame buffer with explicit loss/latency accounting."""
from collections import deque
from threading import Lock

from change_detection import Frame


class ObservationBuffer:
    def __init__(self, capacity=5, max_age_ns=500_000_000):
        if any(type(v) is not int or v <= 0 for v in (capacity, max_age_ns)):
            raise ValueError('buffer limits must be positive integers')
        self.capacity, self.max_age_ns = capacity, max_age_ns
        self._frames = deque()
        self._lock = Lock()
        self._last_stamp = -1
        self._counts = dict(accepted=0, overflow=0, superseded=0, stale=0, out_of_order=0, consumed=0)
        self._last_latency_ns = None
        self._max_latency_ns = 0

    def push(self, frame, received_ns):
        if not isinstance(frame, Frame) or type(received_ns) is not int or received_ns < frame.timestamp_ns:
            raise ValueError('expected Frame and nonfuture capture timestamp')
        with self._lock:
            if frame.timestamp_ns <= self._last_stamp:
                self._counts['out_of_order'] += 1
                return False
            if received_ns-frame.timestamp_ns > self.max_age_ns:
                self._counts['stale'] += 1
                return False
            if len(self._frames) == self.capacity:
                self._frames.popleft()
                self._counts['overflow'] += 1
            self._frames.append(frame)
            self._last_stamp = frame.timestamp_ns
            self._counts['accepted'] += 1
            return True

    def pop_latest(self, now_ns):
        if type(now_ns) is not int or now_ns < 0:
            raise ValueError('now_ns must be nonnegative integer')
        with self._lock:
            # A producer may enqueue a frame just after the worker samples its
            # clock. Leave that frame for the next iteration instead of aging it.
            ready = []
            while self._frames and self._frames[0].timestamp_ns <= now_ns:
                frame = self._frames.popleft()
                if now_ns-frame.timestamp_ns > self.max_age_ns:
                    self._counts['stale'] += 1
                else:
                    ready.append(frame)
            if not ready:
                return None
            self._counts['superseded'] += len(ready)-1
            frame = ready[-1]
            self._counts['consumed'] += 1
            self._last_latency_ns = now_ns-frame.timestamp_ns
            self._max_latency_ns = max(self._max_latency_ns, self._last_latency_ns)
            return frame

    def stats(self):
        with self._lock:
            return dict(self._counts, queued=len(self._frames), capacity=self.capacity,
                        last_latency_ns=self._last_latency_ns, max_latency_ns=self._max_latency_ns)
