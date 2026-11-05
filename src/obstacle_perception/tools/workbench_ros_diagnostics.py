"""Bounded, session-scoped ROS observations for the mapping workbench."""
import math
import re
import time


_MAX_WARNINGS = 32
_LEVEL_NAMES = {30: 'warning', 40: 'error', 50: 'fatal'}
# TF message-filter warnings often differ only in the time of the dropped scan.
_LOG_TIME = re.compile(r'\b(time(?:stamp)?|stamp)(\s*[:=]?\s+)[+-]?\d+(?:\.\d+)?', re.IGNORECASE)


def _stamp_ns(stamp):
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def _text(value, limit):
    return ' '.join(str(value)[:limit].split())


def _empty_sample(*, odometry):
    sample = dict(count=0, invalid=0, duplicates=0, out_of_order=0, stamp_ns=None,
                  received_s=None, frame_id='', x=None, y=None, yaw=None)
    if odometry:
        sample.update(child_frame_id='', linear_x=None, angular_z=None)
    return sample


class WorkbenchRosDiagnostics:
    """Call from the thread spinning the workbench node; all ages use monotonic wall time."""

    def __init__(self, node, *, clock=time.monotonic):
        self._node = node
        self._clock = clock
        self._subscriptions = []
        self._session = None
        self._reset()

    def _reset(self):
        self._started = None
        self._end = None
        self._odom = _empty_sample(odometry=True)
        self._slam_pose = _empty_sample(odometry=False)
        self._warnings = {}
        self._first_by_severity = {}
        self._received = self._evicted = 0
        self._next_drain_s = 0.0

    def start_session(self):
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from nav_msgs.msg import Odometry
        from rcl_interfaces.msg import Log
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

        self.end_session()
        self._reset()
        self._started = self._clock()
        self._session = session = object()
        # Volatile subscriptions exclude retained history from an earlier simulator.
        def subscribe(message_type, topic, callback, depth):
            def receive(message):
                if self._session is session:
                    callback(message, self._clock() - self._started)

            qos = QoSProfile(depth=depth, reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE)
            self._subscriptions.append(self._node.create_subscription(message_type, topic, receive, qos))

        try:
            subscribe(Odometry, '/odom', self._receive_odom, 1)
            subscribe(PoseWithCovarianceStamped, '/pose', self._receive_slam_pose, 4)
            subscribe(Log, '/rosout', self._receive_log, 24)
        except Exception:
            self.end_session()
            raise

    def end_session(self):
        """Release the readers and retain the final measurements until the next start."""
        if self._session is not None:
            self._end = self._clock()
            self._session = None
        for subscription in self._subscriptions:
            self._node.destroy_subscription(subscription)
        self._subscriptions.clear()

    def _receive_odom(self, message, elapsed):
        sample = self._odom
        twist = message.twist.twist
        if not (math.isfinite(twist.linear.x) and math.isfinite(twist.angular.z)):
            sample['invalid'] += 1
            return
        if self._update_pose(sample, message, elapsed):
            sample.update(linear_x=twist.linear.x, angular_z=twist.angular.z,
                          child_frame_id=_text(message.child_frame_id, 128))

    def _receive_slam_pose(self, message, elapsed):
        self._update_pose(self._slam_pose, message, elapsed)

    @staticmethod
    def _update_pose(sample, message, elapsed):
        stamp = _stamp_ns(message.header.stamp)
        position = message.pose.pose.position
        q = message.pose.pose.orientation
        norm = math.hypot(q.x, q.y, q.z, q.w)
        if not (math.isfinite(position.x) and math.isfinite(position.y)
                and math.isfinite(norm) and norm >= 1e-8):
            sample['invalid'] += 1
            return False
        last = sample['stamp_ns']
        if last is not None and stamp <= last:
            sample['duplicates' if stamp == last else 'out_of_order'] += 1
            return False
        x, y, z, w = q.x / norm, q.y / norm, q.z / norm, q.w / norm
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y*y + z*z))
        sample.update(count=sample['count'] + 1, stamp_ns=stamp, received_s=elapsed,
                      frame_id=_text(message.header.frame_id, 128), x=position.x, y=position.y, yaw=yaw)
        return True

    def _receive_log(self, message, elapsed):
        severity = int(message.level)
        if severity not in _LEVEL_NAMES:
            return
        self._received += 1
        source = _text(message.name, 120)
        first_text = _text(message.msg, 800)
        location = (_text(message.file, 200), _text(message.function, 120), int(message.line))
        key = (severity, source, location, _LOG_TIME.sub(r'\1\2<time>', first_text))
        entry = self._warnings.get(key)
        if entry is None:
            if len(self._warnings) >= _MAX_WARNINGS:
                # Give errors precedence over new warnings when publishers flood /rosout.
                candidates = (k for k in self._warnings if k != self._first_by_severity.get(k[0]))
                oldest = min(candidates, key=lambda k: (k[0], self._warnings[k]['last_s']))
                self._evicted += 1
                if severity in self._first_by_severity and severity < oldest[0]:
                    return
                del self._warnings[oldest]
            entry = dict(level=_LEVEL_NAMES[severity], source=source, message=first_text,
                         file=location[0], function=location[1], line=location[2],
                         first_s=elapsed, first_stamp_ns=_stamp_ns(message.stamp), count=0,
                         _sent=0, _sent_s=0.0)
            self._warnings[key] = entry
            self._first_by_severity.setdefault(severity, key)
        entry.update(last_s=elapsed, stamp_ns=_stamp_ns(message.stamp), count=entry['count'] + 1)

    def _elapsed(self):
        if self._started is None:
            return 0.0
        now = self._clock() if self._end is None else self._end
        return max(0.0, now - self._started)

    @staticmethod
    def _public(entry):
        return {key: value for key, value in entry.items() if not key.startswith('_')}

    def drain_events(self):
        """Return up to four new ROS warnings or repeat summaries for the operator log."""
        now = self._elapsed()
        if self._session is not None and now < self._next_drain_s:
            return []
        changed = [entry for entry in self._warnings.values() if entry['count'] > entry['_sent']
                   and (not entry['_sent'] or self._session is None or now - entry['_sent_s'] >= 5.0)]
        changed.sort(key=lambda entry: (entry['level'] == 'fatal', entry['level'] == 'error',
                                        not entry['_sent'], -entry['first_s']), reverse=True)
        batch = changed[:4]
        if batch:
            self._next_drain_s = now + 1.0
        for entry in batch:
            entry['_sent'], entry['_sent_s'] = entry['count'], now
        return [self._public(entry) for entry in batch]

    def snapshot(self):
        elapsed = self._elapsed()
        active = self._session is not None

        def sample(record):
            arrival = record['received_s']
            age = None if arrival is None else max(0.0, elapsed - arrival)
            return dict(record, age_s=age, fresh=active and age is not None and age < 3.0)

        recent = sorted(self._warnings.values(), key=lambda entry: entry['last_s'], reverse=True)
        return dict(active=active, elapsed_s=elapsed,
                    odom=sample(self._odom), slam_pose=sample(self._slam_pose),
                    rosout=dict(received=self._received, evicted=self._evicted,
                                warnings=[self._public(entry) for entry in recent]))
