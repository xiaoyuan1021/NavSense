"""Timestamp-preserving adapter from ROS geometry/depth to mission observations.

ROSObservationSource shares its caller's node and executor; call poll with ROS
nanoseconds from that same owner thread. on_frame(frame, received_ns) runs there.
targets_provider returns the detector's current VisibilityTarget snapshots.
No ROS modules are imported until constructing ROSObservationSource.
"""
from collections import deque
from dataclasses import dataclass
import math
from numbers import Real
import struct
import time

from change_detection import Detection, Frame, VisibilityEvidence
from depth_visibility import DepthView, VisibilityConfig


def _finite(value):
    # rclpy fixed-size numeric arrays expose NumPy scalar elements in Humble.
    # Accept real numeric scalars, never booleans, strings or complex values.
    if isinstance(value, bool) or not isinstance(value, Real):
        return False
    try:
        return math.isfinite(value)
    except (OverflowError, TypeError, ValueError):
        return False


def _time(value):
    if type(value) is not int or value < 0:
        raise ValueError('time must be nonnegative integer nanoseconds')
    return value


def message_stamp(message):
    stamp = message.header.stamp
    if type(stamp.sec) is not int or type(stamp.nanosec) is not int or not 0 <= stamp.nanosec < 1_000_000_000:
        raise ValueError('invalid ROS header stamp')
    return _time(stamp.sec * 1_000_000_000 + stamp.nanosec)


@dataclass(frozen=True)
class RigidTransform:
    rotation: tuple
    translation: tuple

    def __post_init__(self):
        r, t = self.rotation, self.translation
        if len(r) != 3 or any(len(row) != 3 for row in r) or len(t) != 3:
            raise ValueError('rigid transform requires a 3x3 rotation and 3-vector')
        if not all(_finite(v) for row in r for v in row) or not all(_finite(v) for v in t):
            raise ValueError('transform must be finite')
        r, t = tuple(tuple(float(v) for v in row) for row in r), tuple(float(v) for v in t)
        if any(abs(sum(r[i][k] * r[j][k] for k in range(3)) - int(i == j)) > 1e-6
               for i in range(3) for j in range(3)):
            raise ValueError('rotation must be orthonormal')
        determinant = (r[0][0]*(r[1][1]*r[2][2]-r[1][2]*r[2][1])
                       - r[0][1]*(r[1][0]*r[2][2]-r[1][2]*r[2][0])
                       + r[0][2]*(r[1][0]*r[2][1]-r[1][1]*r[2][0]))
        if abs(determinant - 1) > 1e-6:
            raise ValueError('rotation must preserve handedness')
        object.__setattr__(self, 'rotation', tuple(tuple(row) for row in r))
        object.__setattr__(self, 'translation', tuple(t))

    def apply(self, point):
        if len(point) != 3 or not all(_finite(v) for v in point):
            raise ValueError('point must contain three finite coordinates')
        point = tuple(float(value) for value in point)
        return tuple(sum(row[k] * point[k] for k in range(3)) + offset
                     for row, offset in zip(self.rotation, self.translation))


def transform_from_message(message):
    """Convert a tf2 target<-source TransformStamped without changing direction."""
    transform = message.transform
    q, t = transform.rotation, transform.translation
    values = (q.x, q.y, q.z, q.w, t.x, t.y, t.z)
    if not all(_finite(v) for v in values):
        raise ValueError('TF contains nonfinite values')
    norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
    if abs(norm - 1) > 1e-3:
        raise ValueError('TF quaternion is not normalized')
    x, y, z, w = (v / norm for v in (q.x, q.y, q.z, q.w))
    return RigidTransform(((1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)),
                           (2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)),
                           (2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y))),
                          (t.x, t.y, t.z))


def _image_layout(image, max_pixels):
    if any(type(v) is not int or v <= 0 for v in (image.width, image.height, image.step)):
        raise ValueError('image dimensions and step must be positive integers')
    if image.width * image.height > max_pixels:
        raise ValueError('depth image exceeds configured pixel budget')
    if image.encoding not in ('32FC1', '16UC1'):
        raise ValueError('only 32FC1 metres and 16UC1 millimetres are supported')
    if image.is_bigendian not in (0, 1):
        raise ValueError('invalid image endianness')
    size, code, scale = (4, 'f', 1.0) if image.encoding == '32FC1' else (2, 'H', 0.001)
    if image.step < image.width * size:
        raise ValueError('image step is shorter than a row')
    try:
        raw = memoryview(image.data).cast('B')
    except TypeError:
        raw = memoryview(bytes(image.data))
    if len(raw) != image.step * image.height:
        raise ValueError('depth data length does not match step times height')
    return raw, ('>' if image.is_bigendian else '<') + str(image.width) + code, scale


def decode_depth_image(image, max_pixels=1_000_000):
    """Decode row padding and byte order; invalid optical Z becomes None."""
    raw, fmt, scale = _image_layout(image, max_pixels)
    return [[float(value) * scale if math.isfinite(value) and value > 0 else None
             for value in struct.unpack_from(fmt, raw, row * image.step)]
            for row in range(image.height)]


def camera_intrinsics(info, image):
    """Require unbinned, undistorted depth pixels in this camera's optical frame."""
    if info.header.frame_id != image.header.frame_id or (info.width, info.height) != (image.width, image.height):
        raise ValueError('depth and CameraInfo frame/dimensions differ')
    if getattr(info, 'binning_x', 0) not in (0, 1) or getattr(info, 'binning_y', 0) not in (0, 1):
        raise ValueError('binned CameraInfo needs explicit calibration adjustment')
    roi = getattr(info, 'roi', None)
    if roi is not None and (roi.x_offset or roi.y_offset or
                           roi.width not in (0, info.width) or roi.height not in (0, info.height)):
        raise ValueError('cropped CameraInfo is unsupported')
    if any(not _finite(v) or abs(v) > 1e-9 for v in getattr(info, 'd', ())):
        raise ValueError('distorted depth must be rectified before use')
    k = info.k
    if len(k) != 9 or not all(_finite(v) for v in k) or k[0] <= 0 or k[4] <= 0:
        raise ValueError('invalid camera intrinsics')
    if any(abs(k[index] - expected) > 1e-9 for index, expected in ((1, 0), (3, 0), (6, 0), (7, 0), (8, 1))):
        raise ValueError('unsupported camera intrinsic matrix')
    # DepthView deliberately consumes plain Python numeric data, independent
    # of ROS/NumPy storage details. Normalize only after strict validation.
    return dict(width=image.width, height=image.height,
                fx=float(k[0]), fy=float(k[4]), cx=float(k[2]), cy=float(k[5]))


class ObservationProcessor:
    """ROS-independent bounded queue; lookup(target, source, stamp) never waits.

    lookup returns RigidTransform or raises while TF is unavailable. A clock
    reversal clears and locks the source; cancel the old mission and create a
    new source/session. poll emits at most one frame to bound owner-thread work.
    """
    STREAMS = ('obstacles', 'depth', 'camera_info', 'localization')

    def __init__(self, lookup, on_frame, targets_provider, *,
                 obstacle_topic='/obstacle_perception/output/obstacles',
                 depth_topic='/camera/depth/image_raw', reference_frame='map',
                 obstacle_frame='base_link', optical_frame='camera_depth_optical_frame',
                 capacity=5, max_age_ns=500_000_000, max_sync_ns=50_000_000,
                 depth_wait_ns=100_000_000, localization_max_age_ns=10_000_000_000,
                 max_position_variance=0.25, max_yaw_variance=0.25, max_pixels=1_000_000):
        if any(not callable(v) for v in (lookup, on_frame, targets_provider)):
            raise ValueError('lookup and producer/consumer callbacks must be callable')
        if type(capacity) is not int or not 1 <= capacity <= 5:
            raise ValueError('capacity must be between one and five')
        if any(type(v) is not int or v <= 0 for v in (max_age_ns, localization_max_age_ns, max_pixels)):
            raise ValueError('age and pixel limits must be positive integers')
        if max_age_ns > 500_000_000:
            raise ValueError('pending sensor frames may be held for at most 0.5 seconds')
        if any(type(v) is not int or not 0 <= v < max_age_ns for v in (max_sync_ns, depth_wait_ns)):
            raise ValueError('sync span and wait must be nonnegative and smaller than maximum age')
        if not all(_finite(v) and v > 0 for v in (max_position_variance, max_yaw_variance)):
            raise ValueError('covariance thresholds must be finite and positive')
        if any(not isinstance(v, str) or not v.strip() for v in
               (obstacle_topic, depth_topic, reference_frame, obstacle_frame, optical_frame)):
            raise ValueError('topics and frame IDs must be nonempty')
        self.lookup, self.on_frame, self.targets_provider = lookup, on_frame, targets_provider
        self.obstacle_topic, self.depth_topic = obstacle_topic, depth_topic
        self.reference_frame, self.obstacle_frame, self.optical_frame = reference_frame, obstacle_frame, optical_frame
        self.capacity, self.max_age_ns, self.max_sync_ns = capacity, max_age_ns, max_sync_ns
        self.depth_wait_ns, self.localization_max_age_ns = depth_wait_ns, localization_max_age_ns
        self.max_position_variance, self.max_yaw_variance, self.max_pixels = max_position_variance, max_yaw_variance, max_pixels
        self.queues = {key: deque() for key in self.STREAMS}
        self.watermarks = {key: -1 for key in self.STREAMS}
        self.counts = {key: dict(accepted=0, duplicate=0, out_of_order=0, stale=0,
                                 future=0, invalid=0, overflow=0, consumed=0) for key in self.STREAMS}
        self.now_ns = None
        self.clock_reset = False
        self.closed = False
        self.emitted = self.tf_waits = self.depth_unavailable = self.localization_invalid = 0
        self.localization_waits = 0
        self.last_frame_ns = self.last_latency_ns = None
        self.last_error = self.last_depth_reason = self.last_localization_reason = ''
        self._localization_rejected_ns = -1

    def _clock(self, now_ns):
        _time(now_ns)
        if self.now_ns is not None and now_ns < self.now_ns:
            self.clock_reset = True
            for queue in self.queues.values():
                queue.clear()
        self.now_ns = now_ns
        return not self.clock_reset and not self.closed

    def push(self, stream, message, received_ns):
        if stream not in self.queues:
            raise ValueError('unknown observation stream')
        if not self._clock(received_ns):
            return False
        count = self.counts[stream]
        try:
            stamp = message_stamp(message)
            if stamp == 0:
                raise ValueError('zero acquisition stamp cannot request an exact TF sample')
            expected_frame = (self.obstacle_frame if stream == 'obstacles' else
                              self.reference_frame if stream == 'localization' else self.optical_frame)
            if message.header.frame_id != expected_frame:
                raise ValueError('unexpected ' + stream + ' frame: ' + message.header.frame_id)
            if stream == 'depth':
                _image_layout(message, self.max_pixels)
        except (ValueError, TypeError, AttributeError, OverflowError) as error:
            count['invalid'] += 1
            self.last_error = str(error)[:240]
            if stream == 'localization':
                self._localization_rejected_ns = received_ns
            return False
        if stamp <= self.watermarks[stream]:
            count['duplicate' if stamp == self.watermarks[stream] else 'out_of_order'] += 1
            return False
        max_age = self.localization_max_age_ns if stream == 'localization' else self.max_age_ns
        if received_ns - stamp >= max_age:
            count['stale'] += 1
            return False
        # DDS can deliver a sensor sample just before its /clock update. Hold
        # near-future samples; poll never emits a future Frame to MissionRuntime.
        if stamp - received_ns > self.max_age_ns:
            count['future'] += 1
            return False
        queue = self.queues[stream]
        if len(queue) >= self.capacity:
            queue.popleft()
            count['overflow'] += 1
        queue.append((stamp, received_ns, message))
        self.watermarks[stream] = stamp
        count['accepted'] += 1
        return True

    def _prune(self, now_ns):
        for stream, queue in self.queues.items():
            age = self.localization_max_age_ns if stream == 'localization' else self.max_age_ns
            while queue and now_ns - queue[0][0] >= age:
                queue.popleft()
                self.counts[stream]['stale'] += 1

    def _localized(self, stamp):
        eligible = [entry for entry in self.queues['localization'] if entry[0] <= stamp]
        if not eligible:
            return False, 'missing_amcl_covariance'
        pose_stamp, received, message = eligible[-1]
        if received <= self._localization_rejected_ns:
            return False, 'invalid_recent_amcl_message'
        if stamp - pose_stamp >= self.localization_max_age_ns:
            return False, 'stale_amcl_covariance'
        covariance = message.pose.covariance
        if len(covariance) != 36 or not all(_finite(v) for v in covariance):
            return False, 'invalid_amcl_covariance'
        covariance = tuple(float(value) for value in covariance)
        if any(covariance[i*6+i] < 0 for i in range(6)):
            return False, 'invalid_amcl_covariance'
        xx, yy, xy, yx, angular = (covariance[i] for i in (0, 7, 1, 6, 35))
        if abs(xy-yx) > 1e-6 or xx*yy-xy*xy < -1e-9:
            return False, 'invalid_amcl_covariance'
        largest_xy = (xx + yy + math.sqrt((xx-yy)**2 + 4*xy*xy)) / 2
        if largest_xy > self.max_position_variance or angular > self.max_yaw_variance:
            return False, 'amcl_covariance_above_threshold'
        return True, 'fresh_amcl_covariance'

    def _depth_pair(self, stamp, now_ns):
        candidates = []
        for depth in self.queues['depth']:
            for info in self.queues['camera_info']:
                times = (stamp, depth[0], info[0])
                if max(times) <= now_ns and max(times)-min(times) <= self.max_sync_ns:
                    candidates.append((max(times)-min(times), abs(depth[0]-stamp), depth[0], info[0], depth, info))
        if not candidates:
            return None
        best = min(candidates, key=lambda item: item[:4])
        return best[-2], best[-1]

    def _visibility(self, stamp, pair, targets, camera_transform):
        if pair is None:
            raise ValueError('no_synchronized_depth_and_camera_info')
        depth_entry, info_entry = pair
        depth_stamp, _, image = depth_entry
        info = info_entry[2]
        intrinsics = camera_intrinsics(info, image)
        if not isinstance(camera_transform, RigidTransform):
            raise ValueError('lookup must return RigidTransform')
        evidence = f'ros:{self.depth_topic}@{depth_stamp}'
        view = DepthView(dict(intrinsics, reference_frame=self.reference_frame,
                              timestamp_ns=depth_stamp, evidence=evidence,
                              reference_to_camera=dict(rotation=camera_transform.rotation,
                                                       translation=camera_transform.translation),
                              depth_m=decode_depth_image(image, self.max_pixels)),
                         self.reference_frame, VisibilityConfig(max_time_offset_ns=self.max_sync_ns))
        return {target.object_id: VisibilityEvidence(view.classify(target.position, stamp)['status'],
                                                     self.depth_topic, depth_stamp, evidence)
                for target in targets}

    def poll(self, now_ns, *, defer_missing_localization=False):
        if not self._clock(now_ns):
            return False
        self._prune(now_ns)
        pending = self.queues['obstacles']
        if not pending or pending[0][0] > now_ns:
            return False
        stamp, received, message = pending[0]
        try:
            transform = self.lookup(self.reference_frame, message.header.frame_id, stamp)
            if not isinstance(transform, RigidTransform):
                raise ValueError('lookup must return RigidTransform')
        except Exception as error:
            self.tf_waits += 1
            self.last_error = 'map TF: ' + str(error)[:220]
            return False
        try:
            localized, reason = self._localized(stamp)
        except (ValueError, TypeError, AttributeError, OverflowError):
            localized, reason = False, 'invalid_amcl_covariance'
        self.last_localization_reason = reason
        if defer_missing_localization and reason in {'missing_amcl_covariance', 'stale_amcl_covariance'}:
            # A stationary refresh can deliver covariance slightly later. Keep
            # the original frame only until its normal 0.5s expiry; a newer
            # AMCL pose must never be retroactively assigned to an older frame.
            self.localization_waits += 1
            return False
        pair = self._depth_pair(stamp, now_ns)
        if pair is None and now_ns - received < self.depth_wait_ns:
            return False
        camera_transform = None
        if pair is not None:
            try:
                camera_transform = self.lookup(self.optical_frame, self.reference_frame, pair[0][0])
                if not isinstance(camera_transform, RigidTransform):
                    raise ValueError('lookup must return RigidTransform')
            except Exception as error:
                self.tf_waits += 1
                self.last_error = 'optical TF: ' + str(error)[:210]
                return False
        targets = tuple(self.targets_provider())
        try:
            visibility = self._visibility(stamp, pair, targets, camera_transform)
            self.last_depth_reason = 'synchronized_depth'
        except Exception as error:
            self.depth_unavailable += 1
            self.last_depth_reason = str(error)[:240]
            visibility = {target.object_id: VisibilityEvidence(
                'unknown', 'depth_unavailable', stamp, f'no-usable-depth:{stamp}') for target in targets}
        valid = True
        try:
            detections = tuple(Detection(
                'geometry_obstacle', transform.apply((o.centroid.x, o.centroid.y, o.centroid.z)),
                f'ros:{self.obstacle_topic}@{stamp}:cluster-{index}', o.confidence, 'pcl-cluster-v1')
                for index, o in enumerate(message.obstacles))
        except (ValueError, TypeError, AttributeError, OverflowError) as error:
            detections, valid = (), False
            self.counts['obstacles']['invalid'] += 1
            self.last_error = 'invalid obstacle geometry: ' + str(error)[:200]
        if not localized:
            self.localization_invalid += 1
        frame = Frame(stamp, self.reference_frame, localized, detections, visibility, valid)
        pending.popleft()
        self.counts['obstacles']['consumed'] += 1
        self.emitted += 1
        self.last_frame_ns, self.last_latency_ns = stamp, now_ns - stamp
        self.on_frame(frame, now_ns)
        return True

    def stats(self):
        return dict(emitted=self.emitted, tf_waits=self.tf_waits,
                    depth_unavailable=self.depth_unavailable, localization_invalid=self.localization_invalid,
                    localization_waits=self.localization_waits,
                    last_frame_ns=self.last_frame_ns, last_latency_ns=self.last_latency_ns,
                    last_error=self.last_error, last_depth_reason=self.last_depth_reason,
                    last_localization_reason=self.last_localization_reason,
                    clock_reset=self.clock_reset, closed=self.closed,
                    capacity_per_stream=self.capacity,
                    streams={key: dict(count, queued=len(self.queues[key])) for key, count in self.counts.items()})

    def covariance_refresh_needed(self, now_ns):
        """A service ACK never substitutes for a newly received AMCL sample."""
        _time(now_ns)
        if self.closed or self.clock_reset:
            return False
        try:
            _, reason = self._localized(now_ns)
        except (ValueError, TypeError, AttributeError, OverflowError):
            return False
        return reason in {'missing_amcl_covariance', 'stale_amcl_covariance'}

    def close(self):
        self.closed = True
        for queue in self.queues.values():
            queue.clear()


class NomotionUpdater:
    """Bounded asynchronous Empty service requests, paced by wall time.

    Refresh asks AMCL to process its next real scan while stationary. It never
    sets a pose, changes covariance or marks an observation as localized.
    """

    def __init__(self, client, request_factory, *, interval_s=2.0, timeout_s=3.0,
                 wall_clock=time.monotonic):
        if not _finite(interval_s) or interval_s < 2 or not _finite(timeout_s) or timeout_s <= 0:
            raise ValueError('nomotion requests need interval >= 2 seconds and positive timeout')
        self.client, self.request_factory, self.wall_clock = client, request_factory, wall_clock
        self.interval_s, self.timeout_s = interval_s, timeout_s
        self.future = self.sent_at = None
        self.next_attempt = 0.0
        self.closed = False
        self.requests = self.succeeded = self.failures = self.timeouts = self.service_unavailable = 0
        self.last_error = ''

    def _release(self, cancel=False):
        future, self.future = self.future, None
        if future is not None and cancel:
            try:
                future.cancel()
                remove_pending = getattr(self.client, 'remove_pending_request', None)
                if callable(remove_pending):
                    remove_pending(future)
            except Exception as error:
                self.last_error = 'pending cleanup: ' + str(error)[:180]

    def poll(self, needed):
        if self.closed:
            return
        now = self.wall_clock()
        if self.future is not None:
            if self.future.done():
                try:
                    self.future.result()
                    self.succeeded += 1
                except Exception as error:
                    self.failures += 1
                    self.last_error = str(error)[:240]
                self._release()
                # Give the next scan and covariance message time to arrive.
                self.next_attempt = max(self.next_attempt, now + self.interval_s)
            elif now - self.sent_at >= self.timeout_s:
                self.failures += 1
                self.timeouts += 1
                self.last_error = 'request_nomotion_update response timeout'
                self._release(cancel=True)
                self.next_attempt = max(self.next_attempt, now + self.interval_s)
            else:
                return
        if not needed or now < self.next_attempt:
            return
        self.next_attempt = now + self.interval_s
        try:
            if not self.client.service_is_ready():
                self.service_unavailable += 1
                return
            self.future = self.client.call_async(self.request_factory())
            self.sent_at = now
            self.requests += 1
        except Exception as error:
            self.failures += 1
            self.last_error = str(error)[:240]

    def stats(self):
        return dict(requests=self.requests, succeeded=self.succeeded, failures=self.failures,
                    timeouts=self.timeouts, service_unavailable=self.service_unavailable,
                    in_flight=self.future is not None, last_error=self.last_error,
                    interval_wall_s=self.interval_s, timeout_wall_s=self.timeout_s)

    def close(self):
        self.closed = True
        self._release(cancel=True)


class ROSObservationSource:
    """Caller owns node/TF/executor; optional stationary AMCL refresh uses a service."""

    def __init__(self, node, tf_buffer, on_frame, targets_provider, *,
                 obstacle_topic='/obstacle_perception/output/obstacles',
                 depth_topic='/camera/depth/image_raw', camera_info_topic='/camera/depth/camera_info',
                 localization_topic='/amcl_pose', enable_nomotion_updates=True,
                 nomotion_service='/request_nomotion_update', nomotion_interval_s=2.0,
                 nomotion_timeout_s=3.0, **options):
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from obstacle_perception_interfaces.msg import ObstacleArray
        from sensor_msgs.msg import Image, CameraInfo
        from std_srvs.srv import Empty
        from rclpy.clock import ClockType
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from rclpy.time import Time

        self.node, self.subscriptions = node, []
        self.nomotion, self.nomotion_client = None, None

        def lookup(target, source, stamp):
            # Default zero timeout: do not block the shared Qt/ROS owner thread.
            result = tf_buffer.lookup_transform(target, source,
                                                Time(nanoseconds=stamp, clock_type=ClockType.ROS_TIME))
            return transform_from_message(result)

        self.processor = ObservationProcessor(lookup, on_frame, targets_provider,
                                               obstacle_topic=obstacle_topic, depth_topic=depth_topic, **options)
        sensor_qos = QoSProfile(depth=self.processor.capacity, reliability=ReliabilityPolicy.BEST_EFFORT)
        reliable_qos = QoSProfile(depth=self.processor.capacity, reliability=ReliabilityPolicy.RELIABLE)
        pose_qos = QoSProfile(depth=self.processor.capacity, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        try:
            if enable_nomotion_updates:
                self.nomotion_client = node.create_client(Empty, nomotion_service)
                self.nomotion = NomotionUpdater(self.nomotion_client, Empty.Request,
                                                interval_s=nomotion_interval_s, timeout_s=nomotion_timeout_s)
            for stream, kind, topic, qos in (
                    ('obstacles', ObstacleArray, obstacle_topic, reliable_qos),
                    ('depth', Image, depth_topic, sensor_qos),
                    ('camera_info', CameraInfo, camera_info_topic, sensor_qos),
                    ('localization', PoseWithCovarianceStamped, localization_topic, pose_qos)):
                self.subscriptions.append(node.create_subscription(
                    kind, topic, lambda message, stream=stream: self.processor.push(
                        stream, message, node.get_clock().now().nanoseconds), qos))
        except Exception:
            self.close()
            raise

    def poll(self, now_ns):
        emitted = self.processor.poll(now_ns, defer_missing_localization=self.nomotion is not None)
        if self.nomotion is not None:
            self.nomotion.poll(self.processor.covariance_refresh_needed(now_ns))
        return emitted

    def stats(self):
        return dict(self.processor.stats(), nomotion_update=(dict(enabled=True, **self.nomotion.stats())
                     if self.nomotion is not None else dict(enabled=False)))

    def close(self):
        self.processor.close()
        if self.nomotion is not None:
            self.nomotion.close()
        if self.nomotion_client is not None:
            self.node.destroy_client(self.nomotion_client)
            self.nomotion_client = None
        for subscription in self.subscriptions:
            self.node.destroy_subscription(subscription)
        self.subscriptions.clear()
