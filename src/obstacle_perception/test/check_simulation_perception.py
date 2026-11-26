#!/usr/bin/env python3
"""Read-only depth/cloud/obstacle sync check with camera metadata and publisher QoS.

Samples for at most 60 wall seconds. Never publishes motion or navigation goals.
"""
import argparse
import json
import math
from pathlib import Path
import time


TOPICS = {
    'cloud': '/camera/depth/points',
    'depth': '/camera/depth/image_raw',
    'info': '/camera/depth/camera_info',
    'obstacles': '/obstacle_perception/output/obstacles',
}


def message_metadata(kind, message):
    stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
    record = {'frame': message.header.frame_id, 'stamp': stamp}
    if kind == 'obstacles':
        record['centroids'] = [[o.centroid.x, o.centroid.y, o.centroid.z]
                               for o in message.obstacles]
    else:
        record.update(width=message.width, height=message.height)
        if kind == 'depth':
            record.update(encoding=message.encoding, step=message.step,
                          is_bigendian=message.is_bigendian, data_bytes=len(message.data),
                          expected_data_bytes=message.step * message.height)
        elif kind == 'info':
            record.update(K=list(message.k), D=list(message.d), P=list(message.p),
                          distortion_model=message.distortion_model)
    return record


def publisher_metadata(node, errors):
    """Graph discovery is optional diagnostic data, not proof of message delivery."""
    discovered = {}
    for topic in TOPICS.values():
        try:
            endpoints = node.get_publishers_info_by_topic(topic)
            discovered[topic] = [
                {'node_name': endpoint.node_name, 'node_namespace': endpoint.node_namespace,
                 'qos': {'reliability': getattr(endpoint.qos_profile.reliability, 'name',
                                                str(endpoint.qos_profile.reliability)),
                         'durability': getattr(endpoint.qos_profile.durability, 'name',
                                               str(endpoint.qos_profile.durability)),
                         'depth': endpoint.qos_profile.depth}}
                for endpoint in endpoints]
        except Exception as error:
            discovered[topic] = None
            errors[topic + '.publishers_qos'] = type(error).__name__ + ': ' + str(error)
    return discovered


def check(duration):
    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2, Image, CameraInfo
    from obstacle_perception_interfaces.msg import ObstacleArray
    from tf2_ros import Buffer, TransformListener, TransformException

    rclpy.init(args=[])
    node = listener = None
    try:
        node = rclpy.create_node('navsense_check_depth',
                                parameter_overrides=[Parameter('use_sim_time', value=True)])
        buffer = Buffer(node=node)
        listener = TransformListener(buffer, node)
        records = {}
        counts, examples, diagnostic_errors = {}, {}, {}
        matched, transformed, nonempty = set(), set(), set()

        def receive(kind, msg):
            counts[kind] = counts.get(kind, 0) + 1
            stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            records.setdefault(stamp, {})[kind] = msg
            for old in sorted(records)[:-30]:
                del records[old]
            if kind == 'obstacles' and msg.obstacles:
                nonempty.add(stamp)
            examples[kind] = message_metadata(kind, msg)

        for kind, cls in (('cloud', PointCloud2), ('depth', Image),
                          ('info', CameraInfo), ('obstacles', ObstacleArray)):
            node.create_subscription(cls, TOPICS[kind],
                                     lambda msg, kind=kind: receive(kind, msg),
                                     qos_profile_sensor_data)
        started = time.monotonic()
        deadline = started + duration
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=min(0.05, max(0.0, deadline - time.monotonic())))
            for stamp, capture in records.items():
                if set(capture) != {'cloud', 'depth', 'info', 'obstacles'}:
                    continue
                matched.add(stamp)
                try:
                    buffer.lookup_transform('map', 'base_link', Time(nanoseconds=stamp))
                    transformed.add(stamp)
                except TransformException:
                    pass
            if len(matched & transformed & nonempty) >= 5:
                break
        elapsed = time.monotonic() - started
        return {'ok': len(matched & transformed & nonempty) >= 5,
                'counts': counts, 'matched_stamps': len(matched),
                'map_transforms': len(transformed), 'nonempty_stamps': len(nonempty),
                'sampling_wall_s': elapsed, 'requested_duration_s': duration,
                'examples': examples, 'publishers': publisher_metadata(node, diagnostic_errors),
                'diagnostic_errors': diagnostic_errors}
    finally:
        if listener is not None:
            listener.unregister()
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


def duration_seconds(value):
    duration = float(value)
    if not math.isfinite(duration) or not 0 < duration <= 60:
        raise argparse.ArgumentTypeError('duration must be finite, greater than 0 and at most 60 seconds')
    return duration


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=duration_seconds, default=60.0,
                        help='Maximum wall-clock sampling seconds (0 < duration <= 60).')
    parser.add_argument('--output', type=Path,
                        help='Also save JSON to a new file; existing files are never overwritten.')
    args = parser.parse_args(argv)
    try:
        if args.output is not None and args.output.exists():
            raise FileExistsError('output already exists: ' + str(args.output))
        report = check(args.duration)
        encoded = json.dumps(report, ensure_ascii=False, allow_nan=False)
        if args.output is not None:
            with args.output.open('x', encoding='utf-8') as stream:
                stream.write(encoded + '\n')
        print(encoded, flush=True)
        return 0 if report['ok'] else 1
    except KeyboardInterrupt:
        return 130
    except Exception as error:
        print(json.dumps({'error': type(error).__name__, 'detail': str(error)},
                         ensure_ascii=False), flush=True)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
