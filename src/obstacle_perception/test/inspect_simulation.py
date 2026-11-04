#!/usr/bin/env python3
"""Read-only Gazebo/Nav2 probe: direct DDS subscriptions, no CLI daemon.

Run in the sourced Ubuntu ROS environment. Samples for 10 wall-clock seconds
by default; never publishes motion, changes parameters, or waits for a service.
Zero messages are diagnostic data, not a failing test assertion.
"""
import argparse
import json
import os
import time
from collections import Counter


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def diagnostic_value(name, operation, errors):
    """An optional ROS API failure must not discard the sampled messages."""
    try:
        return operation()
    except Exception as error:
        errors[name] = type(error).__name__ + ': ' + str(error)
        return None


def inspect(duration):
    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.utilities import get_rmw_implementation_identifier
    from bond.msg import Status
    from geometry_msgs.msg import Twist
    from lifecycle_msgs.srv import GetState
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage

    environment = {key: os.environ.get(key) for key in
                   ('RMW_IMPLEMENTATION', 'ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY')}
    diagnostic_errors = {}
    rclpy.init(args=[])
    node = None
    try:
        node = rclpy.create_node(
            'navsense_inspect_' + str(os.getpid()),
            parameter_overrides=[Parameter('use_sim_time', value=True)])
        started = time.monotonic()
        deadline = started + duration
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        topics = {}
        subscriptions = {}
        bonds, bond_instances, tf_edges = Counter(), {}, {}
        clock_samples = []

        def receive(topic, message):
            now = time.monotonic()
            item = topics[topic]
            item['count'] += 1
            if item['first_received_wall_s'] is None:
                item['first_received_wall_s'] = now - started
            if item['last_received_wall_s'] is not None:
                item['max_receive_gap_wall_s'] = max(
                    item['max_receive_gap_wall_s'], now - started - item['last_received_wall_s'])
            item['last_received_wall_s'] = now - started
            if topic == '/clock':
                item['last_stamp_ns'] = stamp_ns(message.clock)
                sample = (now, item['last_stamp_ns'])
                if not clock_samples:
                    clock_samples.extend([sample, sample])
                else:
                    if sample[1] < clock_samples[-1][1]:
                        item['clock_reversals'] = item.get('clock_reversals', 0) + 1
                    clock_samples[-1] = sample
            elif topic == '/tf':
                if message.transforms:
                    item['last_stamp_ns'] = max(stamp_ns(t.header.stamp) for t in message.transforms)
                for transform in message.transforms:
                    edge = transform.header.frame_id + ' -> ' + transform.child_frame_id
                    if edge in tf_edges or len(tf_edges) < 32:
                        record = tf_edges.setdefault(edge, {'count': 0, 'last_stamp_ns': None})
                        record['count'] += 1
                        record['last_stamp_ns'] = stamp_ns(transform.header.stamp)
            else:
                if hasattr(message, 'header'):
                    item['last_stamp_ns'] = stamp_ns(message.header.stamp)
                if topic == '/bond':
                    key = (message.id, bool(message.active))
                    bonds[key] += 1
                    # Distinguish both ends of a bond without retaining messages.
                    instances = bond_instances.setdefault(message.id, {})
                    record = instances.setdefault(message.instance_id, {'count': 0, 'active': False})
                    record.update(count=record['count'] + 1, active=bool(message.active),
                                  last_stamp_ns=item['last_stamp_ns'],
                                  last_received_wall_s=now - started)

        for topic, message_type in (
                ('/clock', Clock), ('/odom', Odometry), ('/scan', LaserScan),
                ('/tf', TFMessage), ('/cmd_vel', Twist), ('/bond', Status)):
            topics[topic] = dict(count=0, first_received_wall_s=None,
                                 last_received_wall_s=None, last_stamp_ns=None,
                                 max_receive_gap_wall_s=0.0)
            subscriptions[topic] = node.create_subscription(
                message_type, topic, lambda message, topic=topic: receive(topic, message), qos)

        states = {}
        clients = {}
        futures = {}
        for name in ('amcl', 'controller_server', 'planner_server', 'bt_navigator'):
            try:
                clients[name] = node.create_client(GetState, '/' + name + '/get_state')
                states[name] = {'status': 'service_not_discovered'}
            except Exception as error:
                states[name] = {'status': 'client_error', 'error': str(error)}
        next_service_check = started
        while time.monotonic() < deadline:
            try:
                rclpy.spin_once(node, timeout_sec=min(0.05, max(0.0, deadline - time.monotonic())))
            except Exception as error:
                diagnostic_errors['sampling'] = type(error).__name__ + ': ' + str(error)
                break  # Preserve already collected samples if an executor fails.
            now = time.monotonic()
            if now < next_service_check:
                continue
            next_service_check = now + 0.25
            for name, client in clients.items():
                if name not in futures:
                    try:
                        if client.service_is_ready():
                            futures[name] = client.call_async(GetState.Request())
                            states[name] = {'status': 'awaiting_response', 'requested_wall_s': now - started}
                    except Exception as error:
                        states[name] = {'status': 'request_error', 'error': str(error)}
                        futures[name] = None
                future = futures.get(name)
                if future is not None and future.done() and states[name]['status'] == 'awaiting_response':
                    try:
                        state = future.result().current_state
                        states[name].update(status='received', state_id=state.id, label=state.label,
                                            response_wall_s=now - started)
                    except Exception as error:
                        states[name].update(status='response_error', error=str(error))

        finished = time.monotonic()
        elapsed = finished - started
        for topic, item in topics.items():
            # Humble rclpy does not expose Subscription.get_publisher_count.
            # Graph discovery is a different measurement; never substitute it
            # for an actual DDS match count or infer zero from an absent API.
            count_matches = getattr(subscriptions[topic], 'get_publisher_count', None)
            if callable(count_matches):
                item['matched_publishers'] = diagnostic_value(
                    topic + '.matched_publishers', count_matches, diagnostic_errors)
            else:
                item['matched_publishers'] = None
                diagnostic_errors[topic + '.matched_publishers'] = 'unsupported by installed rclpy'
            item['discovered_publishers'] = diagnostic_value(
                topic + '.discovered_publishers', lambda: node.count_publishers(topic), diagnostic_errors)
            first, last = item['first_received_wall_s'], item['last_received_wall_s']
            item['received_hz_wall'] = ((item['count'] - 1) / (last - first)
                                        if item['count'] > 1 and last > first else None)
            item['last_receive_age_wall_s'] = elapsed - last if last is not None else None
        clock = {'node_ros_now_ns': diagnostic_value(
                    'clock.node_ros_now_ns', lambda: node.get_clock().now().nanoseconds, diagnostic_errors),
                 'sim_delta_s': None, 'wall_delta_s': None, 'sim_per_wall_second': None}
        if clock_samples and clock_samples[-1][0] > clock_samples[0][0]:
            wall_delta = clock_samples[-1][0] - clock_samples[0][0]
            sim_delta = (clock_samples[-1][1] - clock_samples[0][1]) / 1e9
            clock.update(sim_delta_s=sim_delta, wall_delta_s=wall_delta,
                         sim_per_wall_second=sim_delta / wall_delta)
        return {'environment': environment,
                'effective_rmw': diagnostic_value(
                    'effective_rmw', get_rmw_implementation_identifier, diagnostic_errors),
                'sampling_wall_s': elapsed, 'clock': clock, 'topics': topics,
                'bonds': [{'id': key[0], 'active': key[1], 'count': count}
                          for key, count in sorted(bonds.items())],
                'bond_instances': bond_instances, 'tf_edges': tf_edges,
                'lifecycle': states, 'diagnostic_errors': diagnostic_errors,
                'notes': ['Lifecycle states are one asynchronous snapshot per node.',
                          'matched_publishers=null means unavailable, not zero; Humble rclpy lacks this API.',
                          'No cmd_vel while idle is normal; counts alone do not establish a fault.',
                          'A present publisher with zero samples does not distinguish a silent publisher from transport loss.']}
    finally:
        if node is not None:
            diagnostic_value('cleanup.destroy_node', node.destroy_node, diagnostic_errors)
        diagnostic_value('cleanup.shutdown', rclpy.shutdown, diagnostic_errors)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=10.0,
                        help='Wall-clock sampling seconds, greater than zero and at most 10.')
    args = parser.parse_args()
    if not 0 < args.duration <= 10:
        parser.error('--duration must be greater than zero and at most 10')
    try:
        result = inspect(args.duration)
    except KeyboardInterrupt:
        print(json.dumps({'error': 'interrupted'}, ensure_ascii=False))
        return 130
    except Exception as error:
        print(json.dumps({'error': type(error).__name__, 'detail': str(error)}, ensure_ascii=False))
        return 2
    print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
