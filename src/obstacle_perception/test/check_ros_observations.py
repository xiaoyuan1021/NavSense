#!/usr/bin/env python3
"""Sample the actual ROS observation adapter for 20 wall seconds, without motion.

Default mode only subscribes. --refresh-localization additionally permits the
adapter's bounded AMCL request_nomotion_update service; it never sets a pose.
Visibility targets come from the first localized real detection frame.
"""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import sys
import time


def check(duration, refresh_localization):
    import rclpy
    from rclpy.parameter import Parameter
    from tf2_ros import Buffer, TransformListener
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
    from change_detection import VisibilityTarget
    from ros_observations import ROSObservationSource

    rclpy.init(args=[])
    node = listener = source = None
    cleanup_errors = []
    frames = dict(total=0, localized=0, detections_valid=0, with_detections=0)
    targets, last_frame = [], {}
    last_print = 0.0
    interrupted = False
    try:
        node = rclpy.create_node('navsense_observations_check',
                                parameter_overrides=[Parameter('use_sim_time', value=True)])
        buffer = Buffer()
        listener = TransformListener(buffer, node)

        def receive(frame, received_ns):
            nonlocal last_print
            frames['total'] += 1
            frames['localized'] += int(frame.localization_ok)
            frames['detections_valid'] += int(frame.detections_valid)
            frames['with_detections'] += int(bool(frame.detections))
            last_frame.clear()
            last_frame.update(timestamp_ns=frame.timestamp_ns, received_ns=received_ns,
                              localization_ok=frame.localization_ok,
                              detections_valid=frame.detections_valid, detections=len(frame.detections),
                              visibility_count=len(frame.visibility),
                              visibility=dict(Counter(v.status for v in frame.visibility.values())))
            if not targets and frame.localization_ok and frame.detections_valid:
                targets.extend(VisibilityTarget(f'inspect-{index}', detection.position)
                               for index, detection in enumerate(frame.detections[:12]))
            now = time.monotonic()
            if now - last_print >= 1:
                print('OBSERVATION_FRAME ' + json.dumps(last_frame, ensure_ascii=False), flush=True)
                last_print = now

        source = ROSObservationSource(node, buffer, receive, lambda: tuple(targets),
                                      enable_nomotion_updates=refresh_localization)
        started = time.monotonic()
        deadline, next_poll = started + duration, started
        try:
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=min(0.02, max(0.0, deadline-time.monotonic())))
                now = time.monotonic()
                if now >= next_poll:
                    source.poll(node.get_clock().now().nanoseconds)
                    next_poll = now + 0.05
        except KeyboardInterrupt:
            interrupted = True
        return dict(ok=frames['localized'] > 0 and frames['detections_valid'] > 0,
                    interrupted=interrupted, sampling_wall_s=time.monotonic()-started,
                    refresh_localization=refresh_localization, frames=frames, last_frame=last_frame,
                    visibility_targets=len(targets), stats=source.stats(), cleanup_errors=cleanup_errors)
    finally:
        operations = ([('source.close', source.close)] if source is not None else [])
        operations += [('listener.unregister', listener.unregister)] if listener is not None else []
        operations += [('node.destroy_node', node.destroy_node)] if node is not None else []
        operations += [('rclpy.shutdown', rclpy.shutdown)]
        for label, operation in operations:
            try:
                operation()
            except Exception as error:
                cleanup_errors.append(label + ': ' + str(error))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=20.0, help='Wall-clock sampling seconds (default 20).')
    parser.add_argument('--refresh-localization', action='store_true',
                        help='Allow bounded AMCL stationary-update requests; default is subscriptions only.')
    args = parser.parse_args()
    if not math.isfinite(args.duration) or not 0 < args.duration <= 120:
        parser.error('--duration must be greater than zero and at most 120 seconds')
    try:
        report = check(args.duration, args.refresh_localization)
    except Exception as error:
        print('OBSERVATION_CHECK ' + json.dumps({'error': type(error).__name__, 'detail': str(error)}, ensure_ascii=False))
        return 2
    print('OBSERVATION_CHECK ' + json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False), flush=True)
    return 130 if report['interrupted'] else (0 if report['ok'] else 1)


if __name__ == '__main__':
    raise SystemExit(main())
