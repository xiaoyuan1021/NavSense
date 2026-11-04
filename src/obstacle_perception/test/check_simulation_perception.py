#!/usr/bin/env python3
"""Read-only check of real depth -> cloud -> C++ obstacles with original stamps."""
import json
import time
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, Image, CameraInfo
from obstacle_perception_interfaces.msg import ObstacleArray
from tf2_ros import Buffer, TransformListener, TransformException


def main():
    rclpy.init()
    node = rclpy.create_node('navsense_check_depth', parameter_overrides=[Parameter('use_sim_time', value=True)])
    buffer = Buffer(node=node)
    listener = TransformListener(buffer, node)
    records = {}
    counts, examples = {}, {}
    matched, transformed, nonempty = set(), set(), set()
    def receive(kind, msg):
        counts[kind] = counts.get(kind, 0) + 1
        stamp = msg.header.stamp.sec*1_000_000_000 + msg.header.stamp.nanosec
        records.setdefault(stamp, {})[kind] = msg
        for old in sorted(records)[:-30]:
            del records[old]
        if kind == 'obstacles':
            if msg.obstacles:
                nonempty.add(stamp)
            examples[kind] = {'frame': msg.header.frame_id, 'stamp': stamp,
                              'centroids': [[o.centroid.x, o.centroid.y, o.centroid.z] for o in msg.obstacles]}
        else:
            examples[kind] = {'frame': msg.header.frame_id, 'stamp': stamp,
                              'width': msg.width, 'height': msg.height}
            if kind == 'depth':
                examples[kind]['encoding'] = msg.encoding
    for kind, topic, cls in (
        ('cloud', '/camera/depth/points', PointCloud2), ('depth', '/camera/depth/image_raw', Image),
        ('info', '/camera/depth/camera_info', CameraInfo),
        ('obstacles', '/obstacle_perception/output/obstacles', ObstacleArray)):
        node.create_subscription(cls, topic, lambda msg, kind=kind: receive(kind, msg), qos_profile_sensor_data)
    deadline = time.monotonic() + 60
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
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
        ok = len(matched & transformed & nonempty) >= 5
        print(json.dumps({'ok': ok, 'counts': counts, 'matched_stamps': len(matched),
                          'map_transforms': len(transformed), 'nonempty_stamps': len(nonempty),
                          'examples': examples}, ensure_ascii=False), flush=True)
        return 0 if ok else 1
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
