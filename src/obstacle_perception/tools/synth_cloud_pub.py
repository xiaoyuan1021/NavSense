#!/usr/bin/env python3
"""obstacle_perception 合成点云发布器（无需任何硬件）。

按场景 JSON 生成「地面 + 立方体障碍 + 噪声点」的 PointCloud2，以固定频率发布；
同时广播 base_link -> <frame_id> 的静态 tf，这样感知节点才能把点云变换到 base_link。

用法：
    ros2 run obstacle_perception synth_cloud_pub.py
    ros2 run obstacle_perception synth_cloud_pub.py --scene <path> --topic /synth/points --rate 10
"""

import argparse
import json
import math
import os

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import StaticTransformBroadcaster

SENSOR_QOS = QoSProfile(
    depth=5,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
)


def default_scene_path():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(
            get_package_share_directory('obstacle_perception'),
            'data', 'scenes', 'scene_basic.json')
    except Exception:
        here = os.path.dirname(os.path.abspath(__file__))
        return os.path.normpath(os.path.join(here, '..', 'data', 'scenes', 'scene_basic.json'))


def box_surface_points(center, size, yaw_deg, spacing):
    """生成一个立方体除底面外的表面点（在"地面朝上"的假设下，底面看不到）。"""
    cx, cy, cz = [float(v) for v in center]
    sx, sy, sz = [float(v) for v in size]
    hx, hy, hz = sx / 2.0, sy / 2.0, sz / 2.0

    xs = np.arange(-hx, hx + 1e-9, spacing) if hx > 0 else np.array([0.0])
    ys = np.arange(-hy, hy + 1e-9, spacing) if hy > 0 else np.array([0.0])
    zs = np.arange(-hz, hz + 1e-9, spacing) if hz > 0 else np.array([0.0])
    if xs.size < 1:
        xs = np.array([0.0])
    if ys.size < 1:
        ys = np.array([0.0])
    if zs.size < 1:
        zs = np.array([0.0])

    parts = []
    yy, zz = np.meshgrid(ys, zs)
    for x in (xs[0], xs[-1]):
        parts.append(np.stack([np.full(yy.size, x), yy.ravel(), zz.ravel()], axis=1))
    xx, zz2 = np.meshgrid(xs, zs)
    for y in (ys[0], ys[-1]):
        parts.append(np.stack([xx.ravel(), np.full(xx.size, y), zz2.ravel()], axis=1))
    xx2, yy2 = np.meshgrid(xs, ys)
    parts.append(np.stack([xx2.ravel(), yy2.ravel(), np.full(xx2.size, zs[-1])], axis=1))

    pts = np.concatenate(parts, axis=0)
    th = math.radians(float(yaw_deg))
    c, s = math.cos(th), math.sin(th)
    rot = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    return pts @ rot.T + np.array([cx, cy, cz], dtype=float)


def generate_points(scene, rng):
    parts = []
    ground = scene.get('ground', {})
    if ground.get('enabled', True):
        xs = np.arange(ground['x'][0], ground['x'][1] + 1e-9, ground['spacing'])
        ys = np.arange(ground['y'][0], ground['y'][1] + 1e-9, ground['spacing'])
        xx, yy = np.meshgrid(xs, ys)
        z = np.full(xx.size, float(ground.get('z', 0.0)))
        plane = np.stack([xx.ravel(), yy.ravel(), z], axis=1)
        sigma = float(ground.get('noise_sigma', 0.0))
        if sigma > 0.0:
            plane = plane + rng.normal(0.0, sigma, plane.shape)
        parts.append(plane)

    for key in ('obstacles', 'clutter'):
        for box in scene.get(key, []):
            parts.append(box_surface_points(box['center'], box['size'],
                                            box.get('yaw_deg', 0.0),
                                            float(box.get('spacing', 0.04))))

    pts = np.concatenate(parts, axis=0) if parts else np.zeros((0, 3))

    n_noise = int(scene.get('noise_points', 0))
    if n_noise > 0 and 'ground' in scene:
        g = scene['ground']
        noise = np.stack([
            rng.uniform(g['x'][0], g['x'][1], n_noise),
            rng.uniform(g['y'][0], g['y'][1], n_noise),
            rng.uniform(0.0, 0.15, n_noise),
        ], axis=1)
        pts = np.concatenate([pts, noise], axis=0)
    return pts


def to_cloud2(points, frame_id, stamp):
    msg = PointCloud2()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = int(points.shape[0])
    msg.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = msg.point_step * msg.width
    msg.is_dense = True
    msg.data = np.ascontiguousarray(points, dtype=np.float32).tobytes()
    return msg


class SynthCloudPublisher(Node):
    def __init__(self, scene, topic, frame_id, rate_hz, sensor_xyz):
        super().__init__('synth_cloud_pub')
        self.scene = scene
        self.frame_id = frame_id
        self.sensor_xyz = np.array(sensor_xyz, dtype=float)
        self.rng = np.random.default_rng(int(scene.get('random_seed', 42)))
        self.points = self._build()

        self.publisher = self.create_publisher(PointCloud2, topic, SENSOR_QOS)
        self.tf_broadcaster = StaticTransformBroadcaster(self)
        self._broadcast_static_tf()

        self.timer = self.create_timer(1.0 / max(rate_hz, 0.1), self._tick)
        self.get_logger().info(
            f'synth cloud ready: topic={topic} points={self.points.shape[0]} '
            f'frame={frame_id} (base_link -> {frame_id} static tf published)')

    def _build(self):
        world = generate_points(self.scene, self.rng)
        # 世界坐标 -> 传感器坐标系（传感器在场景里的位置即原点）
        return world - self.sensor_xyz

    def _broadcast_static_tf(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'base_link'
        t.child_frame_id = self.frame_id
        t.transform.translation.x = float(self.sensor_xyz[0])
        t.transform.translation.y = float(self.sensor_xyz[1])
        t.transform.translation.z = float(self.sensor_xyz[2])
        t.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform([t])

    def _tick(self):
        msg = to_cloud2(self.points, self.frame_id, self.get_clock().now().to_msg())
        self.publisher.publish(msg)


def main():
    parser = argparse.ArgumentParser(description='obstacle_perception synthetic point cloud publisher')
    parser.add_argument('--scene', default=default_scene_path(), help='场景 JSON 路径')
    parser.add_argument('--topic', default='/synth/points', help='发布话题')
    parser.add_argument('--rate', type=float, default=10.0, help='发布频率 (Hz)')
    parser.add_argument('--frame', default=None, help='覆盖场景里的 frame_id')
    args, _ = parser.parse_known_args()

    if not os.path.isfile(args.scene):
        raise SystemExit(f'场景文件不存在: {args.scene}')

    with open(args.scene, 'r', encoding='utf-8') as f:
        scene = json.load(f)

    frame_id = args.frame or scene.get('frame_id', 'camera_link')
    sensor_xyz = scene.get('sensor', {}).get('xyz', [0.0, 0.0, 0.0])

    rclpy.init()
    node = SynthCloudPublisher(scene, args.topic, frame_id, args.rate, sensor_xyz)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
