#!/usr/bin/env python3
"""obstacle_perception 感知精度评估（合成场景，真值已知）。

订阅障碍物话题，收集 N 帧，与场景 JSON 里的真值框比对，输出：
    - 召回率（GT 中被检出的比例）
    - 误检数（检出的框里没有对应 GT 的个数）
    - 质心误差（匹配对的平均水平距离误差）

用法：
    ros2 run obstacle_perception eval_accuracy.py --scene <scene.json> --frames 30
    ros2 run obstacle_perception eval_accuracy.py --topic /obstacle_perception/output/obstacles
"""

import argparse
import json
import math
import os
import statistics

import rclpy
from obstacle_perception_interfaces.msg import ObstacleArray
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

RELIABLE_QOS = QoSProfile(
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE,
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


class EvalNode(Node):
    def __init__(self, topic, frames_needed, gt_boxes, match_radius):
        super().__init__('obstacle_perception_eval')
        self.frames_needed = frames_needed
        self.gt_boxes = gt_boxes
        self.match_radius = match_radius
        self.frames = []
        self.create_subscription(ObstacleArray, topic, self._on_obstacles, RELIABLE_QOS)
        self.get_logger().info(f'waiting for {frames_needed} frames on {topic} ...')

    def _on_obstacles(self, msg):
        detections = [(o.centroid.x, o.centroid.y) for o in msg.obstacles]
        self.frames.append(detections)
        if len(self.frames) >= self.frames_needed:
            raise KeyboardInterrupt

    def report(self):
        if not self.frames:
            print('未收到任何帧。检查话题名 / QoS / 节点是否在发。')
            return
        recalls, fps, errs = [], [], []
        for detections in self.frames:
            matched_gt = set()
            matched_det = set()
            for gi, (gx, gy) in enumerate(self.gt_boxes):
                best, best_d = None, 1e9
                for di, (dx, dy) in enumerate(detections):
                    d = math.hypot(dx - gx, dy - gy)
                    if d < best_d:
                        best, best_d = di, d
                if best is not None and best_d <= self.match_radius:
                    matched_gt.add(gi)
                    matched_det.add(best)
                    errs.append(best_d)
            recalls.append(len(matched_gt) / max(len(self.gt_boxes), 1))
            fps.append(len(detections) - len(matched_det))

        print('=' * 52)
        print(f'帧数             : {len(self.frames)}')
        print(f'真值障碍数       : {len(self.gt_boxes)}')
        print(f'召回率 (均值)    : {statistics.mean(recalls) * 100:.1f} %')
        print(f'召回率 (最低)    : {min(recalls) * 100:.1f} %')
        print(f'误检数 (均值)    : {statistics.mean(fps):.2f}')
        if errs:
            print(f'质心误差 (均值)  : {statistics.mean(errs) * 100:.2f} cm')
            print(f'质心误差 (最大)  : {max(errs) * 100:.2f} cm')
        else:
            print('质心误差         : 无匹配对（召回率为 0）')
        print('=' * 52)
        print('验收标准：recall >= 95%，误检 <= 1，质心误差 <= 5 cm（SPEC §9.2）')


def main():
    parser = argparse.ArgumentParser(description='obstacle_perception accuracy evaluation')
    parser.add_argument('--scene', default=default_scene_path())
    parser.add_argument('--topic', default='/obstacle_perception/output/obstacles')
    parser.add_argument('--frames', type=int, default=30)
    parser.add_argument('--match-radius', type=float, default=0.6,
                        help='判定"检出框对应真值框"的水平距离阈值 (m)')
    args, _ = parser.parse_known_args()

    if not os.path.isfile(args.scene):
        raise SystemExit(f'场景文件不存在: {args.scene}')

    with open(args.scene, 'r', encoding='utf-8') as f:
        scene = json.load(f)

    gt_boxes = [(float(b['center'][0]), float(b['center'][1]))
                for b in scene.get('obstacles', [])]

    rclpy.init()
    node = EvalNode(args.topic, args.frames, gt_boxes, args.match_radius)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.report()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
