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
import sys
import time

from detection_metrics import match_detections

import rclpy
from obstacle_perception_interfaces.msg import ObstacleArray
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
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
        if len(self.frames) >= self.frames_needed:
            return
        detections = [(o.centroid.x, o.centroid.y) for o in msg.obstacles]
        self.frames.append(detections)

    def report(self):
        if not self.frames:
            print('未收到任何帧。检查话题名 / QoS / 节点是否在发。')
            return False
        recalls, fps, errs = [], [], []
        for detections in self.frames:
            metrics = match_detections(self.gt_boxes, detections, self.match_radius)
            if metrics.recall is not None:
                recalls.append(metrics.recall)
            fps.append(metrics.false_positives)
            errs.extend(distance for _, _, distance in metrics.matches)

        print('=' * 52)
        print(f'帧数             : {len(self.frames)}')
        print(f'真值障碍数       : {len(self.gt_boxes)}')
        if recalls:
            print(f'召回率 (均值)    : {statistics.mean(recalls) * 100:.1f} %')
            print(f'召回率 (最低)    : {min(recalls) * 100:.1f} %')
        else:
            print('召回率          : 不适用（场景没有真值障碍物）')
        print(f'误检数 (均值)    : {statistics.mean(fps):.2f}')
        if errs:
            print(f'质心误差 (均值)  : {statistics.mean(errs) * 100:.2f} cm')
            print(f'质心误差 (最大)  : {max(errs) * 100:.2f} cm')
        else:
            print('质心误差         : 无匹配对（召回率为 0）')
        print('=' * 52)
        complete = len(self.frames) >= self.frames_needed
        if not complete:
            print(f'采集未完成：{len(self.frames)}/{self.frames_needed} 帧；以上仅为部分数据，不能作为完整验收。')
        print('验收标准：recall >= 95%，误检 <= 1，质心误差 <= 5 cm（SPEC §9.2）')
        return complete


def main():
    parser = argparse.ArgumentParser(description='obstacle_perception accuracy evaluation')
    parser.add_argument('--scene', default=default_scene_path())
    parser.add_argument('--topic', default='/obstacle_perception/output/obstacles')
    parser.add_argument('--frames', type=int, default=30)
    parser.add_argument('--timeout', type=float, default=40.0,
                        help='采集超时秒数；无数据或不足所需帧数时返回退出码 2')
    parser.add_argument('--match-radius', type=float, default=0.6,
                        help='判定"检出框对应真值框"的水平距离阈值 (m)')
    args, _ = parser.parse_known_args()

    if args.frames <= 0:
        parser.error('--frames 必须为正整数')
    if not math.isfinite(args.match_radius) or args.match_radius <= 0:
        parser.error('--match-radius 必须为有限正数')
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('--timeout 必须为有限正数')

    if not os.path.isfile(args.scene):
        raise SystemExit(f'场景文件不存在: {args.scene}')

    with open(args.scene, 'r', encoding='utf-8') as f:
        scene = json.load(f)

    gt_boxes = [(float(b['center'][0]), float(b['center'][1]))
                for b in scene.get('obstacles', [])]
    # Validate truth coordinates before starting a ROS session.
    match_detections(gt_boxes, [], args.match_radius)

    rclpy.init()
    node = EvalNode(args.topic, args.frames, gt_boxes, args.match_radius)
    deadline = time.monotonic() + args.timeout
    completed = False
    try:
        while rclpy.ok() and len(node.frames) < args.frames:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                print(f'采集超时（{args.timeout:g} 秒）。')
                break
            rclpy.spin_once(node, timeout_sec=min(0.1, remaining))
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            completed = node.report()
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    # Zero means collection completed, not that the printed acceptance limits passed.
    return 0 if completed else 2


if __name__ == '__main__':
    sys.exit(main())
