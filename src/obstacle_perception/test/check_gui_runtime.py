#!/usr/bin/env python3
"""Opt-in integration check: requires built ROS workspace and PyQt5."""
from pathlib import Path
import sys
import time

from PyQt5.QtGui import QGuiApplication
import rclpy
from rclpy.signals import SignalHandlerOptions
from obstacle_perception_interfaces.msg import ObstacleArray

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from navsense_gui import Console


def main():
    app = QGuiApplication([])
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    bridge = Console()
    second = Console()
    children = []
    first_closed = False
    observed = [0, 0]

    def count(index):
        def receive(_):
            observed[index] += 1
        return receive

    # Raw subscriptions bypass Console.receive's stopped-state guard. They prove
    # actual topic isolation instead of merely observing a hidden UI counter.
    probes = [console.node.create_subscription(
        ObstacleArray, console.topic_prefix + '/obstacle_perception/output/obstacles',
        count(index), 10) for index, console in enumerate((bridge, second))]

    def until(predicate, seconds=15):
        deadline = time.monotonic() + seconds
        while not predicate() and time.monotonic() < deadline:
            app.processEvents()
            time.sleep(0.01)
        assert predicate(), bridge.logs + '\nSECOND CONSOLE:\n' + second.logs

    try:
        assert bridge.topic_prefix != second.topic_prefix, 'Instances share a topic prefix'
        bridge.start()
        bridge.start()
        children.extend(bridge.processes.values())
        assert len(bridge.processes) == 2, 'Repeated start created duplicate children'
        until(lambda: bridge.frames >= 10 and len(bridge.obstacles) == 3 and observed[0] >= 10)
        assert second.frames == 0 and observed[1] == 0, 'First instance published into the second instance'
        assert not second.processes, 'Unstarted second instance has children'
        bridge.evaluate()
        children.extend([bridge.processes['评估']])
        until(lambda: '评估' not in bridge.processes)
        until(lambda: '100.0 %' in bridge.logs)

        first_frames = bridge.frames
        second.start()
        children.extend(second.processes.values())
        until(lambda: second.frames >= 10 and len(second.obstacles) == 3 and
              observed[1] >= 10 and bridge.frames > first_frames)
        assert len(bridge.processes) == len(second.processes) == 2
        second_frames = second.frames
        bridge.stop()
        until(lambda: not bridge.processes)
        until(lambda: not bridge.obstacles, seconds=4)
        assert not bridge.running and not bridge.busy
        stopped_frames = bridge.frames
        until(lambda: second.frames >= second_frames + 15)
        assert second.running and len(second.obstacles) == 3, 'Stopping first interrupted second'
        assert bridge.frames == stopped_frames, 'Stopped instance consumed second instance frames'

        bridge.start()
        children.extend(bridge.processes.values())
        until(lambda: bridge.frames >= 10 and len(bridge.obstacles) == 3 and second.running)

        # Destroy the first object while the second still owns running children.
        # Console.close must not shut down the application-wide ROS context.
        bridge.close()
        first_closed = True
        second_frames = second.frames
        until(lambda: second.frames >= second_frames + 10)
    finally:
        try:
            if not first_closed:
                bridge.close()
        finally:
            try:
                second.close()
            finally:
                if rclpy.ok():
                    rclpy.shutdown()
    assert all(proc.poll() is not None for proc in children), 'Child process leaked'
    print('GUI_RUNTIME_CHECK passed: start, duplicate start, ROS frames, evaluation, '
          'two-instance isolation, independent stop/restart/close, cleanup')


if __name__ == '__main__':
    main()
