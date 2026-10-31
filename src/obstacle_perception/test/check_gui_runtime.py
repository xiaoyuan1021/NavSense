#!/usr/bin/env python3
"""Opt-in integration check: requires built ROS workspace and PyQt5."""
from pathlib import Path
import sys
import time

from PyQt5.QtGui import QGuiApplication
import rclpy
from rclpy.signals import SignalHandlerOptions

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from navsense_gui import Console


def main():
    app = QGuiApplication([])
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    bridge = Console()

    def until(predicate, seconds=15):
        deadline = time.monotonic() + seconds
        while not predicate() and time.monotonic() < deadline:
            app.processEvents()
            time.sleep(0.01)
        assert predicate(), bridge.logs

    try:
        bridge.start()
        bridge.start()
        assert len(bridge.processes) == 2, 'Repeated start created duplicate children'
        until(lambda: bridge.frames >= 10 and len(bridge.obstacles) == 3)
        bridge.evaluate()
        until(lambda: '评估' not in bridge.processes)
        until(lambda: '100.0 %' in bridge.logs)
        bridge.stop()
        until(lambda: not bridge.processes)
        until(lambda: not bridge.obstacles, seconds=4)
        assert not bridge.running and not bridge.busy
        bridge.start()
        until(lambda: bridge.frames >= 10 and len(bridge.obstacles) == 3)
        children = list(bridge.processes.values())
    finally:
        bridge.close()
    assert all(proc.poll() is not None for proc in children), 'Child process leaked'
    print('GUI_RUNTIME_CHECK passed: start, duplicate start, ROS frames, evaluation, stop, restart, cleanup')


if __name__ == '__main__':
    main()
