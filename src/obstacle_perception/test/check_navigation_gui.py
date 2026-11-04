#!/usr/bin/env python3
"""Live Gazebo/Nav2 check: actual map, localization, action result and movement."""
import argparse
import math
from pathlib import Path
import sys
import time

from PyQt5 import sip
from PyQt5.QtCore import QTimer, QUrl
from PyQt5.QtGui import QGuiApplication
from PyQt5.QtQml import QQmlApplicationEngine
from PyQt5.QtQuick import QQuickWindow
from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.signals import SignalHandlerOptions

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from gui_navigation import NavigationController


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--screenshot')
    args = parser.parse_args()
    app = QGuiApplication([])
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    controller = NavigationController()
    engine = QQmlApplicationEngine()
    engine.rootContext().setContextProperty('navigationBridge', controller)
    engine.load(QUrl.fromLocalFile(str(Path(get_package_share_directory('obstacle_perception')) / 'qml/NavigationWindow.qml')))
    if not engine.rootObjects():
        controller.close()
        rclpy.shutdown()
        return 1
    window = engine.rootObjects()[0]
    window.show()
    started, last_init = time.monotonic(), [0.0]
    initial, sent, result = [None], [False], [1]

    def check():
        if time.monotonic()-started > 80:
            controller.cancel()
            if not controller.navigating:
                print('NAV_GUI_CHECK timeout: ' + controller.status, flush=True)
                app.quit()
            return
        if not controller.mapData:
            return
        if not controller.pose.get('valid'):
            if time.monotonic()-last_init[0] > 2:
                controller.initializePose()
                last_init[0] = time.monotonic()
            return
        if not sent[0]:
            initial[0] = [controller.pose['x'], controller.pose['y']]
            controller.navigate(-1.0, -0.5)
            sent[0] = True
        elif not controller.navigating:
            position = [controller.pose['x'], controller.pose['y']]
            distance = math.dist(initial[0], position)
            result[0] = 0 if controller.status == '已到达目标' and distance > 0.35 and math.dist(position, [-1.0, -0.5]) < 0.35 else 1
            if args.screenshot and not window.grabWindow().save(args.screenshot):
                result[0] = 1
            print(f'NAV_GUI_CHECK status={controller.status} displacement={distance:.3f} map={controller.mapData["width"]}x{controller.mapData["height"]} result={result[0]}', flush=True)
            app.quit()
    timer = QTimer()
    timer.timeout.connect(check)
    timer.start(200)
    try:
        app.exec_()
    finally:
        timer.stop()
        sip.delete(engine)
        controller.close()
        rclpy.shutdown()
    return result[0]


if __name__ == '__main__':
    sys.exit(main())
