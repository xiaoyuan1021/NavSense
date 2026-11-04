#!/usr/bin/env python3
"""Live Gazebo/Nav2 check: actual map, localization, action result and movement."""
import argparse
import json
import math
from pathlib import Path
import signal
import sys
import time

from PyQt5 import sip
from PyQt5.QtCore import QEvent, QObject, QTimer, QUrl
from PyQt5.QtGui import QGuiApplication
from PyQt5.QtQml import QQmlApplicationEngine
from PyQt5.QtQuick import QQuickWindow
from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.signals import SignalHandlerOptions

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from gui_navigation import NavigationController


class CloseGuard(QObject):
    """Keep the Qt/ROS event loop alive until cancellation is confirmed."""

    def __init__(self, window, request_exit):
        super().__init__(window)
        self.request_exit = request_exit

    def eventFilter(self, watched, event):
        if event.type() == QEvent.Close:
            event.ignore()
            self.request_exit('window closed')
            return True
        return super().eventFilter(watched, event)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--screenshot')
    parser.add_argument('--initialize-default-pose', action='store_true',
                        help='Only for a fresh simulator at its default spawn; never use after movement.')
    args = parser.parse_args()
    app = QGuiApplication([])
    app.setQuitOnLastWindowClosed(False)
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
    started, last_init = time.monotonic(), [0.0]
    initial, sent, result = [None], [False], [1]
    target = [-1.0, -0.5]
    localized_once, init_attempts = [False], [0]
    exiting = [False]
    last_report = [started]
    pending_signal = [None]

    def report_status(force=False):
        now = time.monotonic()
        if force or now-last_report[0] >= 10:
            last_report[0] = now
            stage = 'navigation' if sent[0] else 'ready'
            payload = dict(stage=stage, status=controller.status, pose=controller.pose,
                           navigation=controller.navigation.diagnostics())
            if exiting[0]:
                payload['shutdown'] = 'unconfirmed' if controller.busy else 'confirmed'
            print('NAV_GUI_CHECK progress=' + json.dumps(payload, ensure_ascii=False), flush=True)

    def request_exit(reason, code=1):
        if not exiting[0]:
            exiting[0], result[0] = True, code
            print(f'NAV_GUI_CHECK exit requested ({reason}): {controller.status}', flush=True)
        stopped = controller.requestClose()
        report_status(force=True)
        if stopped:
            app.quit()

    controller.quitReady.connect(app.quit)
    close_guard = CloseGuard(window, request_exit)
    window.installEventFilter(close_guard)
    previous_handlers = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM)}
    def queue_signal(signum, frame):
        # A Python signal can interrupt goal submission. Defer cancellation to
        # the next owner-loop tick rather than reentering the navigation driver.
        if pending_signal[0] is None:
            pending_signal[0] = signum

    def handle_signal():
        if pending_signal[0] is not None:
            signum, pending_signal[0] = pending_signal[0], None
            request_exit(signal.Signals(signum).name, 128 + signum)

    for sig in previous_handlers:
        signal.signal(sig, queue_signal)
    window.show()

    def check():
        handle_signal()
        report_status()
        if exiting[0]:
            return
        if time.monotonic()-started > 80:
            request_exit('timeout')
            return
        if not controller.mapData:
            return
        if not controller.pose.get('valid'):
            if args.initialize_default_pose and not localized_once[0] and not sent[0] and init_attempts[0] < 3 and time.monotonic()-last_init[0] > 3:
                controller.initializePose()
                last_init[0] = time.monotonic()
                init_attempts[0] += 1
            return
        localized_once[0] = True
        if not sent[0]:
            if not controller.ready:
                return
            initial[0] = [controller.pose['x'], controller.pose['y']]
            if math.dist(initial[0], target) < 0.5:
                target[:] = [-2.0, -0.5]
            controller.navigate(*target)
            sent[0] = True
        elif not controller.busy:
            position = [controller.pose['x'], controller.pose['y']]
            distance = math.dist(initial[0], position)
            result[0] = 0 if controller.status == '已到达目标' and distance > 0.35 and math.dist(position, target) < 0.35 else 1
            if args.screenshot and not window.grabWindow().save(args.screenshot):
                result[0] = 1
            print(f'NAV_GUI_CHECK status={controller.status} displacement={distance:.3f} map={controller.mapData["width"]}x{controller.mapData["height"]} result={result[0]}', flush=True)
            request_exit('check finished', result[0])
    timer = QTimer()
    timer.timeout.connect(check)
    timer.start(200)
    try:
        app.exec_()
    finally:
        timer.stop()
        # Also drain a stop if another Qt exit path ended the outer loop. Keep
        # the controller's QTimer alive so ROS action results can still arrive.
        if not controller.requestClose():
            exiting[0] = True
            print('NAV_GUI_CHECK waiting for navigation stop confirmation', flush=True)
            report_status(force=True)
            while controller.busy:
                app.processEvents()
                handle_signal()
                report_status()
                time.sleep(0.01)
        for sig, handler in previous_handlers.items():
            signal.signal(sig, handler)
        sip.delete(engine)
        controller.close()
        rclpy.shutdown()
    return result[0]


if __name__ == '__main__':
    sys.exit(main())
