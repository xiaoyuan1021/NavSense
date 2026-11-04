#!/usr/bin/env python3
"""Live two-waypoint patrol and cancellation check against Gazebo/Nav2."""
import argparse
import json
from pathlib import Path
import signal
import sys
import time
from PyQt5 import sip
from PyQt5.QtCore import QEvent, QObject, QTimer, QUrl
from PyQt5.QtGui import QGuiApplication
from PyQt5.QtQml import QQmlApplicationEngine
from PyQt5.QtQuick import QQuickWindow
import rclpy
from rclpy.signals import SignalHandlerOptions
from ament_index_python.packages import get_package_share_directory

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
    args = parser.parse_args()
    app = QGuiApplication([])
    app.setQuitOnLastWindowClosed(False)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    bridge = NavigationController()
    engine = QQmlApplicationEngine()
    engine.rootContext().setContextProperty('navigationBridge', bridge)
    engine.load(QUrl.fromLocalFile(str(Path(get_package_share_directory('obstacle_perception')) / 'qml/NavigationWindow.qml')))
    if not engine.rootObjects():
        bridge.close()
        rclpy.shutdown()
        return 1
    window = engine.rootObjects()[0]
    started, stage, result, cancel_at = time.monotonic(), ['ready'], [1], [0.0]
    exiting = [False]
    last_report = [started]
    pending_signal = [None]

    def report_status(force=False):
        now = time.monotonic()
        if force or now-last_report[0] >= 10:
            last_report[0] = now
            payload = dict(stage=stage[0], status=bridge.status, pose=bridge.pose,
                           navigation=bridge.navigation.diagnostics())
            if exiting[0]:
                payload['shutdown'] = 'unconfirmed' if bridge.busy else 'confirmed'
            print('PATROL_GUI progress=' + json.dumps(payload, ensure_ascii=False), flush=True)

    def request_exit(reason, code=1):
        if not exiting[0]:
            exiting[0], result[0] = True, code
            print(f'PATROL_GUI exit requested ({reason}): {bridge.status}', flush=True)
        stopped = bridge.requestClose()
        report_status(force=True)
        if stopped:
            app.quit()

    bridge.quitReady.connect(app.quit)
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
        if time.monotonic()-started > 180:
            request_exit('timeout')
            return
        if stage[0] == 'ready' and bridge.ready and bridge.mapData:
            bridge.addRoutePoint(-1.0, -0.5)
            bridge.addRoutePoint(-2.0, -0.5)
            bridge.startPatrol()
            stage[0] = 'route'
        elif stage[0] == 'route' and not bridge.busy:
            report = bridge.routeReport
            print('PATROL_GUI route=' + json.dumps(report, ensure_ascii=False), flush=True)
            if report['state'] != 'completed' or report['reached_waypoints'] != 2 or not report['can_handoff']:
                request_exit('route failed')
                return
            if args.screenshot and not window.grabWindow().save(args.screenshot):
                request_exit('screenshot failed')
                return
            bridge.clearRoute()
            bridge.addRoutePoint(-1.0, -0.5)
            bridge.startPatrol()
            cancel_at[0] = time.monotonic() + 1.5
            stage[0] = 'cancel'
        elif stage[0] == 'cancel' and time.monotonic() >= cancel_at[0]:
            bridge.cancel()
            stage[0] = 'stopping'
        elif stage[0] == 'stopping' and not bridge.busy:
            report = bridge.routeReport
            print('PATROL_GUI cancel=' + json.dumps(report, ensure_ascii=False), flush=True)
            result[0] = 0 if report['state'] == 'cancelled' and report['can_handoff'] else 1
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
        if not bridge.requestClose():
            exiting[0] = True
            print('PATROL_GUI waiting for navigation stop confirmation', flush=True)
            report_status(force=True)
            while bridge.busy:
                app.processEvents()
                handle_signal()
                report_status()
                time.sleep(0.01)
        for sig, handler in previous_handlers.items():
            signal.signal(sig, handler)
        sip.delete(engine)
        bridge.close()
        rclpy.shutdown()
    return result[0]


if __name__ == '__main__':
    sys.exit(main())
