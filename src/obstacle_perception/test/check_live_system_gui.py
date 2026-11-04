#!/usr/bin/env python3
"""Opt-in: operate real Gazebo geometry, reference patrol and change patrol.

Moves the simulated robot and changes only navsense_demo_* entities. No fake
navigation results or observations enter this test. Run after the simulator.
"""
import argparse
import json
import math
import os
from pathlib import Path
import re
import signal
import sys
import time

from PyQt5 import sip
from PyQt5.QtCore import QTimer, QUrl
from PyQt5.QtGui import QGuiApplication
from PyQt5.QtQuick import QQuickWindow
from PyQt5.QtQml import QQmlApplicationEngine
from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.signals import SignalHandlerOptions

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from gui_navigation import NavigationController
from check_patrol_gui import CloseGuard


def positive_duration(value):
    seconds = float(value)
    if not math.isfinite(seconds) or seconds <= 0:
        raise argparse.ArgumentTypeError('duration must be a positive finite number of wall seconds')
    return seconds


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', default='/tmp/navsense-live-system.json')
    parser.add_argument('--screenshot')
    parser.add_argument('--duration', type=positive_duration, default=420,
                        help='wall-clock run deadline in seconds, default 420; cancellation still waits for stop confirmation')
    args = parser.parse_args()
    os.environ['QT_QUICK_CONTROLS_STYLE'] = 'Material'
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
    stage, result, exiting, stop_signal = ['ready'], [1], [False], [False]
    started, last_report, artifacts = time.monotonic(), [0.0], {}
    last_stage, screenshot_index = [None], [0]

    def artifact_error(kind, exc):
        # Preserve the original exit reason and continue navigation cleanup.
        result[0] = 1
        error = dict(kind=kind, detail=str(exc))
        artifacts.setdefault('artifact_errors', []).append(error)
        try:
            print('LIVE_SYSTEM artifact_error=' + json.dumps(error, ensure_ascii=False), flush=True)
        except OSError:
            pass

    def screenshot(label):
        if not args.screenshot:
            return
        screenshot_index[0] += 1
        try:
            target = Path(args.screenshot)
            target.parent.mkdir(parents=True, exist_ok=True)
            safe_label = re.sub(r'[^a-zA-Z0-9_-]+', '_', label)[:80]
            snapshot = target.with_name(f'{target.stem}-{screenshot_index[0]:02d}-{safe_label}'
                                        + (target.suffix or '.png'))
            image = window.grabWindow()
            for path in (snapshot, target):
                if not image.save(str(path), None if path.suffix else 'PNG'):
                    raise OSError(f'could not save screenshot: {path}')
            artifacts.setdefault('screenshots', []).append(dict(stage=label, path=str(snapshot)))
            print('LIVE_SYSTEM screenshot=' + str(snapshot), flush=True)
        except Exception as exc:
            artifact_error('screenshot', exc)

    def request_exit(reason):
        if not exiting[0]:
            print('LIVE_SYSTEM exit=' + reason, flush=True)
            exiting[0] = True
            artifacts['exit_reason'] = reason
            screenshot('exit-' + reason)
        if bridge.requestClose():
            app.quit()
    guard = CloseGuard(window, request_exit)
    window.installEventFilter(guard)
    bridge.quitReady.connect(app.quit)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop_signal.__setitem__(0, True))
    window.show()

    def advance():
        now = time.monotonic()
        stats = bridge.observationStats
        if now-last_report[0] >= 10:
            print('LIVE_SYSTEM progress=' + json.dumps(dict(stage=stage[0], status=bridge.status,
                system=bridge.systemPhase, reason=bridge.systemReport['reason'],
                observations=stats, scene=bridge.sceneReport), ensure_ascii=False), flush=True)
            last_report[0] = now
        if exiting[0]:
            return
        if stop_signal[0] or now-started >= args.duration:
            request_exit('signal' if stop_signal[0] else 'timeout')
            return
        if stage[0] == 'ready' and bridge.mapData and not bridge.busy:
            bridge.applyScene('baseline')
            stage[0] = 'scene_baseline'
        elif stage[0] in ('scene_baseline', 'scene_moved') and not bridge.sceneBusy:
            if bridge.sceneReport['error']:
                request_exit('scene_failed')
            elif bridge.ready and stats['fresh'] and stats['localization_ok']:
                if stage[0] == 'scene_baseline':
                    bridge.addExampleRoute()
                    bridge.collectReference()
                    if bridge.systemActive:
                        stage[0] = 'reference'
                else:
                    bridge.startChangePatrol()
                    if bridge.systemActive:
                        stage[0] = 'changes'
        elif stage[0] == 'reference' and not bridge.busy:
            artifacts['reference'] = bridge.systemReport
            if not bridge.referenceReady or bridge.systemReport['stage'] != 'reference_ready':
                request_exit('reference_failed')
                return
            bridge.applyScene('moved')
            stage[0] = 'scene_moved'
        elif stage[0] == 'changes' and not bridge.busy:
            artifacts['changes'] = bridge.systemReport
            events = bridge.systemReport['events']
            passed = bridge.systemReport['stage'] == 'completed' and any(e['kind'] == 'moved' for e in events)
            result[0] = 0 if passed and not artifacts.get('artifact_errors') else 1
            request_exit('check_finished')

    def tick():
        try:
            advance()
        finally:
            current = (stage[0], bridge.systemReport['stage'])
            if current != last_stage[0]:
                last_stage[0] = current
                screenshot('stage-' + '-'.join(current))
    timer = QTimer()
    timer.timeout.connect(tick)
    timer.start(200)
    try:
        app.exec_()
    finally:
        timer.stop()
        if not bridge.requestClose():
            while bridge.busy:
                app.processEvents()
                time.sleep(0.01)
        screenshot('finished-' + stage[0])
        artifacts.update(result=result[0], stage=stage[0], system=bridge.systemReport,
                         observations=bridge.observationStats, scene=bridge.sceneReport)
        try:
            output = Path(args.output)
            output.parent.mkdir(parents=True, exist_ok=True)
            output.write_text(json.dumps(artifacts, ensure_ascii=False, indent=2), encoding='utf-8')
        except Exception as exc:
            artifact_error('report', exc)
        print('LIVE_SYSTEM result=' + str(result[0]) + ' report=' + args.output, flush=True)
        sip.delete(engine)
        bridge.close()
        rclpy.shutdown()
    return result[0]


if __name__ == '__main__':
    raise SystemExit(main())
