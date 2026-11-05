#!/usr/bin/env python3
"""QML console for the synthetic ROS perception pipeline (Ubuntu desktop)."""
import argparse
import os
from pathlib import Path
import queue
import signal
import subprocess
import sys
import threading
import time
import uuid

from PyQt5.QtCore import QObject, QTimer, QUrl, pyqtProperty, pyqtSignal, pyqtSlot
from PyQt5.QtGui import QGuiApplication
from PyQt5.QtQml import QQmlApplicationEngine
from PyQt5.QtQuick import QQuickWindow
from PyQt5 import sip
from ament_index_python.packages import get_package_prefix, get_package_share_directory
import rclpy
from rclpy.signals import SignalHandlerOptions
from obstacle_perception_interfaces.msg import ObstacleArray
from gui_change_replay import ReplayController
from gui_navigation import NavigationController


class Console(QObject):
    changed = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.share = Path(get_package_share_directory('obstacle_perception'))
        self.bin = Path(get_package_prefix('obstacle_perception')) / 'lib/obstacle_perception'
        self.processes = {}
        self.stopping = {}
        self.events = queue.Queue(maxsize=1000)
        self.lines = []
        self.rows = []
        self.last_frame = 0.0
        self.frames = 0
        self.topic_prefix = '/navsense_' + uuid.uuid4().hex[:12]
        topics = ['/synth/points', '/tf', '/tf_static'] + [
            '/obstacle_perception/output/' + name for name in
            ('obstacles', 'markers', 'filtered_cloud', 'ground_cloud', 'nonground_cloud')]
        self.remap_args = ['--ros-args']
        for topic in topics:
            self.remap_args.extend(['-r', f'{topic}:={self.topic_prefix}{topic}'])
        self.node = rclpy.create_node('navsense_console')
        self.node.create_subscription(ObstacleArray, self.topic_prefix + '/obstacle_perception/output/obstacles', self.receive, 10)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(50)

    @pyqtProperty(str, notify=changed)
    def status(self):
        if self.stopping:
            return '正在停止…'
        if time.monotonic() - self.last_frame < 2:
            return '收到实时障碍物数据'
        if self.running:
            return '等待数据 / 数据已断流'
        return '已停止'

    @pyqtProperty(bool, notify=changed)
    def running(self):
        return any(k in self.processes for k in ('感知', '点云'))

    @pyqtProperty(bool, notify=changed)
    def busy(self):
        return bool(self.stopping)

    @pyqtProperty(bool, notify=changed)
    def evaluating(self):
        return '评估' in self.processes

    @pyqtProperty('QVariantList', notify=changed)
    def obstacles(self):
        return self.rows if time.monotonic() - self.last_frame < 2 else []

    @pyqtProperty(int, notify=changed)
    def frameCount(self):
        return self.frames

    @pyqtProperty(str, notify=changed)
    def logs(self):
        return '\n'.join(self.lines)

    def log(self, text):
        self.lines.append(text.rstrip()[:2000])
        self.lines = self.lines[-160:]

    def receive(self, msg):
        if not self.running or self.stopping:
            return
        self.last_frame = time.monotonic()
        self.frames += 1
        self.rows = [dict(id=o.id, x=round(o.centroid.x, 3), y=round(o.centroid.y, 3),
                          distance=round(o.distance, 2), points=o.point_count,
                          dx=o.dimensions.x, dy=o.dimensions.y) for o in msg.obstacles]

    def spawn(self, name, args):
        if name in self.processes or self.stopping:
            return
        try:
            proc = subprocess.Popen(args + self.remap_args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                    start_new_session=True, text=True, encoding='utf-8', errors='replace',
                                    env=dict(os.environ, PYTHONUNBUFFERED='1', RCUTILS_COLORIZED_OUTPUT='0'))
        except OSError as exc:
            self.log(f'{name}启动失败：{exc}')
            return
        self.processes[name] = proc
        self.log(f'{name}已启动')

        def read_output():
            for line in proc.stdout:
                try:
                    self.events.put_nowait(f'[{name}] {line}')
                except queue.Full:
                    pass
            proc.stdout.close()
        threading.Thread(target=read_output, daemon=True).start()

    @pyqtSlot()
    def start(self):
        if self.running or self.stopping:
            return
        self.frames = 0
        self.rows = []
        self.last_frame = 0
        self.spawn('感知', [str(self.bin / 'obstacle_perception_node'), '--ros-args',
                           '--params-file', str(self.share / 'config/params.yaml')])
        if '感知' in self.processes:
            self.spawn('点云', [sys.executable, str(self.bin / 'synth_cloud_pub.py')])
        if '点云' not in self.processes:
            self.stop()
        self.changed.emit()

    @staticmethod
    def send_signal(proc, sig):
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            pass

    @pyqtSlot()
    def stop(self):
        for name, proc in self.processes.items():
            if name not in self.stopping:
                self.send_signal(proc, signal.SIGINT)
                self.stopping[name] = time.monotonic()
        self.rows = []
        self.last_frame = 0
        self.changed.emit()

    @pyqtSlot()
    def evaluate(self):
        if self.running and not self.stopping:
            self.spawn('评估', [sys.executable, str(self.bin / 'eval_accuracy.py'), '--frames', '30'])
            self.eval_started = time.monotonic()

    @pyqtSlot()
    def rviz(self):
        executable = Path(get_package_prefix('rviz2')) / 'lib/rviz2/rviz2'
        self.spawn('RViz', [str(executable), '-d', str(self.share / 'config/obstacle_perception.rviz')])

    def tick(self):
        rclpy.spin_once(self.node, timeout_sec=0)
        for _ in range(200):
            try:
                self.log(self.events.get_nowait())
            except queue.Empty:
                break
        for name, proc in list(self.processes.items()):
            code = proc.poll()
            if code is not None:
                expected = name in self.stopping
                del self.processes[name]
                self.stopping.pop(name, None)
                self.log(f'{name}已退出（{code}）')
                if name in ('感知', '点云') and not expected:
                    self.log('感知链路中断，停止关联进程。')
                    self.stop()
            elif name in self.stopping and time.monotonic() - self.stopping[name] > 3:
                self.send_signal(proc, signal.SIGKILL)
            elif name == '评估' and time.monotonic() - self.eval_started > 40:
                self.log('评估超时，未完成 30 帧采集。')
                self.send_signal(proc, signal.SIGINT)
                self.stopping[name] = time.monotonic()
        self.changed.emit()

    def close(self):
        self.timer.stop()
        self.stop()
        deadline = time.monotonic() + 3
        for proc in self.processes.values():
            try:
                proc.wait(timeout=max(0, deadline - time.monotonic()))
            except subprocess.TimeoutExpired:
                self.send_signal(proc, signal.SIGKILL)
                proc.wait()
        self.processes.clear()
        self.node.destroy_node()


def run_system_window(*, inspection=False):
    """Run one desktop window and let its controller confirm a safe exit."""
    from PyQt5.QtCore import QEvent
    from gui_workbench import WorkbenchController
    app = QGuiApplication([sys.argv[0]])
    app.setQuitOnLastWindowClosed(False)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    bridge = NavigationController() if inspection else WorkbenchController()
    engine = QQmlApplicationEngine()
    engine.rootContext().setContextProperty('navigationBridge' if inspection else 'workbenchBridge', bridge)
    if not inspection:
        engine.warnings.connect(bridge.note_qml_warnings)
    share = Path(get_package_share_directory('obstacle_perception'))
    filename = 'NavigationWindow.qml' if inspection else 'RobotWorkbench.qml'
    engine.load(QUrl.fromLocalFile(str(share / 'qml' / filename)))
    if not engine.rootObjects():
        bridge.close()
        rclpy.shutdown()
        return 1
    window = engine.rootObjects()[0]
    exit_requested = [False]

    def request_exit():
        if bridge.requestClose():
            app.quit()

    class CloseGuard(QObject):
        def eventFilter(self, watched, event):
            if event.type() == QEvent.Close:
                event.ignore()
                if not inspection and bridge.mappingState == 'mapping' and not bridge.busy:
                    window.confirmWorkbenchClose()
                    return True
                request_exit()
                return True
            return super().eventFilter(watched, event)

    guard = CloseGuard(window)
    window.installEventFilter(guard)
    bridge.quitReady.connect(app.quit)
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: exit_requested.__setitem__(0, True))
    timer = QTimer()
    timer.timeout.connect(lambda: request_exit() if exit_requested[0] else None)
    timer.start(100)
    window.show()
    previous_hook = sys.excepthook
    def capture_exception(kind, value, tb):
        # PyQt sends uncaught slot exceptions here, outside the caller of exec_().
        try:
            bridge.record_crash(kind, value, tb)
        finally:
            previous_hook(kind, value, tb)
            app.exit(1)
    if not inspection:
        sys.excepthook = capture_exception
    try:
        return app.exec_()
    finally:
        sys.excepthook = previous_hook
        timer.stop()
        while not bridge.requestClose():
            app.processEvents()
            time.sleep(0.01)
        sip.delete(engine)
        bridge.close()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(
        description='Open the mapping workbench. Use --inspection for the inspection window.')
    parser.add_argument('--smoke-test', action='store_true', help='Load QML, collect real ROS frames, stop and exit')
    parser.add_argument('--screenshot', help='Save the smoke-test window to a PNG file')
    parser.add_argument('--replay-smoke-test', action='store_true', help='Verify the change replay QML window')
    window_mode = parser.add_mutually_exclusive_group()
    window_mode.add_argument('--inspection', '--system', action='store_true',
                             help='Open the inspection window for a known-map simulation')
    window_mode.add_argument('--tools', action='store_true',
                             help='Open the legacy synthetic perception and replay tool panel')
    args = parser.parse_args()
    os.environ['QT_QUICK_CONTROLS_STYLE'] = 'Material'
    if args.inspection or not (args.tools or args.smoke_test or args.replay_smoke_test):
        if args.smoke_test or args.replay_smoke_test or args.screenshot:
            parser.error('interactive windows do not accept smoke-test or screenshot options')
        return run_system_window(inspection=args.inspection)
    app = QGuiApplication([sys.argv[0]])
    app.setQuitOnLastWindowClosed(False)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    exit_requested = [False]
    def record_exit_signal(*_):
        # Signal handlers can interrupt navigation submission. Defer cancellation
        # to the owner loop instead of reentering the driver mid-dispatch.
        exit_requested[0] = True
    signal.signal(signal.SIGINT, record_exit_signal)
    signal.signal(signal.SIGTERM, record_exit_signal)
    console = Console()
    replay_controller = ReplayController(console.share / 'data/observations')
    navigation_controller = NavigationController()
    navigation_controller.quitReady.connect(app.quit)
    def request_exit(*_):
        if navigation_controller.requestClose():
            app.quit()
    exit_timer = QTimer()
    exit_timer.timeout.connect(lambda: request_exit() if exit_requested[0] else None)
    exit_timer.start(100)
    engine = QQmlApplicationEngine()
    engine.rootContext().setContextProperty('consoleBridge', console)
    engine.rootContext().setContextProperty('replayBridge', replay_controller)
    engine.rootContext().setContextProperty('navigationBridge', navigation_controller)
    engine.load(QUrl.fromLocalFile(str(console.share / 'qml/Main.qml')))
    if not engine.rootObjects():
        navigation_controller.close()
        console.close()
        rclpy.shutdown()
        return 1
    result = [0]
    if args.replay_smoke_test:
        window = engine.rootObjects()[0].findChild(QQuickWindow, 'changeReplayWindow')
        if window is None:
            sip.delete(engine)
            navigation_controller.close()
            console.close()
            rclpy.shutdown()
            return 1
        window.show()
        replay_controller.timer.setInterval(300)
        replay_controller.play()
        def finish_replay():
            try:
                snapshot = replay_controller.snapshot
                result[0] = 0 if snapshot['done'] and any(e['kind'] == 'removed' for e in snapshot['events']) else 1
                if args.screenshot and not window.grabWindow().save(args.screenshot):
                    result[0] = 1
                print(f"REPLAY_GUI_SMOKE frames={snapshot['index']} events={len(snapshot['events'])} result={result[0]}", flush=True)
            except Exception as exc:
                result[0] = 1
                print(f'REPLAY_GUI_SMOKE error={exc}', flush=True)
            finally:
                engine.rootObjects()[0].close()
        QTimer.singleShot(12000, finish_replay)
    if args.smoke_test:
        console.start()
        console.start()  # Repeated clicks must not launch duplicate processes.
        def finish():
            result[0] = 0 if console.frames >= 10 and len(console.obstacles) == 3 else 1
            try:
                if args.screenshot:
                    window = engine.rootObjects()[0]
                    if not isinstance(window, QQuickWindow) or not window.grabWindow().save(args.screenshot):
                        result[0] = 1
                print(f'GUI_SMOKE frames={console.frames} obstacles={len(console.obstacles)} result={result[0]}', flush=True)
            except Exception as exc:
                result[0] = 1
                print(f'GUI_SMOKE error={exc}', flush=True)
            finally:
                app.quit()
        QTimer.singleShot(12000, finish)
    try:
        app.exec_()
    finally:
        exit_timer.stop()
        replay_controller.pause()
        if not navigation_controller.requestClose():
            print('等待导航停止确认后退出……', flush=True)
            while navigation_controller.busy:
                app.processEvents()
                time.sleep(0.01)
        sip.delete(engine)
        navigation_controller.close()
        console.close()
        if rclpy.ok():
            rclpy.shutdown()
    return result[0]


if __name__ == '__main__':
    sys.exit(main())
