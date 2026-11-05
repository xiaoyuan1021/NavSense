#!/usr/bin/env python3
"""Opt-in Ubuntu check of the mapping workbench, its Gazebo session and map files.

Run from a sourced workspace, with a graphical display and a free ROS domain.
The workbench starts and stops its own simulator. The saved map is retained.
"""
import argparse
from array import array
import hashlib
import json
import math
import os
from pathlib import Path
import re
import signal
import sys
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from PyQt5 import sip
from PyQt5.QtCore import QEvent, QObject, QPointF, Qt, QUrl
from PyQt5.QtGui import QGuiApplication, QImage
from PyQt5.QtQml import QQmlApplicationEngine
from PyQt5.QtQuick import QQuickWindow
from PyQt5.QtTest import QTest
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from gui_workbench import WorkbenchController, yaw


def positive(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError('expected positive finite seconds')
    return number


def grid_evidence(grid):
    cells = array('b', grid['data'])
    return dict(width=grid['width'], height=grid['height'],
                cells_sha256=hashlib.sha256(cells).hexdigest())


def dialog_paint_evidence(window, image, dialog, cancel_button):
    background = dialog.property('background')
    content = dialog.property('contentItem')
    body = next((item for item in content.childItems() if item.property('text') is not None), None)
    if image.isNull() or background is None or body is None or cancel_button is None:
        raise RuntimeError('could not inspect the rendered dialog panel')
    # Qt Quick positions are logical units. QImage.pixelColor uses raw pixels;
    # derive both scales from the captured image to include fractional DPR.
    scale_x, scale_y = image.width()/window.width(), image.height()/window.height()
    result = {'capture_size': [image.width(), image.height()], 'scale': [scale_x, scale_y], 'samples': {}}
    for name, item in (('beside_body', body), ('beside_buttons', cancel_button)):
        y = item.mapToItem(background, QPointF(0, item.height()/2)).y()
        if not 0 < y < background.height():
            raise RuntimeError(f'{name} lies outside the dialog background')
        scene = background.mapToScene(QPointF(8, y))  # Blank left padding, away from text, border and corners.
        x_px, y_px = math.floor(scene.x()*scale_x), math.floor(scene.y()*scale_y)
        if not (0 <= x_px < image.width() and 0 <= y_px < image.height()):
            raise RuntimeError(f'{name} lies outside the captured window')
        color = image.pixelColor(x_px, y_px)
        result['samples'][name] = {'pixel': [x_px, y_px], 'rgb': [color.red(), color.green(), color.blue()]}
    return result


def check_map_files(yaml_path, expected_resolution):
    metadata = yaml.safe_load(yaml_path.read_text(encoding='utf-8'))
    resolution = float(metadata['resolution'])
    if not math.isclose(resolution, expected_resolution, rel_tol=1e-5):
        raise ValueError('saved map resolution differs from the live occupancy grid')
    origin = metadata['origin']
    if len(origin) != 3 or not all(math.isfinite(float(v)) for v in origin):
        raise ValueError('invalid saved map origin')
    pgm_path = (yaml_path.parent / metadata['image']).resolve()
    if pgm_path.parent != yaml_path.resolve().parent or pgm_path.suffix.lower() != '.pgm':
        raise ValueError('saved YAML does not reference its own PGM')
    image = QImage(str(pgm_path))
    if image.isNull() or image.width() < 2 or image.height() < 2:
        raise ValueError('PGM image could not be decoded')
    gray = image.convertToFormat(QImage.Format_Grayscale8)
    pixels = gray.constBits().asstring(gray.byteCount())
    stride, width = gray.bytesPerLine(), gray.width()
    # Ignore scanline padding. Require actual free and occupied map pixels.
    levels = set()
    for row in range(gray.height()):
        levels.update(pixels[row*stride:row*stride + width])
    if min(levels) > 20 or max(levels) < 250:
        raise ValueError('saved PGM lacks free or occupied cells')
    return dict(yaml=str(yaml_path), pgm=str(pgm_path), width=width,
                height=gray.height(), resolution=resolution, pixel_values=sorted(levels))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=positive, default=250, help='run deadline in wall seconds, excluding cleanup')
    parser.add_argument('--drive-timeout', type=positive, default=25, help='maximum wall seconds per held direction')
    parser.add_argument('--output', type=Path, default=Path('/tmp/navsense-mapping-workbench.json'))
    parser.add_argument('--screenshot', type=Path, default=Path('/tmp/navsense-mapping-workbench.png'))
    parser.add_argument('--dialog-screenshot', type=Path, help='also save the open end-mapping dialog')
    args = parser.parse_args()
    os.environ.setdefault('QT_QUICK_CONTROLS_STYLE', 'Material')
    app = QGuiApplication([sys.argv[0]])
    app.setQuitOnLastWindowClosed(False)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    bridge, engine = WorkbenchController(), QQmlApplicationEngine()
    engine.rootContext().setContextProperty('workbenchBridge', bridge)
    started = time.monotonic()
    deadline = started + args.duration
    report = {'result': 1, 'stage': 'load', 'map_updated_after_motion': False}
    pending_signal = []
    command = {'positive': 0, 'forward': 0, 'zero': 0}
    odom = {'count': 0}
    session_process = None
    held_point = None
    window = None
    user_closed = []
    previous_handlers = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
    for sig in previous_handlers:
        signal.signal(sig, lambda signum, _frame: pending_signal.append(signum))

    def receive_odom(msg):
        pose, speed = msg.pose.pose, msg.twist.twist
        odom.update(count=odom['count'] + 1, yaw=yaw(msg.pose.pose.orientation),
                    x=pose.position.x, y=pose.position.y, angular=speed.angular.z,
                    linear=math.hypot(speed.linear.x, speed.linear.y), received=time.monotonic())

    def receive_command(msg):
        if msg.angular.z > .01:
            command['positive'] += 1
        if msg.linear.x > .01:
            command['forward'] += 1
        if abs(msg.angular.z) < .001 and abs(msg.linear.x) < .001:
            command['zero'] += 1

    def wait_for(stage, condition, until=None):
        report['stage'] = stage
        print(f'MAPPING_GUI {stage}: {bridge.status}', flush=True)
        last_progress = time.monotonic()
        limit = min(deadline, until) if until is not None else deadline
        while True:
            app.processEvents()
            if pending_signal:
                raise RuntimeError(signal.Signals(pending_signal[0]).name)
            if user_closed:
                raise RuntimeError('window closed during check')
            if bridge.mappingState == 'error':
                raise RuntimeError(bridge.status)
            if condition():
                return
            now = time.monotonic()
            if held_point is not None and (not bridge.canDrive or now-odom['received'] > 3):
                raise RuntimeError(f'{stage}: lost drive readiness or fresh odometry')
            if now >= limit:
                raise TimeoutError(f'{stage}: {bridge.status}')
            if now-last_progress > 10:
                print(f'MAPPING_GUI {stage}: {bridge.mappingState} / {bridge.status}', flush=True)
                last_progress = now
            time.sleep(.01)

    def visual_item(name):
        # Repeater delegates can have a different QObject and visual parent.
        stack = [window.contentItem()]
        while stack:
            item = stack.pop()
            if item.objectName() == name:
                return item
            stack.extend(item.childItems())
        return None

    def ui_state(name):
        item = visual_item(name)
        return dict(control=name, found=item is not None,
                    visible=item.isVisible() if item is not None else None,
                    enabled=item.isEnabled() if item is not None else None,
                    window_active=window.isActive(), exposed=window.isExposed(),
                    mapping=bridge.mappingState, can_drive=bridge.canDrive, busy=bridge.busy)

    def reveal_control(item):
        # QQuickItem.isVisible() can be true outside a ScrollView's clipped
        # viewport. Move its real Flickable, then compute the mouse position.
        ancestor = item.parentItem()
        while ancestor is not None:
            if ancestor.property('contentY') is not None and ancestor.property('contentHeight') is not None:
                for _ in range(3):
                    top = item.mapToItem(ancestor, QPointF(0, 0)).y()
                    bottom = top + item.height()
                    height = ancestor.height()
                    offset = min(0, top-6) if top < 6 else max(0, bottom-height+6)
                    if abs(offset) < .5:
                        break
                    first = float(ancestor.property('originY') or 0)
                    last = first + max(0, ancestor.property('contentHeight') - height)
                    position = max(first, min(last, ancestor.property('contentY') + offset))
                    ancestor.setProperty('contentY', position)
                    QTest.qWait(25)
                center = item.mapToItem(ancestor, QPointF(item.width()/2, item.height()/2))
                if not 0 <= center.y() < ancestor.height():
                    raise RuntimeError(f'{item.objectName()} remained outside its scroll viewport')
            ancestor = ancestor.parentItem()

    def button_point(name):
        item = visual_item(name)
        if item is None:
            reason = 'not found in QQuickItem visual tree'
        elif not window.isActive():
            reason = 'window is not active'
        elif not item.isVisible():
            reason = 'control is hidden'
        elif not item.isEnabled():
            reason = 'control is disabled'
        else:
            reason = ''
        if reason:
            raise RuntimeError(f'{name}: {reason}: {json.dumps(ui_state(name))}')
        reveal_control(item)
        point = item.mapToScene(QPointF(item.width()/2, item.height()/2)).toPoint()
        if not (0 <= point.x() < window.width() and 0 <= point.y() < window.height()):
            raise RuntimeError(f'GUI control outside the window: {name}')
        return point

    def click(name):
        QTest.mouseClick(window, Qt.LeftButton, Qt.NoModifier, button_point(name))

    def release_and_check(stage):
        nonlocal held_point
        zeros_before, odom_before = command['zero'], odom['count']
        QTest.mouseRelease(window, Qt.LeftButton, Qt.NoModifier, held_point)
        held_point = None
        wait_for(stage, lambda: command['zero'] > zeros_before and odom['count'] > odom_before
                 and odom['linear'] < .02 and abs(odom['angular']) < .03, time.monotonic()+15)
        report[stage] = True

    def capture_screenshot(phase):
        args.screenshot.parent.mkdir(parents=True, exist_ok=True)
        if not window.grabWindow().save(str(args.screenshot)):
            raise OSError('screenshot failed: ' + str(args.screenshot))
        report.update(screenshot=str(args.screenshot), screenshot_phase=phase)

    try:
        bridge.node.create_subscription(Odometry, '/odom', receive_odom, qos_profile_sensor_data)
        bridge.node.create_subscription(Twist, '/cmd_vel', receive_command, qos_profile_sensor_data)
        qml_path = Path(get_package_share_directory('obstacle_perception')) / 'qml/RobotWorkbench.qml'
        engine.load(QUrl.fromLocalFile(str(qml_path)))
        if not engine.rootObjects() or not isinstance(engine.rootObjects()[0], QQuickWindow):
            raise RuntimeError('RobotWorkbench.qml failed to create a window')
        window = engine.rootObjects()[0]
        class Guard(QObject):
            def eventFilter(self, watched, event):
                if event.type() == QEvent.Close:
                    event.ignore()
                    user_closed.append(True)
                    return True
                return super().eventFilter(watched, event)
        guard = Guard(window)
        window.installEventFilter(guard)
        window.resize(1100, 760)
        window.show()
        window.requestActivate()
        wait_for('window_ready', lambda: window.isExposed() and window.isActive())
        click('startMappingButton')
        wait_for('laser_mapping', lambda: bridge.mappingState == 'mapping' and bridge.canDrive
                 and bridge.canSave and bridge.mapData and bridge.pose['valid'] and odom['count'] > 0)
        session_process = bridge._process
        report['session_pid'] = session_process.pid
        report['live_map'] = {key: bridge.mapData[key] for key in ('width', 'height', 'resolution')}
        window.requestActivate()
        wait_for('control_focus', window.isActive, time.monotonic()+5)
        before_grid = grid_evidence(bridge.mapData)
        map_motion = {'before': before_grid, 'after': before_grid, 'received_updates': 0}
        report['map_motion_evidence'] = map_motion
        def observe_grid():
            if bridge.mapData:
                map_motion['after'] = grid_evidence(bridge.mapData)
                map_motion['received_updates'] += 1
        bridge.mapChanged.connect(observe_grid)
        start_yaw = odom['yaw']
        held_point = button_point('drive-left')
        QTest.mousePress(window, Qt.LeftButton, Qt.NoModifier, held_point)
        def turn_angle():
            return math.atan2(math.sin(odom['yaw']-start_yaw), math.cos(odom['yaw']-start_yaw))
        wait_for('turning', lambda: command['positive'] > 0 and turn_angle() >= .45,
                 time.monotonic() + args.drive_timeout)
        report['turn_radians'] = turn_angle()
        release_and_check('turn_stop_confirmed')

        start_x, start_y, heading = odom['x'], odom['y'], odom['yaw']
        map_motion['before_forward'] = map_motion['after']
        forward_commands = command['forward']
        held_point = button_point('drive-forward')
        QTest.mousePress(window, Qt.LeftButton, Qt.NoModifier, held_point)
        def forward_progress():
            return (odom['x']-start_x)*math.cos(heading) + (odom['y']-start_y)*math.sin(heading)
        wait_for('exploring_forward', lambda: command['forward'] > forward_commands and forward_progress() >= .30,
                 time.monotonic()+args.drive_timeout)
        release_and_check('forward_stop_confirmed')
        report['forward_distance_m'] = math.hypot(odom['x']-start_x, odom['y']-start_y)
        report['forward_projection_m'] = forward_progress()
        report['forward_odom_xy'] = {'before': [start_x, start_y], 'after': [odom['x'], odom['y']]}
        report['command_counts'] = dict(command)
        wait_for('map_update_after_motion', lambda: map_motion['after'] != before_grid
                 and map_motion['after'] != map_motion['before_forward'],
                 time.monotonic()+20)
        report['map_updated_after_motion'] = True
        bridge.mapChanged.disconnect(observe_grid)
        name_field = visual_item('mapNameInput')
        name_field.setProperty('text', 'workbench-check')
        click('saveMapButton')
        wait_for('saving_map', lambda: bool(bridge.savedMapPath), time.monotonic()+40)
        report['map'] = check_map_files(Path(bridge.savedMapPath), bridge.mapData['resolution'])
        capture_screenshot('map_saved')

        session_id, directory = bridge.diagnosticsSessionId, bridge.diagnosticsPath
        report.update(session_id=session_id, diagnostics_dir=directory, diagnostics_clipboard_verified=False)
        if not session_id or not directory or not Path(directory).is_dir() or Path(directory).name != session_id:
            raise RuntimeError('active mapping session did not produce a diagnostics ID and folder')
        click('toggleLogsButton')
        wait_for('diagnostics_actions', lambda: visual_item('copyDiagnosticsButton').isVisible()
                 and visual_item('openDiagnosticsFolderButton').isEnabled(), time.monotonic()+5)
        click('copyDiagnosticsButton')
        id_value = re.compile(r'(?<![\w./-])' + re.escape(session_id) + r'(?![\w./-])')
        def copied_current_session():
            lines = app.clipboard().text().splitlines()
            has_id = any(('session_id' in line or line.startswith('建图会话')) and id_value.search(line)
                         for line in lines)
            has_folder = any(line.split(maxsplit=1) == ['诊断目录', directory] for line in lines)
            return has_id and has_folder
        wait_for('diagnostics_clipboard', copied_current_session, time.monotonic()+5)
        report['diagnostics_clipboard_verified'] = True
        click('toggleLogsButton')
        wait_for('diagnostics_collapsed', lambda: not window.property('logsExpanded'), time.monotonic()+5)
        dialog = window.findChild(QObject, 'endMappingDialog')
        def open_end_dialog():
            click('stopMappingButton')
            wait_for('end_dialog', lambda: dialog is not None and dialog.property('opened')
                     and visual_item('confirmStopMappingButton') is not None, time.monotonic()+8)
        open_end_dialog()
        panel_image = window.grabWindow()
        if args.dialog_screenshot:
            args.dialog_screenshot.parent.mkdir(parents=True, exist_ok=True)
            if not panel_image.save(str(args.dialog_screenshot)):
                raise OSError('dialog screenshot failed: ' + str(args.dialog_screenshot))
            report['dialog_screenshot'] = str(args.dialog_screenshot)
        paint = dialog_paint_evidence(window, panel_image, dialog, visual_item('returnWorkbenchButton'))
        report['dialog_paint'] = paint
        if any(sample['rgb'] != [255, 255, 255] for sample in paint['samples'].values()):
            raise RuntimeError(f'dialog body or buttons are on the dim overlay: {paint["samples"]}')
        click('returnWorkbenchButton')
        wait_for('return_to_mapping', lambda: not dialog.property('visible') and bridge.mappingState == 'mapping'
                 and bridge.canDrive and session_process.poll() is None, time.monotonic()+8)
        report['dialog_cancel_kept_mapping'] = True
        open_end_dialog()
        click('confirmStopMappingButton')
        wait_for('session_stop', lambda: bridge.mappingState == 'idle' and session_process.poll() is not None)
        if session_process.returncode != 0:
            raise RuntimeError(f'session supervisor exited with {session_process.returncode}')
        report.update(result=0, stage='completed')
    except Exception as exc:
        report['error'] = f'{type(exc).__name__}: {exc}'
        if window is not None:
            report['ui_at_failure'] = ui_state('drive-left')
            try:
                capture_screenshot('failed_' + report['stage'])
            except Exception as capture_error:
                report['screenshot_error'] = str(capture_error)
    finally:
        if held_point is not None:
            QTest.mouseRelease(window, Qt.LeftButton, Qt.NoModifier, held_point)
        bridge.stopDrive()
        session_process = session_process or bridge._process
        # Keep the ROS/Qt event loop alive until the real owner confirms its
        # stop, including on timeout or SIGINT. It owns the child process group.
        while not bridge.requestClose():
            app.processEvents()
            time.sleep(.02)
        report.update(status=bridge.status, log=bridge.logPath,
                      cleanup_confirmed=session_process is None or session_process.poll() is not None,
                      elapsed_s=round(time.monotonic()-started, 2))
        sip.delete(engine)
        bridge.close()
        rclpy.shutdown()
        for sig, previous in previous_handlers.items():
            signal.signal(sig, previous)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
    print('MAPPING_GUI ' + json.dumps(report, ensure_ascii=False), flush=True)
    return report['result']


if __name__ == '__main__':
    sys.exit(main())
