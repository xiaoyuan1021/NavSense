"""Qt bridge for one manually driven Gazebo SLAM session."""
import hashlib
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import traceback
import uuid

from PyQt5.QtCore import QObject, QTimer, QUrl, pyqtProperty, pyqtSignal, pyqtSlot
from PyQt5.QtGui import QDesktopServices, QGuiApplication
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener, TransformException

from runtime_journal import RuntimeJournal
from slam_map_store import SlamMapSaver
from workbench_diagnostics import diagnostic_summary, find_latest_session
from workbench_ros_diagnostics import WorkbenchRosDiagnostics


def workspace_path():
    if os.environ.get('NAVSENSE_WORKSPACE'):
        return Path(os.environ['NAVSENSE_WORKSPACE'])
    prefix = Path(get_package_prefix('obstacle_perception'))
    return next((p for p in prefix.parents if (p / 'scripts/mapping_session.py').is_file()), prefix)


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class WorkbenchController(QObject):
    changed = pyqtSignal()
    mapChanged = pyqtSignal()
    poseChanged = pyqtSignal()
    logsChanged = pyqtSignal()
    quitReady = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.journal = RuntimeJournal()
        self._attempt = None
        self._recording = False
        self._previous_session = find_latest_session(Path(self.journal.path).parent if self.journal.path else None)
        self.workspace = workspace_path()
        self.node = rclpy.create_node('navsense_workbench_' + uuid.uuid4().hex[:8],
                                      parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self.node)
        self.publisher = self.node.create_publisher(Twist, '/navsense/manual_cmd_vel', 1)
        self.node.create_subscription(OccupancyGrid, '/map', self.receive_map,
                                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.node.create_subscription(LaserScan, '/scan', self.receive_scan, qos_profile_sensor_data)
        self.saver = SlamMapSaver(self.node)
        self.sensors = WorkbenchRosDiagnostics(self.node)
        self._scan_count = self._maps_received = self._grid_changes = 0
        self._grid_crc = None
        self._tf_error = ''
        self._stop_sample = None
        self._next_health = 0.
        self._qml_warnings = set()
        self._map, self._pose, self._trail = {}, {'valid': False}, []
        self._state, self._status, self._saved = 'idle', '', ''
        self._drive_ready = self._save_ready = self._saving = False
        self._driving = ''
        self._last_scan = self._last_pose = self._last_held = 0.
        self._process, self._raw_log, self._failure = None, None, ''
        self._discovery_settle_until = 0.
        self._closing = False
        self._opened = time.monotonic()
        self._record('工作台', '准备就绪，可以开始建图。')
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(200)

    def _record(self, module, message, level='info', *, detail='', stage='', **fields):
        self.journal.append(module, f'{message} {detail}' if detail else message, level)
        if self._recording:
            self._attempt.record(stage or module, message, level=level, module=module, detail=detail, **fields)
        self._status = message
        self.logsChanged.emit()
        self.changed.emit()

    @pyqtProperty(str, notify=changed)
    def status(self): return self._status

    @pyqtProperty(str, notify=changed)
    def mappingState(self): return self._state

    @pyqtProperty(bool, notify=changed)
    def canDrive(self): return self._state == 'mapping' and self._drive_ready and not self._saving

    @pyqtProperty(bool, notify=changed)
    def canSave(self): return self._state == 'mapping' and self._save_ready and not self._saving

    @pyqtProperty(bool, notify=changed)
    def busy(self): return self._saving or self._state == 'stopping'

    @pyqtProperty(str, notify=changed)
    def savedMapPath(self): return self._saved

    @pyqtProperty('QVariantMap', notify=mapChanged)
    def mapData(self): return self._map

    @pyqtProperty('QVariantMap', notify=poseChanged)
    def pose(self): return self._pose

    @pyqtProperty('QVariantList', notify=poseChanged)
    def trail(self): return self._trail

    @pyqtProperty(str, notify=logsChanged)
    def logPath(self): return self.journal.path

    @pyqtProperty(str, notify=logsChanged)
    def diagnosticsPath(self):
        directory = self._attempt.directory if self._attempt else self._previous_session
        return str(directory) if directory else ''

    @pyqtProperty(str, notify=logsChanged)
    def diagnosticsSessionId(self):
        return self._attempt.session_id if self._attempt else Path(self.diagnosticsPath).name

    @pyqtSlot()
    def copyDiagnostics(self):
        if self.diagnosticsPath:
            QGuiApplication.clipboard().setText(diagnostic_summary(Path(self.diagnosticsPath)))

    @pyqtSlot()
    def openDiagnosticsFolder(self):
        if self.diagnosticsPath:
            self._open_folder(Path(self.diagnosticsPath) / 'events.jsonl')

    @pyqtProperty('QStringList', notify=logsChanged)
    def logs(self):
        entries = [f"{e['time']}  [{e['level_label']}] {e['module']} · {e['message']}"
                   for e in reversed(self.journal.recent())]
        if self.journal.storage_error:
            entries.append(self.journal.storage_error)
        if self._attempt and self._attempt.storage_error:
            entries.append(self._attempt.storage_error)
        return entries

    @pyqtSlot()
    def openLogFolder(self): self._open_folder(self.journal.path)

    @pyqtSlot()
    def openMapFolder(self): self._open_folder(self._saved)

    def _open_folder(self, filename):
        if filename and not QDesktopServices.openUrl(QUrl.fromLocalFile(str(Path(filename).parent))):
            self._record('工作台', '文件管理器未打开，可复制路径查看文件。', 'warning')

    @pyqtSlot()
    def startMapping(self):
        if self._state not in ('idle', 'error') or self._closing:
            return
        self._state, self._failure = 'starting', ''
        self.timer.setInterval(40)
        self._waiting_for_discovery = False
        self._stop_outcome = 'cancelled'
        self._attempt = self.journal.begin_attempt(
            workspace=str(self.workspace), ros_distro=os.getenv('ROS_DISTRO', ''),
            domain=os.getenv('ROS_DOMAIN_ID', '0'), middleware=os.getenv('RMW_IMPLEMENTATION', ''),
            gui_log=os.getenv('NAVSENSE_GUI_LOG', ''), operator_log=self.journal.path,
            ros_node=self.node.get_name(), gui_pid=os.getpid(), python=sys.version.split()[0])
        self._recording = True
        self._record('建图', '正在检查仿真环境…', stage='preflight')
        # Allow DDS time to discover an already running simulator on first open.
        self._start_at = max(time.monotonic(), self._opened + 1.5)

    def _launch(self):
        conflicts = {topic: [e.node_name for e in self.node.get_publishers_info_by_topic(topic)]
                     for topic in ('/scan', '/map', '/clock')}
        if any(conflicts.values()):
            # DDS can advertise the old map for several seconds after our whole
            # Gazebo group has exited. Never start while any publisher remains.
            now = time.monotonic()
            if (now < self._discovery_settle_until and not conflicts['/clock'] and not conflicts['/scan']
                    and all(name == 'slam_toolbox' for name in conflicts['/map'])):
                self._start_at = now + .25
                if not self._waiting_for_discovery:
                    self._waiting_for_discovery = True
                    self._record('建图', '正在等待上一轮地图断开，随后会自动启动。', stage='discovery_settling')
                return
            self._state = 'error'
            self._record('建图', '已有仿真或地图在运行。请先结束另一窗口的建图，或在原仿真终端按 Ctrl+C，再重试。',
                         'warning', stage='preflight_conflict', publishers=conflicts)
            self._finish('rejected')
            return
        script = self.workspace / 'scripts/mapping_session.py'
        try:
            if not script.is_file():
                raise FileNotFoundError('找不到建图启动脚本，请从项目目录运行 scripts/run_system.sh')
            environment = os.environ.copy()
            if self._attempt.raw_log_path:
                stream = self._attempt.raw_log_path.open('ab')
                environment['ROS_LOG_DIR'] = str(self._attempt.directory / 'ros')
            else:
                stream = tempfile.NamedTemporaryFile(prefix='navsense-simulation-', suffix='.log', delete=False)
            with stream as log:
                self._raw_log = Path(log.name)
                self._process = subprocess.Popen([sys.executable, str(script)], cwd=self.workspace,
                    stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                    env=environment)
        except OSError as exc:
            self._state = 'error'
            self._record('建图', f'仿真启动失败。{exc}', 'error', stage='launch_failed', script=str(script))
            self._finish('failed')
            return
        self._map, self._pose, self._trail = {}, {'valid': False}, []
        self._saved = ''
        self._drive_ready = self._save_ready = False
        self._last_scan = 0.
        self._scan_count = self._maps_received = self._grid_changes = 0
        self._grid_crc = self._stop_sample = None
        self._tf_error = ''
        self._next_health = 0.
        self.sensors.start_session()
        self.buffer.clear()
        self.mapChanged.emit()
        self.poseChanged.emit()
        self._deadline = time.monotonic() + 180
        self._record('仿真', '正在启动仿真，等待第一帧激光扫描。', detail=f'原始日志 {self._raw_log}',
                     stage='launch', process_id=self._process.pid, script=str(script))

    def _finish(self, outcome, **fields):
        if self._recording:
            self._attempt.finish(outcome, self._status, **fields)
            self._recording = False
            self.timer.setInterval(200)
            self.logsChanged.emit()

    def note_qml_warnings(self, errors):
        for error in errors:
            message = error.toString()
            if message not in self._qml_warnings and len(self._qml_warnings) < 48:
                self._qml_warnings.add(message)
                self.journal.append('界面', message, 'warning')
                if self._recording:
                    self._attempt.record('qml_warning', message, 'warning')
                self.logsChanged.emit()

    def record_crash(self, exc_type, exc, tb):
        """Persist the traceback before Qt unwinds or the supervisor sees pipe EOF."""
        if not self._recording:
            self._attempt = self.journal.begin_attempt(trigger='gui_exception',
                gui_log=os.getenv('NAVSENSE_GUI_LOG', ''), workspace=str(self.workspace))
            self._recording = True
        self._failure = f'界面异常：{exc_type.__name__}。'
        self._record('工作台', self._failure, 'error', stage='gui_exception',
                     traceback=''.join(traceback.format_exception(exc_type, exc, tb)))
        # A broken Qt callback must not be required for stopping the simulator.
        self.timer.stop()
        if self._process is not None:
            self._process.stdin.close()
            code = self._process.wait()
            self._process = None
        else:
            code = None
        self._state, self._saving, self._driving = 'error', False, ''
        self._finish('failed', returncode=code)

    def _stop(self, reason=''):
        self.stopDrive()
        self._failure = reason
        self._state = 'stopping'
        if self._process is not None and not self._process.stdin.closed:
            self._process.stdin.close()  # EOF tells our session owner to stop its Gazebo group.
        self._record('建图', reason or '正在关闭本次仿真…', 'error' if reason else 'info',
                     stage='stop_requested', window_closing=self._closing)

    @pyqtSlot()
    def stopMapping(self):
        if self._state in ('starting', 'mapping') and not self._saving:
            self._stop()

    def receive_scan(self, msg):
        if self._state in ('starting', 'mapping') and self._process is not None and msg.ranges:
            if not self._last_scan:
                self._record('激光雷达', '收到第一帧扫描，正在生成地图。', stage='first_scan',
                             frame=msg.header.frame_id, beams=len(msg.ranges), range_m=[msg.range_min,msg.range_max])
            self._scan_count += 1
            self._last_scan = time.monotonic()

    def receive_map(self, msg):
        if self._process is None or self._state not in ('starting', 'mapping') or msg.header.frame_id != 'map':
            return
        info = msg.info
        if (not info.width or not info.height or not info.resolution > 0
                or len(msg.data) != info.width * info.height):
            return
        origin = info.origin
        self._maps_received += 1
        # Hash the actual signed cells rather than every publication's stamp.
        digest = hashlib.blake2s(memoryview(msg.data), digest_size=8).hexdigest()
        if digest != self._grid_crc:
            self._grid_changes += 1
            self._grid_crc = digest
        self._map = dict(width=info.width, height=info.height, resolution=info.resolution,
                         origin_x=origin.position.x, origin_y=origin.position.y,
                         origin_yaw=yaw(origin.orientation), data=list(msg.data))
        if self._maps_received == 1:
            self._record('地图', '首张地图已生成，正在确认机器人位置和手动控制。', stage='first_map',
                         width=info.width, height=info.height, resolution=info.resolution)
        self.mapChanged.emit()

    def _update_robot(self, now):
        try:
            tf = self.buffer.lookup_transform('map', 'base_link', Time())
            t, q = tf.transform.translation, tf.transform.rotation
            age = (self.node.get_clock().now() - Time.from_msg(tf.header.stamp)).nanoseconds
            self._pose = dict(x=t.x, y=t.y, yaw=yaw(q), valid=-1e9 <= age < 2e9)
            self._tf_error = '' if self._pose['valid'] else f'TF age {age / 1e9:.2f}s'
            if self._pose['valid'] and (not self._trail or math.dist(self._trail[-1], [t.x, t.y]) > .04):
                self._trail = (self._trail + [[t.x, t.y]])[-1500:]
        except TransformException as exc:
            self._pose = {'valid': False}
            self._tf_error = str(exc)
        self.poseChanged.emit()
        drive = (now - self._last_scan < 3 and self._pose['valid']
                 and self.publisher.get_subscription_count() == 1)
        save = bool(self._map and self.saver.report()['ready'])
        if (drive, save) != (self._drive_ready, self._save_ready):
            drive_changed = drive != self._drive_ready
            self._drive_ready, self._save_ready = drive, save
            if self._driving and not drive:
                self.stopDrive()
            if drive_changed and self._state == 'mapping':
                if drive:
                    self._record('手动控制', '连接已恢复，可以继续探索。')
                else:
                    self._record('手动控制', '激光、位姿或控制连接中断，已暂停手动控制。', 'warning')
            else:
                self.changed.emit()

    @pyqtSlot(str)
    def drive(self, direction):
        velocities = {'forward': (.13, 0.), 'backward': (-.1, 0.),
                      'left': (0., .55), 'right': (0., -.55)}
        if not self.canDrive or direction not in velocities:
            return
        msg = Twist()
        msg.linear.x, msg.angular.z = velocities[direction]
        if self._driving != direction:
            self._verify_stop(time.monotonic(), next_command=True)
            label = {'forward': '前进', 'backward': '后退', 'left': '左转', 'right': '右转'}[direction]
            self._record('手动控制', f'正在{label}，松开按钮即可停车。', stage='drive', direction=direction,
                         linear_x=msg.linear.x, angular_z=msg.angular.z, odom=self.sensors.snapshot()['odom'])
        self._driving, self._last_held = direction, time.monotonic()
        self.publisher.publish(msg)

    @pyqtSlot()
    def stopDrive(self):
        if self._driving:
            self.publisher.publish(Twist())
            self._driving = ''
            odom = self.sensors.snapshot()['odom']
            self._stop_sample = odom['count'], time.monotonic()
            self._record('手动控制', '已发出停车指令。', stage='drive_released', odom=odom)

    @pyqtSlot(str)
    def saveMap(self, name):
        if not self.canSave:
            return
        self.stopDrive()
        self._saving = self.saver.start(name)
        report = self.saver.report()
        self._record('地图', report['message'], 'info' if self._saving else 'error',
                     stage='save_requested' if self._saving else 'save_failed', name=name)

    def _check_save(self):
        self.saver.step()
        report = self.saver.report()
        if report['state'] == 'saving':
            return
        self._saving = False
        if report['state'] == 'saved':
            self._saved = report['path']
            self._record('地图', '地图已保存。可以继续探索，或结束建图。', detail=self._saved,
                         stage='map_saved', map_path=self._saved, map_updates=self._grid_changes)
        else:
            self._record('地图', f"保存失败。{report['message']}", 'error', stage='save_failed')

    def _health(self):
        now = time.monotonic()
        return dict(state=self._state, sim_ns=self.node.get_clock().now().nanoseconds,
                    scan_count=self._scan_count, scan_age_s=round(now - self._last_scan, 2) if self._last_scan else None,
                    map_frames=self._maps_received, grid_versions=self._grid_changes, grid_hash=self._grid_crc,
                    grid_size=[self._map.get('width', 0), self._map.get('height', 0)], pose=self._pose,
                    tf_error=self._tf_error, drive_receivers=self.publisher.get_subscription_count(),
                    direction=self._driving, map_saver=self.saver.report()['state'], can_save=self.canSave,
                    **self.sensors.snapshot())

    def _diagnose(self, now):
        if now < self._next_health:
            return
        self._next_health = now + .5
        health = self._health()
        self._attempt.health(**health)  # The journal persists at most one periodic sample per 10 s.
        for event in self.sensors.drain_events():
            level = 'warning' if event['level'] == 'warning' else 'error'
            self._attempt.record('rosout', event['message'], level=level, ros=event)

    def _verify_stop(self, now, *, next_command=False):
        if not self._stop_sample or not self._recording:
            return
        count, sent = self._stop_sample
        odom = self.sensors.snapshot()['odom']
        if (odom['count'] > count and odom['fresh']
                and abs(odom['linear_x']) < .025 and abs(odom['angular_z']) < .03):
            self._attempt.record('odom_stopped', '停车指令后收到新的零速里程计。', odom=odom)
            self._stop_sample = None
        elif now - sent > 4 or next_command:
            self._attempt.record('odom_stop_unconfirmed', '尚未观察到停车后的零速里程计。',
                                 level='warning', next_command=next_command, odom=odom)
            self._stop_sample = None

    def tick(self):
        # Give TF/laser callbacks enough throughput, with a bounded Qt frame budget.
        now = time.monotonic()
        for _ in range(4 if self._state in ('idle', 'error') else 24):
            rclpy.spin_once(self.node, timeout_sec=0)
            if time.monotonic() - now > .012:
                break
        if self._saving:
            self._check_save()
        if self._state == 'starting' and self._process is None and now >= self._start_at:
            self._launch()
        if self._process is not None and self._recording:
            self._verify_stop(now)
            self._diagnose(now)
        code = self._process.poll() if self._process is not None else None
        if code is not None or (self._state == 'stopping' and self._process is None):
            if self._process is not None:
                self._process.stdin.close()
                self._discovery_settle_until = now + 10
            self._process = None
            self.stopDrive()
            if self._state != 'stopping' or code not in (0, None):
                self._failure = self._failure or f'仿真退出（状态 {code}）。请查看原始日志 {self._raw_log}'
            self._state = 'error' if self._failure else 'idle'
            self._record('仿真', self._failure or '建图已结束，仿真已关闭。', 'error' if self._failure else 'info',
                         stage='process_exit', returncode=code)
            self._finish('failed' if self._failure else self._stop_outcome, returncode=code,
                         final_health=self._health() if code is not None else None)
            self.sensors.end_session()
        if self._process is not None and self._state in ('starting', 'mapping'):
            if now - self._last_pose >= .25:
                self._last_pose = now
                self._update_robot(now)
            if self._state == 'starting' and self._map and self._drive_ready:
                self._state = 'mapping'
                self._stop_outcome = 'stopped'
                self._record('建图', '已收到激光地图。按住方向按钮探索，松开即停车。', stage='mapping_ready',
                             health=self._health())
            elif self._state == 'starting' and now >= self._deadline:
                self._stop(f'等待激光地图或机器人连接超时。查看原始日志 {self._raw_log}')
        if self._driving and now - self._last_held > .4:
            self.stopDrive()
        if self._closing and self.requestClose():
            self.quitReady.emit()

    @pyqtSlot()
    def closeWindow(self):
        if self.requestClose():
            self.quitReady.emit()

    def requestClose(self):
        self._closing = True
        self.stopDrive()
        if self._saving:
            return False
        self.stopMapping()
        return self._process is None and self._state != 'stopping'

    def close(self):
        self.timer.stop()
        self.stopDrive()
        if self._process is not None:
            self._process.stdin.close()
        self.sensors.end_session()
        if self._attempt:
            self._attempt.close()
        self.saver.close()
        self.node.destroy_node()
        self.journal.close()
