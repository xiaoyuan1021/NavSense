"""ROS map/TF/path and Nav2 bridge for the reused BotCockpit map view."""
import math
import uuid
import time
import hashlib
import json
import struct
from datetime import datetime
from pathlib import Path as FilePath

from PyQt5.QtCore import QObject, QTimer, pyqtProperty, pyqtSignal, pyqtSlot
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from tf2_ros import Buffer, TransformListener, TransformException
from nav2_navigation import Nav2NavigationPort
from change_detection import Config
from patrol_route import PatrolRoute, RoutePoint
from system_coordinator import LiveSystemCoordinator
from ros_observations import ROSObservationSource
from simulation_scene import SimulationScene


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class NavigationController(QObject):
    changed = pyqtSignal()
    mapChanged = pyqtSignal()
    goalChanged = pyqtSignal()
    identityChanged = pyqtSignal()
    quitReady = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.node = rclpy.create_node('navsense_navigation_' + uuid.uuid4().hex[:8],
                                     parameter_overrides=[Parameter('use_sim_time', value=True)])
        self._map, self._pose, self._path, self._trail = {}, {'valid': False}, [], []
        self._goal = {'valid': False}
        self._status, self._closing = '等待仿真地图与定位', False
        self._route_points, self._patrol = [], None
        self._route_revision, self._system_route_revision = 0, None
        self._patrol_clock_reset = False
        self._map_id, self._system, self._system_owned = '', None, False
        self._identity_reset, self._last_ros_time = None, None
        self._archived_system_reports = []
        self._live_frames, self._latest_frame = 0, None
        self._live_objects, self._observation_error = [], ''
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self.node)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(OccupancyGrid, '/map', self.receive_map, qos)
        self.node.create_subscription(Path, '/plan', self.receive_path, 1)
        self.initial_pose = self.node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.navigation = Nav2NavigationPort(self.node)
        self.scene = SimulationScene(self.node)
        self.observations = self._make_observation_source()
        self.state_client = self.node.create_client(GetState, '/bt_navigator/get_state')
        self._state_future, self._state_checked, self._ready = None, 0.0, False
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(100)

    @pyqtProperty('QVariantMap', notify=mapChanged)
    def mapData(self): return self._map

    @pyqtProperty('QVariantMap', notify=changed)
    def pose(self): return self._pose

    @pyqtProperty('QVariantList', notify=changed)
    def path(self): return self._path

    @pyqtProperty('QVariantList', notify=changed)
    def trail(self): return self._trail

    @pyqtProperty('QVariantMap', notify=goalChanged)
    def goal(self): return self._goal

    def _set_goal(self, x, y):
        goal = dict(x=x, y=y, valid=True)
        if goal != self._goal:
            self._goal = goal
            self.goalChanged.emit()

    @pyqtProperty(str, notify=changed)
    def status(self): return self._status

    @pyqtProperty(bool, notify=changed)
    def navigating(self): return self.navigation.active_goal is not None

    @pyqtProperty(bool, notify=changed)
    def patrolActive(self):
        return self._patrol is not None and not self._patrol.report()['can_handoff']

    @pyqtProperty(bool, notify=changed)
    def systemActive(self):
        return self._system_owned and self._system is not None and not self._system.report()['can_handoff']

    @pyqtProperty(bool, notify=changed)
    def busy(self):
        return self.navigating or self.patrolActive or self.systemActive or self.sceneBusy or self._identity_reset is not None

    @pyqtProperty('QVariantMap', notify=changed)
    def sceneReport(self): return self.scene.report()

    @pyqtProperty(bool, notify=changed)
    def sceneBusy(self): return bool(self.scene.report()['busy'])

    @pyqtSlot(str)
    def applyScene(self, scenario):
        if self.busy or self._closing:
            return
        self.scene.apply(scenario)
        self.changed.emit()

    @pyqtSlot()
    def addExampleRoute(self):
        if self.busy or self._closing or self._route_points or not self._map:
            return
        self.addRoutePoint(-2.0, -1.5)
        self.addRoutePoint(-1.8, -1.5)
        self._status = '已添加示例路线：初始目标前方的两个观察点'
        self.changed.emit()

    @pyqtProperty('QVariantMap', notify=changed)
    def systemReport(self):
        return self._system.report() if self._system else {
            'stage': 'idle', 'reason': 'awaiting_map', 'reference_ready': False,
            'reference_objects': [], 'events': [], 'latest_states': [],
            'runtime': None, 'route': None, 'observations': {}, 'diagnostics': {},
            'busy': False, 'can_handoff': True,
        }

    @pyqtProperty(bool, notify=changed)
    def referenceReady(self):
        return self._identity_reset is None and bool(self.systemReport['reference_ready'])

    @pyqtProperty(str, notify=changed)
    def systemPhase(self):
        if self._identity_reset is not None:
            return '旧任务停止确认中'
        return {'idle': '等待采集参考', 'reference': '采集参考', 'reference_ready': '参考已就绪',
                'patrolling': '变化巡视', 'reviewing': '主动复核', 'stopping': '等待停止确认',
                'completed': '任务完成', 'failed': '任务失败', 'cancelled': '任务已取消'}.get(
                    self.systemReport['stage'], self.systemReport['stage'])

    @pyqtProperty('QVariantMap', notify=changed)
    def observationStats(self):
        now_ns = self.node.get_clock().now().nanoseconds
        age_ns = now_ns-self._latest_frame.timestamp_ns if self._latest_frame else None
        fresh = age_ns is not None and 0 <= age_ns <= 500_000_000
        return dict(self.observations.stats(), frames=self._live_frames,
                    objects=len(self._live_objects) if fresh else 0,
                    fresh=fresh, localization_ok=bool(fresh and self._latest_frame.localization_ok),
                    age_ms=None if age_ns is None else round(age_ns/1e6, 1),
                    error=self._observation_error)

    @pyqtProperty('QVariantList', notify=changed)
    def liveObjects(self):
        return self._live_objects if self.observationStats['fresh'] else []

    def _make_observation_source(self):
        return ROSObservationSource(self.node, self.buffer, self._receive_observation,
                                    lambda: self._system.visibility_targets() if self._system else ())

    def _receive_observation(self, frame, received_ns):
        if self._identity_reset is not None:
            return
        self._live_frames += 1
        self._latest_frame = frame
        self._live_objects = [dict(x=round(d.position[0], 2), y=round(d.position[1], 2),
                                   z=round(d.position[2], 2), category=d.category)
                              for d in frame.detections]
        self._observation_error = ''
        if self._system is not None:
            try:
                self._system.submit_frame(frame, received_ns)
            except (ValueError, RuntimeError) as exc:
                self._observation_error = str(exc)
                self._system.abort('observation_error', received_ns)

    @pyqtProperty('QVariantList', notify=changed)
    def routePoints(self): return list(self._route_points)

    @pyqtProperty('QVariantMap', notify=changed)
    def routeReport(self):
        system_route = (self._system.report()['route'] if self._system is not None
                        and self._system_route_revision == self._route_revision else None)
        report = self._patrol.report() if self._patrol else system_route or {
            'state': 'not_started', 'reached_waypoints': 0,
            'total_waypoints': len(self._route_points), 'can_handoff': False,
            'navigation_stop_confirmed': not self.navigating,
        }
        report['clock_reset'] = self._patrol_clock_reset
        return report

    @pyqtProperty(bool, notify=changed)
    def ready(self):
        return self._ready and bool(self._map_id) and self._identity_reset is None and self._pose.get('valid', False)

    def receive_map(self, msg):
        if msg.header.frame_id != 'map' or not msg.info.width or not msg.info.height:
            return
        origin = msg.info.origin
        geometry = (msg.info.resolution, origin.position.x, origin.position.y, origin.position.z,
                    origin.orientation.x, origin.orientation.y, origin.orientation.z, origin.orientation.w)
        if (not all(map(math.isfinite, geometry)) or msg.info.resolution <= 0
                or len(msg.data) != msg.info.width*msg.info.height):
            return
        fingerprint = hashlib.sha256(msg.header.frame_id.encode('utf-8'))
        fingerprint.update(struct.pack('<II8d', msg.info.width, msg.info.height, *geometry))
        fingerprint.update(bytes(v & 255 for v in msg.data))
        map_id = 'occupancy-sha256:' + fingerprint.hexdigest()
        identity_changed = bool(self._map_id) and self._map_id != map_id
        self._map_id = map_id
        self._map = dict(width=msg.info.width, height=msg.info.height, resolution=msg.info.resolution,
                         origin_x=msg.info.origin.position.x, origin_y=msg.info.origin.position.y,
                         origin_yaw=yaw(msg.info.origin.orientation), data=list(msg.data))
        if identity_changed:
            self._invalidate_identity('map_changed')
        elif self._system is None and self._identity_reset is None:
            self._system = self._make_system()
        self.mapChanged.emit()

    def _make_system(self):
        # Real clusters share one geometric category. Keep nearby new objects
        # outside the association gate while retaining the demo's 0.4 m move.
        return LiveSystemCoordinator(self.navigation, self._map_id,
                                     detector_config=Config(association_distance=0.5))

    def _invalidate_identity(self, reason):
        self._identity_reset = 'clock_reset' if 'clock_reset' in (reason, self._identity_reset) else reason
        now_ns = max(self.node.get_clock().now().nanoseconds, self._last_ros_time or 0)
        if self._system is not None:
            self._system.abort(reason, now_ns)
        if self.patrolActive:
            self._patrol.cancel(max(now_ns, self._patrol.now_ns or 0))
        if self.navigating and not self.systemActive and not self.patrolActive:
            self.navigation.cancel(self.navigation.active_goal)
        self._latest_frame, self._live_objects = None, []
        self._status = '地图或仿真时间发生变化，等待旧任务停止确认'

    def _finish_identity_reset(self):
        if self._identity_reset is None or self.navigating or self.patrolActive or self.systemActive:
            return
        reason = self._identity_reset
        if self._system is not None:
            self._archived_system_reports.append(self._system.report())
            self._archived_system_reports = self._archived_system_reports[-5:]
        self.observations.close()
        if reason == 'clock_reset':
            self.listener.unregister()
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self.node)
        self._system = self._make_system() if self._map_id else None
        self._system_owned = False
        self._route_points, self._patrol, self._path, self._trail = [], None, [], []
        self._route_revision += 1
        self._system_route_revision = None
        self._goal, self._pose = {'valid': False}, {'valid': False}
        self._latest_frame, self._live_objects, self._live_frames = None, [], 0
        self.observations = self._make_observation_source()
        self._identity_reset = None
        self._status = '旧任务已停止，参考已失效，请重新定位并采集参考'
        self.goalChanged.emit()
        self.identityChanged.emit()

    def _system_points(self):
        return [RoutePoint(p['name'], (p['x'], p['y'], 0.0), 0.0, dwell_ns=2_000_000_000)
                for p in self._route_points]

    def _start_system(self, reference):
        if self.busy or self._closing:
            return
        if not self.ready or not self._route_points or self._system is None:
            self._status = '请先完成定位并添加路线点'
        elif not self.observationStats['fresh'] or not self.observationStats['localization_ok']:
            self._status = '等待新鲜几何观测和可靠定位后才能开始任务'
        else:
            self._patrol, self._path = None, []
            now_ns = self.node.get_clock().now().nanoseconds
            try:
                if reference:
                    self._system.start_reference(self._system_points(), now_ns)
                else:
                    self._system.start_patrol(self._system_points(), now_ns)
                self._system_route_revision = self._route_revision
                self._system_owned = True
                self._status = self.systemPhase
            except (ValueError, RuntimeError) as exc:
                self._status = f'任务启动失败：{exc}'
        self.changed.emit()

    @pyqtSlot()
    def collectReference(self): self._start_system(True)

    @pyqtSlot()
    def startChangePatrol(self): self._start_system(False)

    @pyqtSlot()
    def exportReport(self):
        try:
            directory = FilePath.home() / '.local/share/navsense/reports'
            directory.mkdir(parents=True, exist_ok=True)
            path = directory / f'live-system-{datetime.now():%Y%m%d-%H%M%S-%f}.json'
            payload = dict(schema_version=1, source_type='gazebo_ros_geometry', map_id=self._map_id,
                           observation_stats=self.observationStats, system=self.systemReport,
                           interrupted_sessions=self._archived_system_reports,
                           semantic_recognition=False)
            with path.open('x', encoding='utf-8') as stream:
                json.dump(payload, stream, ensure_ascii=False, indent=2, allow_nan=False)
            self._status = f'报告已导出：{path}'
        except (OSError, TypeError, ValueError) as exc:
            self._status = f'报告导出失败：{exc}'
        self.changed.emit()

    def receive_path(self, msg):
        if msg.header.frame_id == 'map':
            self._path = [[p.pose.position.x, p.pose.position.y] for p in msg.poses]

    @pyqtSlot()
    def initializePose(self):
        if self.busy or self._closing:
            return
        # Matches Nav2's bundled TurtleBot3 spawn; not a general relocalization service.
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id, msg.header.stamp = 'map', self.node.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = -2.0, -0.5
        msg.pose.pose.orientation.w = 1.0
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.0685
        self.initial_pose.publish(msg)
        self._status = '已发送默认出生点定位，等待地图位姿'
        self.changed.emit()

    @pyqtSlot(float, float)
    def navigate(self, x, y):
        if self.busy or self._closing or not self.ready or not all(map(math.isfinite, (x, y))):
            self._status = '请先完成定位并等待上一个目标结束'
            self.changed.emit()
            return
        self._set_goal(x, y)
        self._path = []
        # Set progress before start(): a driver may reject synchronously and
        # invoke terminal immediately. Its final status must not be overwritten.
        self._status = '导航中'
        goal_id = uuid.uuid4().hex
        try:
            self.navigation.start(dict(command='navigate', goal_id=goal_id, frame_id='map',
                                       viewpoint='map_click', position=[x, y, 0.0], yaw=0.0), self.terminal)
        except Exception as exc:
            self._status = f'导航请求失败：{exc}'
            if self.navigation.active_goal == goal_id:
                self.navigation.cancel(goal_id)
        self.changed.emit()

    @pyqtSlot(float, float)
    def addRoutePoint(self, x, y):
        if self.busy or self._closing:
            return
        if not self._map or not all(map(math.isfinite, (x, y))):
            self._status = '请先在有效地图中选择巡视点'
        elif len(self._route_points) >= 50:
            self._status = '一条巡视路线最多支持 50 个点'
        else:
            self._patrol, self._patrol_clock_reset = None, False
            self._route_points.append(dict(name=f'P{len(self._route_points)+1}', x=x, y=y))
            self._route_revision += 1
            self._status = f'已添加巡视点，共 {len(self._route_points)} 个'
        self.changed.emit()

    @pyqtSlot()
    def clearRoute(self):
        if self.busy or self._closing:
            return
        self._route_points, self._patrol = [], None
        self._route_revision += 1
        self._patrol_clock_reset = False
        self._status = '巡视路线已清空'
        self.changed.emit()

    @pyqtSlot()
    def startPatrol(self):
        if self.busy or self._closing:
            return
        if not self.ready or not self._route_points:
            self._status = '请先完成定位并添加巡视点'
            self.changed.emit()
            return
        self._path = []
        self._patrol_clock_reset = False
        self._patrol = PatrolRoute('patrol-' + uuid.uuid4().hex, 'map',
            [RoutePoint(p['name'], (p['x'], p['y'], 0.0), 0.0, dwell_ns=1_000_000_000)
             for p in self._route_points], self.navigation)
        now_ns = self.node.get_clock().now().nanoseconds
        try:
            self._patrol.start(now_ns)
        except Exception as exc:
            if self._patrol.state == 'pending':
                self._patrol.cancel(now_ns)
            self._status = f'巡视启动失败：{exc}'
        else:
            self._update_patrol_status()
        self.changed.emit()

    def _update_patrol_status(self):
        report = self._patrol.report()
        reached, total = report['reached_waypoints'], report['total_waypoints']
        state = report['state']
        if state == 'navigating':
            point = self._route_points[reached]
            self._set_goal(point['x'], point['y'])
            self._status = f'巡视 {reached}/{total} · 前往 {point["name"]}'
        elif state == 'dwelling':
            self._status = f'巡视 {reached}/{total} · 到点停留 1 秒'
        elif state == 'stopping':
            self._status = '正在取消巡视，等待导航停止确认'
        elif state == 'completed' and report['can_handoff']:
            self._status = f'巡视完成：{reached}/{total} 个点'
        elif state == 'cancelled' and report['can_handoff']:
            self._status = f'巡视已取消：已到达 {reached}/{total} 个点'
        elif state == 'failed':
            reason = {'navigation_failed': '导航拒绝或执行失败',
                      'navigation_cancelled': '导航被外部取消',
                      'navigation_timeout': '单点导航超时',
                      'total_timeout': '巡视总时长超时',
                      'navigation_driver_error': '导航通信异常',
                      'invalid_navigation_result': '导航结果无效',
                      'navigation_stop_unconfirmed': '导航停止未确认'}.get(report['reason'], report['reason'])
            self._status = f'巡视失败：{reason}'
            if report['reason'] == 'navigation_stop_unconfirmed' and report['navigation_stop_confirmed']:
                self._status += '（随后已确认停止）'
        if self._patrol_clock_reset:
            self._status = ('仿真时钟已重置，巡视已取消' if report['can_handoff'] else
                            '仿真时钟已重置，等待巡视停止确认')

    def _step_patrol(self):
        if self._patrol is None or self._patrol.report()['can_handoff']:
            return
        now_ns = self.node.get_clock().now().nanoseconds
        if self._patrol.now_ns is not None and now_ns < self._patrol.now_ns:
            self._patrol_clock_reset = True
            self._patrol.cancel(self._patrol.now_ns)
            # Keep the old session's timeline frozen while draining terminal
            # callbacks. Never make a reset clock look like normal patrol time.
            now_ns = self._patrol.now_ns
        self._patrol.step(now_ns)
        self._update_patrol_status()
        if self._closing and not self.busy:
            self.quitReady.emit()

    def _step_system(self, now_ns):
        if self._system is None:
            return
        self._system.step(now_ns)
        if not self._system_owned:
            return
        report = self._system.report()
        route = report['route']
        if route and route['state'] == 'navigating':
            index = route['reached_waypoints']
            if index < len(self._route_points):
                point = self._route_points[index]
                self._set_goal(point['x'], point['y'])
        reason = {'waiting_for_observation': '等待新观测', 'sensor_timeout': '观测断流',
                  'survey_running': '正在沿路线采集参考', 'patrol_running': '正在沿路线检查变化',
                  'mission_finished': '路线与变化复核已完成', 'unresolved_reviews': '仍有未确认对象',
                  'mission_timeout': '任务超时', 'total_timeout': '路线执行超时',
                  'reference_loaded': '参考已载入', 'awaiting_reference': '等待采集参考',
                  'localization_unreliable': '定位不可靠', 'no_confirmed_reference': '没有确认参考物体',
                  'detections_unavailable': '几何检测不可用', 'invalid_observation': '观测数据无效',
                  'no_patrol_observations': '尚无巡视观测', 'invalid_patrol_observations': '巡视观测无效',
                  'navigation_failed': '导航执行失败', 'navigation_cancelled': '导航被取消',
                  'navigation_timeout': '单点导航超时', 'navigation_driver_error': '导航通信异常',
                  'invalid_navigation_result': '导航结果无效', 'reference_frame_changed': '参考坐标系改变',
                  'object_capacity_exceeded': '几何对象数量超过上限',
                  'observation_source_error': '传感器观测异常', 'observation_error': '观测接收异常',
                  'coordinator_error': '任务协调异常',
                  'reference_survey_finished': '参考路线已完成', 'patrol_finished': '进入变化复核',
                  'clock_reset': '仿真时钟回退', 'map_changed': '地图身份改变',
                  'navigation_stop_unconfirmed': '导航停止未确认',
                  'user_cancelled': '用户取消'}.get(report['reason'], report['reason'])
        self._status = self.systemPhase + (' · ' + reason if reason else '')
        if report['can_handoff']:
            self._system_owned = False

    def terminal(self, outcome):
        self._status = {'succeeded': '已到达目标', 'failed': '导航失败', 'cancelled': '导航已取消'}[outcome]
        self.changed.emit()
        if self._closing and not self.busy:
            self.quitReady.emit()

    @pyqtSlot()
    def cancel(self):
        if self.systemActive:
            self._system.cancel(self.node.get_clock().now().nanoseconds)
            self._step_system(self.node.get_clock().now().nanoseconds)
            self.changed.emit()
        elif self.patrolActive:
            now_ns = self.node.get_clock().now().nanoseconds
            self._patrol.cancel(max(now_ns, self._patrol.now_ns or 0))
            self._step_patrol()
            self._update_patrol_status()
            self.changed.emit()
        elif self.navigating:
            self._status = '等待导航取消确认'
            self.navigation.cancel(self.navigation.active_goal)
            self.changed.emit()

    @pyqtSlot(result=bool)
    def requestClose(self):
        self._closing = True
        self.cancel()
        return not self.busy

    def tick(self):
        deadline = time.monotonic() + 0.012
        for _ in range(80):
            rclpy.spin_once(self.node, timeout_sec=0)
            if time.monotonic() >= deadline:
                break
        now_ns = self.node.get_clock().now().nanoseconds
        if self._last_ros_time is not None and now_ns < self._last_ros_time:
            self._invalidate_identity('clock_reset')
        self._last_ros_time = now_ns
        self.scene.poll()
        now = time.monotonic()
        if self._state_future is not None and self._state_future.done():
            try:
                self._ready = self._state_future.result().current_state.id == 3
            except Exception:
                self._ready = False
            self._state_future = None
        if self._state_future is not None and now-self._state_checked > 3:
            self._state_future.cancel()
            self._state_future, self._ready = None, False
        if self._state_future is None and now-self._state_checked > 1:
            self._state_checked = now
            if self.state_client.service_is_ready():
                self._state_future = self.state_client.call_async(GetState.Request())
            else:
                self._ready = False
        try:
            transform = self.buffer.lookup_transform('map', 'base_link', Time())
            stamp = Time.from_msg(transform.header.stamp)
            age = (self.node.get_clock().now()-stamp).nanoseconds
            valid = 0 <= age < 2_000_000_000
            p, q = transform.transform.translation, transform.transform.rotation
            self._pose = dict(x=p.x, y=p.y, yaw=yaw(q), valid=valid)
            if valid and (not self._trail or math.dist(self._trail[-1], [p.x, p.y]) > 0.04):
                self._trail.append([p.x, p.y])
                self._trail = self._trail[-2000:]
        except TransformException:
            self._pose = {'valid': False}
        if self._identity_reset is None:
            try:
                self.observations.poll(now_ns)
            except (ValueError, RuntimeError, TransformException) as exc:
                self._observation_error = str(exc)
                if self._system is not None:
                    self._system.abort('observation_source_error', now_ns)
        self._step_patrol()
        self._step_system(now_ns)
        self._finish_identity_reset()
        if not self.busy and self._status.startswith(('等待', '已发送')):
            self._status = '导航就绪，可以选择目标' if self.ready else '等待定位与导航节点激活'
        self.changed.emit()
        if self._closing and not self.busy:
            self.quitReady.emit()

    def close(self):
        if self.busy:
            raise RuntimeError('cancel execution and wait for navigation stop before closing')
        self.timer.stop()
        self.scene.close()
        self.observations.close()
        self.navigation.destroy()
        self.listener.unregister()
        self.node.destroy_node()
