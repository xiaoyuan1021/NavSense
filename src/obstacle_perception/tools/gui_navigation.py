"""ROS map/TF/path and Nav2 bridge for the reused BotCockpit map view."""
import math
import uuid
import time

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
from patrol_route import PatrolRoute, RoutePoint


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class NavigationController(QObject):
    changed = pyqtSignal()
    mapChanged = pyqtSignal()
    goalChanged = pyqtSignal()
    quitReady = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.node = rclpy.create_node('navsense_navigation_' + uuid.uuid4().hex[:8],
                                     parameter_overrides=[Parameter('use_sim_time', value=True)])
        self._map, self._pose, self._path, self._trail = {}, {'valid': False}, [], []
        self._goal = {'valid': False}
        self._status, self._closing = '等待仿真地图与定位', False
        self._route_points, self._patrol = [], None
        self._patrol_clock_reset = False
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self.node)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(OccupancyGrid, '/map', self.receive_map, qos)
        self.node.create_subscription(Path, '/plan', self.receive_path, 1)
        self.initial_pose = self.node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.navigation = Nav2NavigationPort(self.node)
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
    def busy(self): return self.navigating or self.patrolActive

    @pyqtProperty('QVariantList', notify=changed)
    def routePoints(self): return list(self._route_points)

    @pyqtProperty('QVariantMap', notify=changed)
    def routeReport(self):
        report = self._patrol.report() if self._patrol else {
            'state': 'not_started', 'reached_waypoints': 0,
            'total_waypoints': len(self._route_points), 'can_handoff': False,
            'navigation_stop_confirmed': not self.navigating,
        }
        report['clock_reset'] = self._patrol_clock_reset
        return report

    @pyqtProperty(bool, notify=changed)
    def ready(self): return self._ready and self._pose.get('valid', False)

    def receive_map(self, msg):
        if msg.header.frame_id != 'map' or not msg.info.width or not msg.info.height:
            return
        self._map = dict(width=msg.info.width, height=msg.info.height, resolution=msg.info.resolution,
                         origin_x=msg.info.origin.position.x, origin_y=msg.info.origin.position.y,
                         origin_yaw=yaw(msg.info.origin.orientation), data=list(msg.data))
        self.mapChanged.emit()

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
            self._status = f'已添加巡视点，共 {len(self._route_points)} 个'
        self.changed.emit()

    @pyqtSlot()
    def clearRoute(self):
        if self.busy or self._closing:
            return
        self._route_points, self._patrol = [], None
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

    def terminal(self, outcome):
        self._status = {'succeeded': '已到达目标', 'failed': '导航失败', 'cancelled': '导航已取消'}[outcome]
        self.changed.emit()
        if self._closing and not self.busy:
            self.quitReady.emit()

    @pyqtSlot()
    def cancel(self):
        if self.patrolActive:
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
        self._step_patrol()
        if not self.busy and self._status.startswith(('等待', '已发送')):
            self._status = '导航就绪，可以选择目标' if self.ready else '等待定位与导航节点激活'
        self.changed.emit()

    def close(self):
        if self.patrolActive:
            raise RuntimeError('cancel patrol and wait for navigation stop before closing')
        self.timer.stop()
        self.navigation.destroy()
        self.listener.unregister()
        self.node.destroy_node()
