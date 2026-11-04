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
from tf2_ros import Buffer, TransformListener, TransformException
from nav2_navigation import Nav2NavigationPort


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class NavigationController(QObject):
    changed = pyqtSignal()
    mapChanged = pyqtSignal()
    quitReady = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.node = rclpy.create_node('navsense_navigation_' + uuid.uuid4().hex[:8],
                                     parameter_overrides=[Parameter('use_sim_time', value=True)])
        self._map, self._pose, self._path, self._trail = {}, {'valid': False}, [], []
        self._goal = {'valid': False}
        self._status, self._closing = '等待仿真地图与定位', False
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self.node)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(OccupancyGrid, '/map', self.receive_map, qos)
        self.node.create_subscription(Path, '/plan', self.receive_path, 1)
        self.initial_pose = self.node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.navigation = Nav2NavigationPort(self.node)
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

    @pyqtProperty('QVariantMap', notify=changed)
    def goal(self): return self._goal

    @pyqtProperty(str, notify=changed)
    def status(self): return self._status

    @pyqtProperty(bool, notify=changed)
    def navigating(self): return self.navigation.active_goal is not None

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
        if self.navigating:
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
        if self.navigating or not self._pose.get('valid') or not all(map(math.isfinite, (x, y))):
            self._status = '请先完成定位并等待上一个目标结束'
            self.changed.emit()
            return
        self._goal = dict(x=x, y=y, valid=True)
        self._path = []
        self.navigation.start(dict(command='navigate', goal_id=uuid.uuid4().hex, frame_id='map',
                                   viewpoint='map_click', position=[x, y, 0.0], yaw=0.0), self.terminal)
        self._status = '导航中'
        self.changed.emit()

    def terminal(self, outcome):
        self._status = {'succeeded': '已到达目标', 'failed': '导航失败', 'cancelled': '导航已取消'}[outcome]
        if self._closing:
            self.quitReady.emit()

    @pyqtSlot()
    def cancel(self):
        if self.navigating:
            self.navigation.cancel(self.navigation.active_goal)
            self._status = '等待导航取消确认'
            self.changed.emit()

    @pyqtSlot(result=bool)
    def requestClose(self):
        self._closing = True
        self.cancel()
        return not self.navigating

    def tick(self):
        deadline = time.monotonic() + 0.012
        for _ in range(80):
            rclpy.spin_once(self.node, timeout_sec=0)
            if time.monotonic() >= deadline:
                break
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
        self.changed.emit()

    def close(self):
        self.timer.stop()
        self.navigation.destroy()
        self.listener.unregister()
        self.node.destroy_node()
