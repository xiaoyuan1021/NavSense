#!/usr/bin/env python3
"""Stop the Gazebo drive when the mapping GUI releases its key or falls silent."""
import math
import signal
import time


class ManualDriveWatchdog:
    # The Gazebo diff-drive plugin retains each velocity until a new one arrives.
    # Use wall time so pausing /clock cannot keep an old motion command alive.
    def __init__(self, node):
        from geometry_msgs.msg import Twist
        from rclpy.clock import Clock, ClockType

        self._twist = Twist
        self._publisher = node.create_publisher(Twist, '/cmd_vel', 1)
        self._expires = 0.0
        node.create_subscription(Twist, '/navsense/manual_cmd_vel', self.receive, 1)
        node.create_timer(0.05, self.check_timeout, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def receive(self, command):
        linear, angular = command.linear.x, command.angular.z
        if not (math.isfinite(linear) and math.isfinite(angular)) or (linear == 0 and angular == 0):
            self.stop()
            return
        safe = self._twist()
        safe.linear.x = max(-0.26, min(0.26, linear))
        safe.angular.z = max(-1.0, min(1.0, angular))
        self._expires = time.monotonic() + 0.5
        self._publisher.publish(safe)

    def check_timeout(self):
        if time.monotonic() >= self._expires:
            self.stop()

    def stop(self):
        self._expires = 0.0
        self._publisher.publish(self._twist())


def main():
    import rclpy
    from rclpy.signals import SignalHandlerOptions

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('navsense_manual_drive')
    guard = ManualDriveWatchdog(node)
    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    try:
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        if rclpy.ok():
            guard.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
