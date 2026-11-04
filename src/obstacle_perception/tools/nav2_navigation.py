"""Nonblocking Humble NavigateToPose adapter for MissionRuntime.NavigationPort.

Production: Nav2NavigationPort(node) installs a steady-clock readiness timer;
the node's executor must keep spinning until navigation reaches a terminal
state. Tests may inject client/goal_factory/clock and call poll() themselves.
Goal stamps use ROS time. Communication deadlines use monotonic wall time so
pausing /clock does not hide a lost action server.

Cancel acceptance is not completion. Transport errors after goal submission
leave the goal active/unconfirmed; they never fabricate a stopped robot.
"""
from dataclasses import dataclass
from copy import deepcopy
import math
from threading import RLock
import time


def validate_command(command):
    if not isinstance(command, dict) or command.get('command') != 'navigate':
        raise ValueError('expected a navigate command')
    for key in ('goal_id', 'frame_id', 'viewpoint'):
        if not isinstance(command.get(key), str) or not command[key].strip():
            raise ValueError(f'{key} must be nonempty')
    position = command.get('position')
    if not isinstance(position, (tuple, list)) or len(position) != 3:
        raise ValueError('position must contain x, y, z')
    if any(type(v) not in (int, float) or not math.isfinite(v)
           for v in (*position, command.get('yaw'))):
        raise ValueError('position and yaw must be finite numbers')


def populate_goal(goal, command, stamp):
    """Map actual ReviewTask fields to Humble's PoseStamped action goal."""
    validate_command(command)
    goal.pose.header.frame_id = command['frame_id']
    goal.pose.header.stamp = stamp
    goal.pose.pose.position.x, goal.pose.pose.position.y, goal.pose.pose.position.z = map(float, command['position'])
    goal.pose.pose.orientation.x = goal.pose.pose.orientation.y = 0.0
    goal.pose.pose.orientation.z = math.sin(command['yaw'] / 2)
    goal.pose.pose.orientation.w = math.cos(command['yaw'] / 2)
    goal.behavior_tree = ''  # Use Nav2's configured default tree.
    return goal


@dataclass
class _Request:
    command: dict
    callback: object
    created_at: float
    state: str = 'waiting_for_server'
    handle: object = None
    sent_at: float | None = None
    cancel_requested: bool = False
    cancel_pending: bool = False
    cancel_accepted: bool = False
    last_cancel_at: float = -math.inf
    result_pending: bool = False
    last_result_at: float = -math.inf
    completed: bool = False
    fault: str = ''


class Nav2NavigationPort:
    def __init__(self, node=None, *, client=None, goal_factory=None,
                 clock=time.monotonic, server_timeout_s=5.0,
                 response_timeout_s=5.0, retry_interval_s=1.0,
                 action_name='navigate_to_pose'):
        for value in (server_timeout_s, response_timeout_s, retry_interval_s):
            if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                raise ValueError('communication deadlines must be positive and finite')
        self._lock = RLock()
        self._node, self._timer = node, None
        self._owns_client = client is None
        if client is None:
            if node is None:
                raise ValueError('a ROS node or injected action client is required')
            from nav2_msgs.action import NavigateToPose
            from rclpy.action import ActionClient
            from rclpy.clock import Clock, ClockType
            client = ActionClient(node, NavigateToPose, action_name)
            goal_factory = lambda command: populate_goal(
                NavigateToPose.Goal(), command, node.get_clock().now().to_msg())
        if goal_factory is None:
            raise ValueError('injected action client requires a goal_factory')
        self._client, self._goal_factory, self._clock = client, goal_factory, clock
        self._server_timeout = server_timeout_s
        self._response_timeout = response_timeout_s
        self._retry_interval = retry_interval_s
        self._request = None
        self._last = None
        self._destroyed = False
        if self._owns_client:
            self._timer = node.create_timer(0.1, self.poll,
                                           clock=Clock(clock_type=ClockType.STEADY_TIME))

    @property
    def active_goal(self):
        with self._lock:
            return self._request.command['goal_id'] if self._request else None

    def diagnostics(self):
        with self._lock:
            request = self._request
            return {
                'active_goal': request.command['goal_id'] if request else None,
                'state': request.state if request else 'idle',
                'cancel_requested': request.cancel_requested if request else False,
                'cancel_accepted': request.cancel_accepted if request else False,
                'stop_confirmed': request is None,
                'fault': request.fault if request else '',
                'last_terminal': deepcopy(self._last),
            }

    def start(self, command, on_terminal):
        validate_command(command)
        if not callable(on_terminal):
            raise ValueError('terminal callback is required')
        with self._lock:
            if self._destroyed:
                raise RuntimeError('navigation port has been destroyed')
            if self._request is not None:
                raise RuntimeError('navigation goal overlap')
            self._request = _Request(deepcopy(command), on_terminal, self._clock())
            self.poll()

    def cancel(self, goal_id):
        with self._lock:
            request = self._request
            if request is None or request.command['goal_id'] != goal_id:
                return
            request.cancel_requested = True
            if request.sent_at is None:
                self._finish(request, 'cancelled')  # No request ever left this client.
            elif request.handle is not None:
                self._request_cancel(request)

    def poll(self):
        with self._lock:
            request = self._request
            if request is None:
                return
            now = self._clock()
            if request.sent_at is None:
                if now - request.created_at >= self._server_timeout:
                    request.fault = 'action_server_unavailable'
                    self._finish(request, 'failed')
                    return
                try:
                    ready = self._client.server_is_ready()
                except Exception as exc:
                    request.fault = f'server_readiness_error: {exc}'
                    return
                if not ready:
                    return
                try:
                    goal = self._goal_factory(request.command)
                except Exception as exc:
                    request.fault = f'goal_construction_error: {exc}'
                    self._finish(request, 'failed')
                    return
                request.sent_at = now
                request.state = 'awaiting_acceptance'
                try:
                    future = self._client.send_goal_async(goal)
                    future.add_done_callback(lambda done: self._goal_response(request, done))
                except Exception as exc:
                    # Submission may have partially succeeded. Do not free the
                    # execution slot or claim termination without a response.
                    request.fault = f'goal_submission_unconfirmed: {exc}'
                    request.cancel_requested = True
            elif request.handle is None:
                if now - request.sent_at >= self._response_timeout:
                    request.fault = request.fault or 'goal_acceptance_timeout'
                    request.cancel_requested = True
            else:
                if not request.result_pending and now - request.last_result_at >= self._retry_interval:
                    self._request_result(request)
                if request.cancel_requested and not request.cancel_accepted:
                    if not request.cancel_pending and now - request.last_cancel_at >= self._retry_interval:
                        self._request_cancel(request)

    def _current(self, request):
        return self._request is request and not request.completed

    def _goal_response(self, request, future):
        with self._lock:
            if not self._current(request):
                return
            try:
                handle = future.result()
                accepted = handle.accepted
            except Exception as exc:
                request.fault = f'goal_response_unconfirmed: {exc}'
                request.cancel_requested = True
                return
            if not accepted:
                request.fault = 'goal_rejected'
                self._finish(request, 'failed')
                return
            request.handle, request.state = handle, 'executing'
            self._request_result(request)
            if self._current(request) and request.cancel_requested:
                self._request_cancel(request)

    def _request_result(self, request):
        request.result_pending = True
        request.last_result_at = self._clock()
        try:
            future = request.handle.get_result_async()
            future.add_done_callback(lambda done: self._result_response(request, done))
        except Exception as exc:
            request.result_pending = False
            request.cancel_requested = True
            request.fault = f'result_request_unconfirmed: {exc}'

    def _result_response(self, request, future):
        with self._lock:
            if not self._current(request):
                return
            request.result_pending = False
            try:
                status = future.result().status
            except Exception as exc:
                request.fault = f'result_transport_unconfirmed: {exc}'
                request.cancel_requested = True
                return
            # Humble action_msgs/GoalStatus: SUCCEEDED=4, CANCELED=5, ABORTED=6.
            outcome = {4: 'succeeded', 5: 'cancelled', 6: 'failed'}.get(status)
            if outcome is None:
                request.fault = f'nonterminal_result_status: {status}'
                request.cancel_requested = True
                return
            self._finish(request, outcome)

    def _request_cancel(self, request):
        if not self._current(request) or request.cancel_pending or request.cancel_accepted:
            return
        request.state = 'cancelling'
        request.cancel_pending = True
        request.last_cancel_at = self._clock()
        try:
            future = request.handle.cancel_goal_async()
            future.add_done_callback(lambda done: self._cancel_response(request, done))
        except Exception as exc:
            request.cancel_pending = False
            request.fault = f'cancel_request_unconfirmed: {exc}'

    def _cancel_response(self, request, future):
        with self._lock:
            if not self._current(request):
                return
            request.cancel_pending = False
            try:
                response = future.result()
                request.cancel_accepted = response.return_code == 0 and any(
                    item.goal_id == request.handle.goal_id for item in response.goals_canceling)
                if not request.cancel_accepted:
                    request.fault = 'cancel_not_accepted'
            except Exception as exc:
                request.fault = f'cancel_response_unconfirmed: {exc}'
            # Even accepted cancellation still waits for get_result_async().

    def _finish(self, request, outcome):
        if not self._current(request):
            return
        request.completed = True
        self._last = {'goal_id': request.command['goal_id'], 'outcome': outcome, 'fault': request.fault}
        self._request = None
        request.callback(outcome)

    def destroy(self):
        """Release ROS resources only after cancellation/termination is known."""
        with self._lock:
            if self._request is not None:
                raise RuntimeError('cancel active navigation and wait for terminal result before destroy')
            if not self._destroyed:
                if self._timer is not None:
                    self._node.destroy_timer(self._timer)
                if self._owns_client:
                    self._client.destroy()
                self._destroyed = True
