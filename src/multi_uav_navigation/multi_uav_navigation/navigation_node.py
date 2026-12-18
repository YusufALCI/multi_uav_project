import threading
import time
from typing import Optional

from geometry_msgs.msg import Point, PoseStamped
from multi_uav_interfaces.action import NavigateToWaypoint
from multi_uav_interfaces.msg import UAVState
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from .coordinate_transformer import CoordinateTransformer, GlobalPoint
from .gps_adapter import GPSAdapter
from .local_navigation import LocalPoint, LocalWaypoint
from .waypoint_executor import WaypointExecutionState, WaypointExecutor


class NavigationNode(Node):
    """
    Per-UAV navigation node providing the NavigateToWaypoint Action server.

    Publishes local ENU position setpoints exclusively to
    'control/position_setpoint' so multi_uav_control remains the Single Point
    of Actuation and enforces emergency RTL/LAND priority.
    """

    def __init__(self) -> None:
        super().__init__('navigation_node')

        self.declare_parameter('default_acceptance_radius', 0.5)
        self.declare_parameter('default_timeout_sec', 60.0)
        self.declare_parameter('setpoint_rate_hz', 2.0)
        self.declare_parameter('connection_loss_grace_sec', 5.0)

        self.default_acceptance_radius = float(
            self.get_parameter('default_acceptance_radius').value
        )
        self.default_timeout_sec = float(
            self.get_parameter('default_timeout_sec').value
        )
        self.setpoint_rate_hz = float(
            self.get_parameter('setpoint_rate_hz').value
        )
        self.connection_loss_grace_sec = float(
            self.get_parameter('connection_loss_grace_sec').value
        )

        if self.setpoint_rate_hz <= 0.0:
            raise ValueError('setpoint_rate_hz must be positive.')

        if self.connection_loss_grace_sec < 0.0:
            raise ValueError('connection_loss_grace_sec cannot be negative.')

        self._callback_group = ReentrantCallbackGroup()
        self._state_lock = threading.Lock()
        self._goal_lock = threading.Lock()
        self._goal_active = False

        # Live telemetry cache
        self._current_position: Optional[LocalPoint] = None
        self._uav_state_received = False
        self._uav_connected = False
        self._uav_armed = False
        self._uav_flying = False
        self._uav_flight_mode = 'UNKNOWN'
        self._uav_status = 'DISCONNECTED'
        self._uav_emergency_active = False

        # Coordinate transformer & MAVROS GPS listener
        self.transformer = CoordinateTransformer()
        self.gps_adapter = GPSAdapter(
            node=self,
            callback_group=self._callback_group,
            on_home_updated=self._on_home_updated,
        )
        self.executor_helper = WaypointExecutor()

        # Subscribe to local pose (BEST_EFFORT matches MAVROS2 sensor QoS)
        position_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            depth=10,
        )
        self._pose_sub = self.create_subscription(
            PoseStamped,
            'local_position/pose',
            self._pose_callback,
            position_qos,
            callback_group=self._callback_group,
        )

        # Subscribe to control node UAVState
        self._state_sub = self.create_subscription(
            UAVState,
            'uav_state',
            self._uav_state_callback,
            10,
            callback_group=self._callback_group,
        )

        # Publish setpoints to multi_uav_control (NOT directly to MAVROS)
        self._setpoint_pub = self.create_publisher(
            PoseStamped,
            'control/position_setpoint',
            10,
        )

        # Action Server
        self._action_server = ActionServer(
            self,
            NavigateToWaypoint,
            'navigate_to_waypoint',
            execute_callback=self._execute_callback,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._callback_group,
        )

        self.get_logger().info(
            f'NavigationNode started in namespace: {self.get_namespace()}'
        )

    # --------------------------------------------------
    # TELEMETRY CALLBACKS
    # --------------------------------------------------

    def _on_home_updated(self, origin: GlobalPoint) -> None:
        if not self.transformer.has_origin:
            self.transformer.set_origin(origin)
            self.get_logger().info(
                'GPS home origin configured for coordinate transformer: '
                f'lat={origin.latitude:.6f}, lon={origin.longitude:.6f}'
            )

    def _pose_callback(self, msg: PoseStamped) -> None:
        pos = msg.pose.position
        with self._state_lock:
            self._current_position = LocalPoint(
                x=float(pos.x),
                y=float(pos.y),
                z=float(pos.z),
            )

    def _uav_state_callback(self, msg: UAVState) -> None:
        with self._state_lock:
            self._uav_state_received = True
            self._uav_connected = bool(msg.connected)
            self._uav_armed = bool(msg.armed)
            self._uav_flying = bool(msg.flying)
            self._uav_flight_mode = str(msg.flight_mode)
            self._uav_status = str(msg.status)
            self._uav_emergency_active = bool(msg.emergency_active)

    def _snapshot_telemetry(self):
        with self._state_lock:
            return (
                self._current_position,
                self._uav_state_received,
                self._uav_connected,
                self._uav_flying,
                self._uav_flight_mode,
                self._uav_status,
                self._uav_emergency_active,
            )

    # --------------------------------------------------
    # ACTION SERVER CALLBACKS
    # --------------------------------------------------

    def _goal_callback(self, goal_request: NavigateToWaypoint.Goal) -> GoalResponse:
        if goal_request.frame_type not in (
            NavigateToWaypoint.Goal.FRAME_LOCAL_ENU,
            NavigateToWaypoint.Goal.FRAME_GLOBAL_WGS84,
        ):
            self.get_logger().warning(
                f'Rejecting goal with unsupported frame_type: '
                f'{goal_request.frame_type}'
            )
            return GoalResponse.REJECT

        with self._goal_lock:
            if self._goal_active:
                self.get_logger().warning(
                    'Rejecting waypoint goal: another waypoint is already active.'
                )
                return GoalResponse.REJECT
            self._goal_active = True

        return GoalResponse.ACCEPT

    def _cancel_callback(self, _goal_handle) -> CancelResponse:
        self.get_logger().info('Waypoint cancellation requested.')
        return CancelResponse.ACCEPT

    def _resolve_target(
        self,
        goal: NavigateToWaypoint.Goal
    ) -> tuple[Optional[LocalPoint], str]:
        if goal.frame_type == NavigateToWaypoint.Goal.FRAME_LOCAL_ENU:
            return (
                LocalPoint(
                    x=float(goal.target_position.x),
                    y=float(goal.target_position.y),
                    z=float(goal.target_position.z),
                ),
                '',
            )

        if goal.frame_type == NavigateToWaypoint.Goal.FRAME_GLOBAL_WGS84:
            if not self.transformer.has_origin:
                return (
                    None,
                    'Global WGS84 navigation requires a valid home position origin.',
                )
            global_target = GlobalPoint(
                latitude=float(goal.target_latitude),
                longitude=float(goal.target_longitude),
                relative_altitude=float(goal.target_altitude),
            )
            return self.transformer.global_to_local(global_target), ''

        return None, f'Unsupported frame_type: {goal.frame_type}'

    def _check_flight_preconditions(self) -> tuple[bool, str]:
        (
            current_pos,
            state_received,
            connected,
            _flying,
            flight_mode,
            status,
            emergency_active,
        ) = self._snapshot_telemetry()

        if not state_received:
            return False, 'No UAVState telemetry received from uav_node.'

        if not connected:
            return False, 'FCU is not connected.'

        if emergency_active:
            return False, 'Emergency override (RTL/LAND) is active.'

        if status != 'FLYING':
            return (
                False,
                f'UAV must be in FLYING status to navigate (current: {status}).',
            )

        if flight_mode != 'GUIDED':
            return (
                False,
                f'UAV must be in GUIDED mode to navigate (current: {flight_mode}).',
            )

        if current_pos is None:
            return False, 'No local_position/pose telemetry received yet.'

        return True, ''

    def _publish_setpoint(self, target: LocalPoint) -> None:
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        ns = self.get_namespace().strip('/')
        msg.header.frame_id = f'{ns}/map' if ns else 'map'
        msg.pose.position.x = target.x
        msg.pose.position.y = target.y
        msg.pose.position.z = target.z
        msg.pose.orientation.w = 1.0

        self._setpoint_pub.publish(msg)

    def _make_result(
        self,
        success: bool,
        message: str,
        final_distance: float
    ) -> NavigateToWaypoint.Result:
        result = NavigateToWaypoint.Result()
        result.success = success
        result.message = message
        result.final_distance = float(final_distance)
        return result

    def _execute_callback(self, goal_handle) -> NavigateToWaypoint.Result:
        goal = goal_handle.request
        period = 1.0 / self.setpoint_rate_hz

        try:
            target_point, resolve_error = self._resolve_target(goal)
            if target_point is None:
                goal_handle.abort()
                return self._make_result(False, resolve_error, -1.0)

            ok, reason = self._check_flight_preconditions()
            if not ok:
                self.get_logger().warning(f'Navigation aborted before start: {reason}')
                goal_handle.abort()
                return self._make_result(False, reason, -1.0)

            acceptance_radius = (
                float(goal.acceptance_radius)
                if goal.acceptance_radius > 0.0
                else self.default_acceptance_radius
            )
            timeout_sec = (
                float(goal.timeout_sec)
                if goal.timeout_sec > 0.0
                else self.default_timeout_sec
            )

            waypoint = LocalWaypoint(
                target=target_point,
                acceptance_radius=acceptance_radius,
                timeout_sec=timeout_sec,
            )

            self.executor_helper.start(waypoint)
            disconnect_since: Optional[float] = None
            self.get_logger().info(
                'Starting waypoint navigation to '
                f'({target_point.x:.2f}, {target_point.y:.2f}, {target_point.z:.2f}) '
                f'radius={acceptance_radius:.2f}m timeout={timeout_sec:.1f}s'
            )

            while rclpy.ok():
                if goal_handle.is_cancel_requested:
                    self.executor_helper.mark_cancelled()
                    goal_handle.canceled()
                    dist = (
                        self.executor_helper.last_distance
                        if self.executor_helper.last_distance < float('inf')
                        else -1.0
                    )
                    self.get_logger().info('Waypoint navigation cancelled.')
                    return self._make_result(False, 'Navigation cancelled.', dist)

                (
                    current_pos,
                    _state_received,
                    connected,
                    _flying,
                    flight_mode,
                    status,
                    emergency_active,
                ) = self._snapshot_telemetry()

                # Immediate abort on emergency override (0 ms delay)
                if emergency_active:
                    self.executor_helper.mark_aborted()
                    goal_handle.abort()
                    dist = (
                        self.executor_helper.last_distance
                        if self.executor_helper.last_distance < float('inf')
                        else -1.0
                    )
                    reason = 'Emergency override (RTL/LAND) is active.'
                    self.get_logger().warning(f'Waypoint navigation aborted: {reason}')
                    return self._make_result(False, f'Navigation aborted: {reason}', dist)

                # Brief grace window for transient FCU heartbeat hiccups under sim CPU load
                if not connected:
                    now = time.monotonic()
                    if disconnect_since is None:
                        disconnect_since = now
                        self.get_logger().warning(
                            'Transient FCU disconnect detected during navigation; '
                            f'waiting up to {self.connection_loss_grace_sec:.1f}s...'
                        )
                    elif now - disconnect_since >= self.connection_loss_grace_sec:
                        self.executor_helper.mark_aborted()
                        goal_handle.abort()
                        dist = (
                            self.executor_helper.last_distance
                            if self.executor_helper.last_distance < float('inf')
                            else -1.0
                        )
                        reason = 'FCU connection lost.'
                        self.get_logger().warning(
                            f'Waypoint navigation aborted: {reason}'
                        )
                        return self._make_result(
                            False,
                            f'Navigation aborted: {reason}',
                            dist,
                        )
                    time.sleep(period)
                    continue

                if disconnect_since is not None:
                    self.get_logger().info(
                        'FCU connection restored during navigation.'
                    )
                    disconnect_since = None

                if status != 'FLYING' or flight_mode != 'GUIDED':
                    self.executor_helper.mark_aborted()
                    goal_handle.abort()
                    dist = (
                        self.executor_helper.last_distance
                        if self.executor_helper.last_distance < float('inf')
                        else -1.0
                    )
                    reason = (
                        f'Flight precondition lost (status={status}, mode={flight_mode}).'
                    )
                    self.get_logger().warning(f'Waypoint navigation aborted: {reason}')
                    return self._make_result(
                        False,
                        f'Navigation aborted: {reason}',
                        dist,
                    )

                if current_pos is None:
                    time.sleep(period)
                    continue

                # Forward setpoint to multi_uav_control
                self._publish_setpoint(target_point)

                evaluation = self.executor_helper.evaluate(current_pos)

                feedback = NavigateToWaypoint.Feedback()
                feedback.current_position = Point(
                    x=current_pos.x,
                    y=current_pos.y,
                    z=current_pos.z,
                )
                feedback.distance_remaining = float(evaluation.distance_remaining)
                feedback.elapsed_time = float(evaluation.elapsed_time)
                goal_handle.publish_feedback(feedback)

                if evaluation.state == WaypointExecutionState.REACHED:
                    goal_handle.succeed()
                    self.get_logger().info(
                        'Waypoint reached! '
                        f'final_distance={evaluation.distance_remaining:.3f}m '
                        f'elapsed={evaluation.elapsed_time:.1f}s'
                    )
                    return self._make_result(
                        True,
                        'Waypoint reached.',
                        evaluation.distance_remaining,
                    )

                if evaluation.state == WaypointExecutionState.TIMED_OUT:
                    goal_handle.abort()
                    self.get_logger().warning(
                        'Waypoint navigation timed out. '
                        f'remaining={evaluation.distance_remaining:.2f}m'
                    )
                    return self._make_result(
                        False,
                        'Waypoint navigation timed out.',
                        evaluation.distance_remaining,
                    )

                time.sleep(period)

            goal_handle.abort()
            return self._make_result(False, 'ROS shutdown during navigation.', -1.0)

        finally:
            self.executor_helper.reset()
            with self._goal_lock:
                self._goal_active = False


def main(args=None) -> None:
    rclpy.init(args=args)

    node = NavigationNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
