import threading
import time
from typing import Dict, Optional, Tuple
import uuid

from geometry_msgs.msg import Point
from multi_uav_interfaces.action import ExecuteMission, NavigateToWaypoint
from multi_uav_interfaces.msg import MissionStatus, UAVState
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import SetBool, Trigger

from .base_mission import (
    MissionConfig,
    MissionLifecycleState,
    MissionProgress,
    MissionType,
    WaypointSpec,
)
from .navigation_mission import NavigationMission
from .route_generators import (
    generate_grid_search_route,
    generate_patrol_route,
)


def _normalize_namespace(raw_ns: str) -> str:
    return raw_ns.strip().strip('/')


class _UAVChannel:
    """Lazy per-UAV ROS 2 communication bundle (Action client + state + services)."""

    def __init__(
        self,
        node: Node,
        uav_namespace: str,
        callback_group: ReentrantCallbackGroup,
    ) -> None:
        self.namespace = uav_namespace
        self._lock = threading.Lock()

        self._state_received = False
        self._connected = False
        self._armed = False
        self._flying = False
        self._flight_mode = 'UNKNOWN'
        self._status = 'DISCONNECTED'
        self._emergency_active = False
        self._altitude = 0.0
        self._state_seq = 0

        self.nav_client = ActionClient(
            node,
            NavigateToWaypoint,
            f'/{uav_namespace}/navigate_to_waypoint',
            callback_group=callback_group,
        )

        self.arm_client = node.create_client(
            SetBool,
            f'/{uav_namespace}/arm',
            callback_group=callback_group,
        )
        self.takeoff_client = node.create_client(
            Trigger,
            f'/{uav_namespace}/takeoff',
            callback_group=callback_group,
        )
        self.land_client = node.create_client(
            Trigger,
            f'/{uav_namespace}/land',
            callback_group=callback_group,
        )

        self._state_sub = node.create_subscription(
            UAVState,
            f'/{uav_namespace}/uav_state',
            self._state_callback,
            10,
            callback_group=callback_group,
        )

    def _state_callback(self, msg: UAVState) -> None:
        with self._lock:
            self._state_received = True
            self._connected = bool(msg.connected)
            self._armed = bool(msg.armed)
            self._flying = bool(msg.flying)
            self._flight_mode = str(msg.flight_mode)
            self._status = str(msg.status)
            self._emergency_active = bool(msg.emergency_active)
            self._altitude = float(msg.position.z)
            self._state_seq += 1

    @property
    def state_seq(self) -> int:
        with self._lock:
            return self._state_seq

    def snapshot(self) -> Tuple[bool, bool, bool, bool, str, str, bool, float]:
        with self._lock:
            return (
                self._state_received,
                self._connected,
                self._armed,
                self._flying,
                self._flight_mode,
                self._status,
                self._emergency_active,
                self._altitude,
            )


class MissionManager(Node):
    """
    Central Multi-UAV Mission Manager.

    Provides the '/mission_manager/execute_mission' Action server and publishes
    lifecycle updates on '/mission_manager/mission_status'. Supports concurrent
    independent missions across different UAV namespaces while enforcing single
    active mission per UAV and immediate emergency RTL/LAND interruption.
    """

    def __init__(self) -> None:
        super().__init__('mission_manager')

        self.declare_parameter('default_acceptance_radius', 0.5)
        self.declare_parameter('default_waypoint_timeout_sec', 60.0)
        self.declare_parameter('default_lane_spacing', 4.0)
        self.declare_parameter('default_cruise_altitude', 5.0)
        self.declare_parameter('nav_server_wait_sec', 5.0)

        self.default_acceptance_radius = float(
            self.get_parameter('default_acceptance_radius').value
        )
        self.default_waypoint_timeout_sec = float(
            self.get_parameter('default_waypoint_timeout_sec').value
        )
        self.default_lane_spacing = float(
            self.get_parameter('default_lane_spacing').value
        )
        self.default_cruise_altitude = float(
            self.get_parameter('default_cruise_altitude').value
        )
        self.nav_server_wait_sec = float(
            self.get_parameter('nav_server_wait_sec').value
        )

        self._callback_group = ReentrantCallbackGroup()
        self._channels_lock = threading.Lock()
        self._active_lock = threading.Lock()

        self._channels: Dict[str, _UAVChannel] = {}
        self._active_uavs: set[str] = set()

        self._status_pub = self.create_publisher(
            MissionStatus,
            '~/mission_status',
            10,
        )

        self._action_server = ActionServer(
            self,
            ExecuteMission,
            '~/execute_mission',
            execute_callback=self._execute_callback,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._callback_group,
        )

        self.get_logger().info(
            'MissionManager started. Action server: /mission_manager/execute_mission'
        )

    def _get_channel(self, uav_ns: str) -> _UAVChannel:
        with self._channels_lock:
            channel = self._channels.get(uav_ns)
            if channel is None:
                channel = _UAVChannel(self, uav_ns, self._callback_group)
                self._channels[uav_ns] = channel
            return channel

    def _publish_status(self, progress: MissionProgress) -> None:
        msg = MissionStatus()
        msg.mission_id = progress.mission_id
        msg.uav_namespace = progress.uav_namespace
        msg.mission_type = int(progress.mission_type.value)
        msg.state = progress.state.name
        msg.current_waypoint_index = int(progress.current_waypoint_index)
        msg.total_waypoints = int(progress.total_waypoints)
        msg.progress_percent = float(progress.progress_percent)
        msg.message = progress.message
        self._status_pub.publish(msg)

    def _publish_feedback(
        self,
        goal_handle,
        progress: MissionProgress,
        current_distance: float,
    ) -> None:
        fb = ExecuteMission.Feedback()
        fb.mission_id = progress.mission_id
        fb.uav_namespace = progress.uav_namespace
        fb.state = progress.state.name
        fb.current_waypoint_index = int(progress.current_waypoint_index)
        fb.total_waypoints = int(progress.total_waypoints)
        fb.progress_percent = float(progress.progress_percent)
        fb.current_waypoint_distance = float(current_distance)
        fb.status_message = progress.message
        goal_handle.publish_feedback(fb)

    def _make_result(
        self,
        success: bool,
        final_state: MissionLifecycleState,
        message: str,
        completed_waypoints: int,
        total_waypoints: int,
    ) -> ExecuteMission.Result:
        res = ExecuteMission.Result()
        res.success = success
        res.final_state = final_state.name
        res.message = message
        res.completed_waypoints = int(completed_waypoints)
        res.total_waypoints = int(total_waypoints)
        return res

    # --------------------------------------------------
    # ACTION SERVER CALLBACKS
    # --------------------------------------------------

    def _goal_callback(self, goal_request: ExecuteMission.Goal) -> GoalResponse:
        uav_ns = _normalize_namespace(goal_request.uav_namespace)
        if not uav_ns:
            self.get_logger().warning(
                'Rejecting mission goal: uav_namespace is empty.'
            )
            return GoalResponse.REJECT

        if goal_request.mission_type not in (
            ExecuteMission.Goal.MISSION_WAYPOINT_LIST,
            ExecuteMission.Goal.MISSION_GRID_SEARCH,
            ExecuteMission.Goal.MISSION_PATROL,
        ):
            self.get_logger().warning(
                f'Rejecting mission goal: unsupported mission_type '
                f'{goal_request.mission_type}.'
            )
            return GoalResponse.REJECT

        with self._active_lock:
            if uav_ns in self._active_uavs:
                self.get_logger().warning(
                    f'Rejecting mission goal: {uav_ns} already has an active mission.'
                )
                return GoalResponse.REJECT
            self._active_uavs.add(uav_ns)

        return GoalResponse.ACCEPT

    def _cancel_callback(self, _goal_handle) -> CancelResponse:
        self.get_logger().info('Mission cancellation requested.')
        return CancelResponse.ACCEPT

    def _build_mission_config(
        self,
        goal: ExecuteMission.Goal,
        uav_ns: str,
    ) -> MissionConfig:
        mission_id = (
            goal.mission_id.strip()
            if goal.mission_id.strip()
            else f'mission_{uav_ns}_{uuid.uuid4().hex[:6]}'
        )
        mission_type = MissionType(int(goal.mission_type))
        acceptance_radius = (
            float(goal.acceptance_radius)
            if goal.acceptance_radius > 0.0
            else self.default_acceptance_radius
        )
        waypoint_timeout = (
            float(goal.waypoint_timeout_sec)
            if goal.waypoint_timeout_sec > 0.0
            else self.default_waypoint_timeout_sec
        )
        cruise_alt = (
            float(goal.cruise_altitude)
            if goal.cruise_altitude > 0.0
            else self.default_cruise_altitude
        )

        if mission_type == MissionType.WAYPOINT_LIST:
            waypoints = tuple(
                WaypointSpec(x=float(pt.x), y=float(pt.y), z=float(pt.z))
                for pt in goal.waypoints
            )
        elif mission_type == MissionType.GRID_SEARCH:
            lane_spacing = (
                float(goal.lane_spacing)
                if goal.lane_spacing > 0.0
                else self.default_lane_spacing
            )
            waypoints = generate_grid_search_route(
                origin_x=float(goal.area_origin.x),
                origin_y=float(goal.area_origin.y),
                width=float(goal.area_width),
                height=float(goal.area_height),
                altitude=cruise_alt,
                lane_spacing=lane_spacing,
            )
        elif mission_type == MissionType.PATROL:
            waypoints = generate_patrol_route(
                origin_x=float(goal.area_origin.x),
                origin_y=float(goal.area_origin.y),
                width=float(goal.area_width),
                height=float(goal.area_height),
                altitude=cruise_alt,
            )
        else:
            raise ValueError(f'Unsupported mission_type: {goal.mission_type}')

        return MissionConfig(
            mission_id=mission_id,
            uav_namespace=uav_ns,
            mission_type=mission_type,
            waypoints=waypoints,
            acceptance_radius=acceptance_radius,
            waypoint_timeout_sec=waypoint_timeout,
            auto_takeoff=bool(goal.auto_takeoff),
            land_on_complete=bool(goal.land_on_complete),
        )

    def _call_service_sync(
        self,
        client,
        request,
        timeout_sec: float = 5.0,
    ) -> Tuple[bool, str]:
        if not client.wait_for_service(timeout_sec=timeout_sec):
            return False, f'Service not available: {client.srv_name}'

        future = client.call_async(request)
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            time.sleep(0.05)

        if not future.done():
            return False, f'Service call timed out: {client.srv_name}'

        response = future.result()
        return bool(response.success), str(response.message)

    def _ensure_airborne(
        self,
        channel: _UAVChannel,
        mission: NavigationMission,
        goal_handle,
    ) -> Tuple[bool, str]:
        """Optional auto-arm + auto-takeoff helper with cold-boot ARM retries."""
        deadline = time.monotonic() + 30.0
        while rclpy.ok() and time.monotonic() < deadline:
            if goal_handle.is_cancel_requested:
                return False, 'Mission cancelled while waiting for FCU connection.'
            state_received, connected, _, _, _, _, _, alt = channel.snapshot()
            if state_received and connected and alt > 0.01:
                break
            time.sleep(0.2)

        state_received, connected, armed, _flying, _mode, status, emergency, _alt = (
            channel.snapshot()
        )
        if not state_received or not connected:
            return False, f'{channel.namespace} is not connected to FCU.'
        if emergency:
            return False, f'{channel.namespace} has emergency override active.'
        if status == 'FLYING':
            return True, 'UAV already airborne.'

        if not armed:
            max_arm_attempts = 3
            for attempt in range(1, max_arm_attempts + 1):
                if goal_handle.is_cancel_requested:
                    return False, 'Mission cancelled during auto-arm.'

                self.get_logger().info(
                    f'[{mission.config.mission_id}] Auto-arming '
                    f'{channel.namespace} (attempt {attempt}/{max_arm_attempts})...'
                )
                seq_before = channel.state_seq
                arm_req = SetBool.Request()
                arm_req.data = True
                ok, msg = self._call_service_sync(channel.arm_client, arm_req)
                if not ok:
                    if attempt < max_arm_attempts:
                        time.sleep(4.0)
                        continue
                    return False, f'Auto-arm failed: {msg}'

                arm_start = time.monotonic()
                arm_deadline = arm_start + 22.0
                arm_failed = False
                while rclpy.ok() and time.monotonic() < arm_deadline:
                    if goal_handle.is_cancel_requested:
                        return False, 'Mission cancelled during auto-arm.'
                    _, _, is_armed, _, _, st, em, _ = channel.snapshot()
                    if em:
                        return False, 'Emergency override activated during auto-arm.'
                    if is_armed:
                        break
                    # Ignore stale ERROR snapshots from before the service call
                    if (
                        st == 'ERROR'
                        and channel.state_seq > seq_before
                        and (time.monotonic() - arm_start) >= 0.5
                    ):
                        arm_failed = True
                        break
                    time.sleep(0.2)

                if channel.snapshot()[2]:
                    break

                if attempt < max_arm_attempts:
                    reason = 'ERROR state' if arm_failed else 'timeout'
                    self.get_logger().warning(
                        f'[{mission.config.mission_id}] Auto-arm attempt '
                        f'{attempt} for {channel.namespace} failed ({reason}); '
                        'retrying in 4s...'
                    )
                    time.sleep(4.0)

            if not channel.snapshot()[2]:
                return (
                    False,
                    f'Auto-arm failed for {channel.namespace} after '
                    f'{max_arm_attempts} attempts (wait for EKF/gyro init).',
                )

        self.get_logger().info(
            f'[{mission.config.mission_id}] Auto-taking off {channel.namespace}...'
        )
        seq_before = channel.state_seq
        takeoff_req = Trigger.Request()
        ok, msg = self._call_service_sync(channel.takeoff_client, takeoff_req)
        if not ok:
            return False, f'Auto-takeoff failed: {msg}'

        takeoff_start = time.monotonic()
        takeoff_deadline = takeoff_start + 60.0
        while rclpy.ok() and time.monotonic() < takeoff_deadline:
            if goal_handle.is_cancel_requested:
                return False, 'Mission cancelled during auto-takeoff.'
            _, _, _, _, _, st, em, _ = channel.snapshot()
            if em:
                return False, 'Emergency override activated during auto-takeoff.'
            if st == 'FLYING':
                return True, 'Auto-takeoff confirmed.'
            # Ignore stale ERROR snapshots from before the service call
            if (
                st == 'ERROR'
                and channel.state_seq > seq_before
                and (time.monotonic() - takeoff_start) >= 0.5
            ):
                return False, 'Auto-takeoff entered ERROR state.'
            time.sleep(0.2)

        return False, 'Timed out waiting for FLYING status during auto-takeoff.'

    def _execute_single_waypoint(
        self,
        channel: _UAVChannel,
        mission: NavigationMission,
        waypoint: WaypointSpec,
        goal_handle,
    ) -> Tuple[str, str]:
        """
        Send one NavigateToWaypoint goal and wait until completion, cancellation,
        or emergency abort.

        Returns (outcome, message) where outcome is one of:
            'SUCCEEDED', 'CANCELLED', 'EMERGENCY', 'FAILED'
        """
        if not channel.nav_client.wait_for_server(
            timeout_sec=self.nav_server_wait_sec
        ):
            return (
                'FAILED',
                f'Navigation action server unavailable for {channel.namespace}.',
            )

        nav_goal = NavigateToWaypoint.Goal()
        nav_goal.frame_type = NavigateToWaypoint.Goal.FRAME_LOCAL_ENU
        nav_goal.target_position = Point(x=waypoint.x, y=waypoint.y, z=waypoint.z)
        nav_goal.acceptance_radius = float(mission.config.acceptance_radius)
        nav_goal.timeout_sec = float(mission.config.waypoint_timeout_sec)

        last_distance = [-1.0]

        def on_nav_feedback(feedback_msg) -> None:
            dist = float(feedback_msg.feedback.distance_remaining)
            last_distance[0] = dist
            self._publish_feedback(goal_handle, mission.get_status(), dist)

        send_future = channel.nav_client.send_goal_async(
            nav_goal,
            feedback_callback=on_nav_feedback,
        )

        while rclpy.ok() and not send_future.done():
            if goal_handle.is_cancel_requested:
                return 'CANCELLED', 'Mission cancelled before waypoint goal accepted.'
            if channel.snapshot()[6]:
                return 'EMERGENCY', 'Emergency override active.'
            time.sleep(0.05)

        if not send_future.done():
            return 'FAILED', 'ROS shutdown while sending waypoint goal.'

        nav_goal_handle = send_future.result()
        if nav_goal_handle is None or not nav_goal_handle.accepted:
            return (
                'FAILED',
                f'{channel.namespace} rejected NavigateToWaypoint goal.',
            )

        result_future = nav_goal_handle.get_result_async()
        cancel_sent = False

        while rclpy.ok() and not result_future.done():
            if goal_handle.is_cancel_requested:
                if not cancel_sent:
                    nav_goal_handle.cancel_goal_async()
                    cancel_sent = True
                time.sleep(0.05)
                continue

            if channel.snapshot()[6]:
                if not cancel_sent:
                    nav_goal_handle.cancel_goal_async()
                    cancel_sent = True
                return (
                    'EMERGENCY',
                    f'Emergency override (RTL/LAND) active on {channel.namespace}.',
                )

            time.sleep(0.05)

        if cancel_sent and goal_handle.is_cancel_requested:
            return 'CANCELLED', 'Mission cancelled by request.'

        if not result_future.done():
            return 'FAILED', 'ROS shutdown while executing waypoint.'

        wrapped_result = result_future.result()
        nav_result = wrapped_result.result

        if nav_result.success:
            return 'SUCCEEDED', str(nav_result.message)

        return 'FAILED', str(nav_result.message)

    def _execute_callback(self, goal_handle) -> ExecuteMission.Result:
        goal = goal_handle.request
        uav_ns = _normalize_namespace(goal.uav_namespace)
        mission: Optional[NavigationMission] = None

        try:
            try:
                config = self._build_mission_config(goal, uav_ns)
                mission = NavigationMission(config)
                mission.initialize()
            except ValueError as exc:
                self.get_logger().warning(f'Invalid mission config for {uav_ns}: {exc}')
                goal_handle.abort()
                return self._make_result(
                    False,
                    MissionLifecycleState.FAILED,
                    f'Invalid mission configuration: {exc}',
                    0,
                    0,
                )

            channel = self._get_channel(uav_ns)
            self._publish_status(mission.get_status())
            self._publish_feedback(goal_handle, mission.get_status(), -1.0)

            self.get_logger().info(
                f'Mission [{config.mission_id}] ({config.mission_type.name}) '
                f'ready for {uav_ns} with {len(mission.waypoints)} waypoint(s).'
            )

            if config.auto_takeoff:
                ok, msg = self._ensure_airborne(channel, mission, goal_handle)
                if not ok:
                    if goal_handle.is_cancel_requested:
                        mission.cancel(msg)
                        self._publish_status(mission.get_status())
                        goal_handle.canceled()
                        return self._make_result(
                            False,
                            MissionLifecycleState.CANCELLED,
                            msg,
                            0,
                            len(mission.waypoints),
                        )
                    mission.fail(msg)
                    self._publish_status(mission.get_status())
                    goal_handle.abort()
                    return self._make_result(
                        False,
                        MissionLifecycleState.FAILED,
                        msg,
                        0,
                        len(mission.waypoints),
                    )

            mission.start()
            self._publish_status(mission.get_status())
            self._publish_feedback(goal_handle, mission.get_status(), -1.0)

            current_wp = mission.current_waypoint
            while current_wp is not None and rclpy.ok():
                status_before = mission.get_status()
                self.get_logger().info(
                    f'[{config.mission_id}] {uav_ns} -> WP '
                    f'{status_before.current_waypoint_index + 1}/'
                    f'{status_before.total_waypoints}: '
                    f'({current_wp.x:.2f}, {current_wp.y:.2f}, {current_wp.z:.2f})'
                )

                outcome, detail = self._execute_single_waypoint(
                    channel,
                    mission,
                    current_wp,
                    goal_handle,
                )

                if outcome == 'SUCCEEDED':
                    current_wp = mission.advance_waypoint()
                    progress = mission.get_status()
                    self._publish_status(progress)
                    self._publish_feedback(goal_handle, progress, 0.0)
                    continue

                if outcome == 'CANCELLED':
                    mission.cancel(detail)
                    progress = mission.get_status()
                    self._publish_status(progress)
                    goal_handle.canceled()
                    return self._make_result(
                        False,
                        MissionLifecycleState.CANCELLED,
                        detail,
                        progress.completed_waypoints,
                        progress.total_waypoints,
                    )

                mission.fail(detail)
                progress = mission.get_status()
                self._publish_status(progress)
                goal_handle.abort()
                return self._make_result(
                    False,
                    MissionLifecycleState.FAILED,
                    detail,
                    progress.completed_waypoints,
                    progress.total_waypoints,
                )

            progress = mission.get_status()
            if progress.state != MissionLifecycleState.COMPLETED:
                mission.fail('ROS shutdown during mission execution.')
                progress = mission.get_status()
                self._publish_status(progress)
                goal_handle.abort()
                return self._make_result(
                    False,
                    MissionLifecycleState.FAILED,
                    progress.message,
                    progress.completed_waypoints,
                    progress.total_waypoints,
                )

            if config.land_on_complete:
                ok, land_msg = self._call_service_sync(
                    channel.land_client,
                    Trigger.Request(),
                )
                self.get_logger().info(
                    f'[{config.mission_id}] land_on_complete for {uav_ns}: '
                    f'ok={ok}, msg={land_msg}'
                )

            goal_handle.succeed()
            self.get_logger().info(
                f'Mission [{config.mission_id}] COMPLETED for {uav_ns} '
                f'({progress.completed_waypoints}/{progress.total_waypoints} waypoints).'
            )
            return self._make_result(
                True,
                MissionLifecycleState.COMPLETED,
                progress.message,
                progress.completed_waypoints,
                progress.total_waypoints,
            )

        finally:
            with self._active_lock:
                self._active_uavs.discard(uav_ns)


def main(args=None) -> None:
    rclpy.init(args=args)

    node = MissionManager()
    executor = MultiThreadedExecutor(num_threads=8)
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
