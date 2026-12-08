import time

from enum import Enum, auto

from rclpy.node import Node

from .autopilot.control_backend import ControlBackend
from .autopilot.operation_result import OperationResult


class UAVStatus(Enum):
    DISCONNECTED = auto()
    STANDBY = auto()
    ARMING = auto()
    ARMED = auto()
    DISARMING = auto()
    SETTING_GUIDED = auto()
    TAKING_OFF = auto()
    FLYING = auto()
    LANDING = auto()
    LANDED = auto()
    ERROR = auto()


class UAVController:

    def __init__(
        self,
        node: Node,
        backend: ControlBackend,
        takeoff_altitude: float = 5.0
    ):
        self.node = node
        self.backend = backend

        self.takeoff_altitude = float(takeoff_altitude)

        if self.takeoff_altitude <= 0.0:
            raise ValueError('Takeoff altitude must be positive.')

        # Telemetry
        self.connected = False
        self.armed = False
        self.flight_mode = 'UNKNOWN'
        self.altitude = 0.0

        # FSM
        self.status = UAVStatus.DISCONNECTED

        # Active operation
        self.active_operation = None
        self.operation_deadline = None

        # Timeout values in seconds
        self.operation_timeouts = {
            'ARM': 20.0,
            'DISARM': 20.0,
            'TAKEOFF': 60.0,
            'LAND': 90.0,
        }

        # Periodically check operation timeout.
        self.timeout_timer = self.node.create_timer(
            0.2,
            self._check_timeout
        )

        self.node.get_logger().info(
            'UAVController initialized.'
        )

    # --------------------------------------------------
    # TELEMETRY
    # --------------------------------------------------

    def update_telemetry(
        self,
        connected: bool,
        armed: bool,
        flight_mode: str,
        altitude: float
    ) -> None:

        self.connected = connected
        self.armed = armed
        self.flight_mode = flight_mode
        self.altitude = altitude

        if not self.connected:
            if self.status != UAVStatus.DISCONNECTED:
                self.node.get_logger().warning(
                    'FCU connection lost.'
                )

            self.status = UAVStatus.DISCONNECTED
            self._clear_active_operation()
            return

        # ARM confirmation
        if (
            self.active_operation == 'ARM'
            and self.armed
        ):
            self._complete_operation(
                UAVStatus.ARMED,
                'ARM confirmed by telemetry.'
            )
            return

        # DISARM confirmation
        if (
            self.active_operation == 'DISARM'
            and not self.armed
        ):
            self._complete_operation(
                UAVStatus.STANDBY,
                'DISARM confirmed by telemetry.'
            )
            return

        # GUIDED mode confirmation
        if (
            self.active_operation == 'TAKEOFF'
            and self.status == UAVStatus.SETTING_GUIDED
            and self.flight_mode == 'GUIDED'
        ):
            self.node.get_logger().info(
                'GUIDED mode confirmed. Starting takeoff.'
            )
            self._send_takeoff()
            return

        # TAKEOFF confirmation
        if (
            self.active_operation == 'TAKEOFF'
            and self.status == UAVStatus.TAKING_OFF
            and self.altitude >= max(
                0.5,
                self.takeoff_altitude * 0.8
            )
        ):
            self._complete_operation(
                UAVStatus.FLYING,
                'Takeoff confirmed by altitude telemetry.'
            )
            return

        # LAND confirmation
        if (
            self.active_operation == 'LAND'
            and self.status == UAVStatus.LANDING
            and self.altitude <= 0.3
        ):
            self._complete_operation(
                UAVStatus.LANDED,
                'Landing confirmed by altitude telemetry.'
            )
            return

        # Update idle state from telemetry.
        if self.active_operation is None:
            self._update_idle_status()

    def _update_idle_status(self) -> None:

        if not self.connected:
            self.status = UAVStatus.DISCONNECTED

        elif not self.armed:
            self.status = UAVStatus.STANDBY

        elif self.altitude > 0.5:
            self.status = UAVStatus.FLYING

        else:
            self.status = UAVStatus.ARMED

    # --------------------------------------------------
    # ARM / DISARM
    # --------------------------------------------------

    def request_arm(self, should_arm: bool) -> OperationResult:

        if not self.connected:
            return OperationResult(
                False,
                'FCU is not connected.'
            )

        if self.status == UAVStatus.ERROR:
            return OperationResult(
                False,
                'Controller is in ERROR state.'
            )

        if self.active_operation is not None:
            return OperationResult(
                False,
                f'Another operation is active: '
                f'{self.active_operation}'
            )

        if should_arm:

            if self.armed:
                return OperationResult(
                    True,
                    'UAV is already armed.'
                )

            if self.altitude > 0.5:
                return OperationResult(
                    False,
                    'Cannot arm while UAV is airborne.'
                )

            self.status = UAVStatus.ARMING
            self._begin_operation('ARM')

            dispatched = self.backend.arm(
                lambda result: self._on_backend_result(
                    'ARM',
                    result
                )
            )

            if not dispatched:
                return self._dispatch_failed('ARM')

            return OperationResult(
                True,
                'ARM request accepted for processing.'
            )

        # DISARM
        if not self.armed:
            return OperationResult(
                True,
                'UAV is already disarmed.'
            )

        if self.altitude > 0.5:
            return OperationResult(
                False,
                'Cannot disarm while UAV is airborne.'
            )

        self.status = UAVStatus.DISARMING
        self._begin_operation('DISARM')

        dispatched = self.backend.disarm(
            lambda result: self._on_backend_result(
                'DISARM',
                result
            )
        )

        if not dispatched:
            return self._dispatch_failed('DISARM')

        return OperationResult(
            True,
            'DISARM request accepted for processing.'
        )

    # --------------------------------------------------
    # TAKEOFF
    # --------------------------------------------------

    def request_takeoff(self) -> OperationResult:

        if not self.connected:
            return OperationResult(
                False,
                'FCU is not connected.'
            )

        if self.status == UAVStatus.ERROR:
            return OperationResult(
                False,
                'Controller is in ERROR state.'
            )

        if self.active_operation is not None:
            return OperationResult(
                False,
                f'Another operation is active: '
                f'{self.active_operation}'
            )

        if not self.armed:
            return OperationResult(
                False,
                'UAV must be armed before takeoff.'
            )

        if self.altitude > 0.5:
            return OperationResult(
                False,
                'UAV is already airborne.'
            )

        self._begin_operation('TAKEOFF')

        if self.flight_mode == 'GUIDED':
            if not self._send_takeoff():
                return OperationResult(
                    False,
                    'Failed to dispatch TAKEOFF request.'
                )
        else:
            self.status = UAVStatus.SETTING_GUIDED

            self.node.get_logger().info(
                f'Current mode: {self.flight_mode}. '
                'Requesting GUIDED mode.'
            )

            dispatched = self.backend.set_mode(
                'GUIDED',
                lambda result: self._on_backend_result(
                    'SET_GUIDED',
                    result
                )
            )

            if not dispatched:
                return self._dispatch_failed('TAKEOFF')

        return OperationResult(
            True,
            'TAKEOFF sequence accepted for processing.'
        )

    def _send_takeoff(self) -> bool:

        if self.active_operation != 'TAKEOFF':
            return False

        self.status = UAVStatus.TAKING_OFF

        dispatched = self.backend.takeoff(
            self.takeoff_altitude,
            lambda result: self._on_backend_result(
                'TAKEOFF',
                result
            )
        )

        if not dispatched:
            self._fail_operation(
                'Failed to dispatch TAKEOFF request.'
            )
            return False

        return True

    # --------------------------------------------------
    # LAND
    # --------------------------------------------------

    def request_land(self) -> OperationResult:

        if not self.connected:
            return OperationResult(
                False,
                'FCU is not connected.'
            )

        if self.status == UAVStatus.ERROR:
            return OperationResult(
                False,
                'Controller is in ERROR state.'
            )

        if self.active_operation is not None:
            return OperationResult(
                False,
                f'Another operation is active: '
                f'{self.active_operation}'
            )

        if not self.armed:
            return OperationResult(
                False,
                'UAV is not armed.'
            )

        if self.altitude <= 0.5:
            return OperationResult(
                True,
                'UAV is already on the ground.'
            )

        self.status = UAVStatus.LANDING
        self._begin_operation('LAND')

        dispatched = self.backend.land(
            lambda result: self._on_backend_result(
                'LAND',
                result
            )
        )

        if not dispatched:
            return self._dispatch_failed('LAND')

        return OperationResult(
            True,
            'LAND request accepted for processing.'
        )

    # --------------------------------------------------
    # BACKEND RESULT
    # --------------------------------------------------

    def _on_backend_result(
        self,
        operation: str,
        result: OperationResult
    ) -> None:

        if self.active_operation is None:
            return

        expected_operation = (
            'TAKEOFF'
            if operation == 'SET_GUIDED'
            else operation
        )

        if self.active_operation != expected_operation:
            return

        if not result.success:
            self._fail_operation(result.message)
            return

        self.node.get_logger().info(result.message)

        # A successful service response is not physical
        # state confirmation. Wait for telemetry.

        if operation == 'SET_GUIDED':
            self.node.get_logger().info(
                'Waiting for GUIDED mode telemetry.'
            )

        elif operation == 'TAKEOFF':
            self.node.get_logger().info(
                'Waiting for takeoff altitude confirmation.'
            )

        elif operation == 'LAND':
            self.node.get_logger().info(
                'Waiting for landing confirmation.'
            )

        elif operation == 'ARM':
            self.node.get_logger().info(
                'Waiting for armed telemetry.'
            )

        elif operation == 'DISARM':
            self.node.get_logger().info(
                'Waiting for disarmed telemetry.'
            )

    # --------------------------------------------------
    # OPERATION MANAGEMENT
    # --------------------------------------------------

    def _begin_operation(self, operation: str) -> None:

        self.active_operation = operation

        timeout = self.operation_timeouts[operation]

        self.operation_deadline = time.monotonic() + timeout

        self.node.get_logger().info(
            f'FSM operation started: {operation}'
        )

    def _clear_active_operation(self) -> None:

        self.active_operation = None
        self.operation_deadline = None

    def _complete_operation(
        self,
        new_status: UAVStatus,
        message: str
    ) -> None:

        self.status = new_status
        self._clear_active_operation()

        self.node.get_logger().info(
            f'FSM state changed: {new_status.name}. {message}'
        )

    def _dispatch_failed(self, operation: str) -> OperationResult:

        message = (
            f'Failed to dispatch {operation} request. '
            'Check MAVROS service availability.'
        )

        self._fail_operation(message)

        return OperationResult(
            False,
            message
        )

    def _fail_operation(self, message: str) -> None:

        self.status = UAVStatus.ERROR
        self._clear_active_operation()

        self.node.get_logger().error(
            f'FSM entered ERROR state: {message}'
        )

    def _check_timeout(self) -> None:

        if self.active_operation is None:
            return

        if self.operation_deadline is None:
            return

        if time.monotonic() >= self.operation_deadline:

            operation = self.active_operation

            self._fail_operation(
                f'{operation} operation timed out.'
            )