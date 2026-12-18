import time

from enum import Enum, auto
from typing import Optional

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
    RTL = auto()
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
        self.emergency_active = False
        self.last_error_message = ''

        # Active operation
        self.active_operation = None
        self.operation_deadline = None

        # Timeout values in seconds
        self.operation_timeouts = {
            'ARM': 20.0,
            'DISARM': 20.0,
            'TAKEOFF': 60.0,
            'LAND': 90.0,
            'RTL': 120.0,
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
            self.emergency_active = False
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

        # GUIDED mode confirmation for TAKEOFF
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
            self.emergency_active = False
            self._complete_operation(
                UAVStatus.LANDED,
                'Landing confirmed by altitude telemetry.'
            )
            return

        # RTL confirmation
        if (
            self.active_operation == 'RTL'
            and self.status == UAVStatus.RTL
            and self.altitude <= 0.3
        ):
            self.emergency_active = False
            self._complete_operation(
                UAVStatus.LANDED,
                'RTL landing confirmed by altitude telemetry.'
            )
            return

        # Update idle state from telemetry while preserving latched states.
        if self.active_operation is None:
            if self.status == UAVStatus.ERROR:
                return

            if self.status == UAVStatus.LANDED:
                if not self.armed:
                    self.status = UAVStatus.STANDBY
                elif self.altitude > 0.5:
                    self.status = UAVStatus.FLYING
                return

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

    def _error_state_message(self) -> str:
        if self.last_error_message:
            return (
                f'Controller is in ERROR state ({self.last_error_message}). '
                'Call reset_error first.'
            )
        return 'Controller is in ERROR state. Call reset_error first.'

    # --------------------------------------------------
    # ERROR RECOVERY
    # --------------------------------------------------

    def reset_error(self) -> OperationResult:

        if self.status != UAVStatus.ERROR:
            return OperationResult(
                True,
                f'Controller is not in ERROR state (current: {self.status.name}).'
            )

        self.last_error_message = ''
        self.emergency_active = False
        self._clear_active_operation()
        self._update_idle_status()

        self.node.get_logger().info(
            f'FSM ERROR cleared. Current status: {self.status.name}.'
        )

        return OperationResult(
            True,
            f'ERROR state cleared. Current status: {self.status.name}.'
        )

    # --------------------------------------------------
    # NAVIGATION SETPOINT ARBITRATION
    # --------------------------------------------------

    def send_navigation_setpoint(
        self,
        x: float,
        y: float,
        z: float,
        yaw: Optional[float] = None,
        frame_id: str = 'map'
    ) -> OperationResult:
        """
        Arbitrate and forward a navigation setpoint to the backend.

        Priority:
            1. Emergency RTL / Emergency LAND (blocks navigation)
            2. Active lifecycle flight operations (ARM/TAKEOFF/LAND/RTL)
            3. Navigation setpoints (only while FLYING in GUIDED mode)
        """

        if not self.connected:
            return OperationResult(
                False,
                'Navigation setpoint blocked: FCU is not connected.'
            )

        if self.emergency_active:
            return OperationResult(
                False,
                'Navigation setpoint blocked: emergency override is active.'
            )

        if self.status == UAVStatus.ERROR:
            return OperationResult(
                False,
                'Navigation setpoint blocked: controller is in ERROR state.'
            )

        if self.active_operation is not None:
            return OperationResult(
                False,
                f'Navigation setpoint blocked: {self.active_operation} is active.'
            )

        if self.status != UAVStatus.FLYING:
            return OperationResult(
                False,
                'Navigation setpoint blocked: '
                f'UAV status is {self.status.name}, expected FLYING.'
            )

        if self.flight_mode != 'GUIDED':
            return OperationResult(
                False,
                'Navigation setpoint blocked: '
                f'flight mode is {self.flight_mode}, expected GUIDED.'
            )

        sent = self.backend.send_position_setpoint(
            x=x,
            y=y,
            z=z,
            yaw=yaw,
            frame_id=frame_id
        )

        if not sent:
            return OperationResult(
                False,
                'Failed to forward position setpoint to backend.'
            )

        return OperationResult(
            True,
            'Position setpoint forwarded to backend.'
        )

    def _recover_from_error_for_retry(self) -> None:
        if self.status == UAVStatus.ERROR:
            self.node.get_logger().info(
                f'Auto-clearing previous ERROR ({self.last_error_message}) '
                'for new user command.'
            )
            self.last_error_message = ''
            self.emergency_active = False
            self._clear_active_operation()
            self._update_idle_status()

    # --------------------------------------------------
    # ARM / DISARM
    # --------------------------------------------------

    def request_arm(self, should_arm: bool) -> OperationResult:

        if not self.connected:
            return OperationResult(
                False,
                'FCU is not connected.'
            )

        self._recover_from_error_for_retry()

        if self.emergency_active:
            return OperationResult(
                False,
                'Emergency override is active.'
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

            self._begin_operation('ARM')

            if not self._send_arm():
                return OperationResult(
                    False,
                    'Failed to dispatch ARM request.'
                )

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

    def _send_arm(self) -> bool:

        if self.active_operation != 'ARM':
            return False

        self.status = UAVStatus.ARMING

        dispatched = self.backend.arm(
            lambda result: self._on_backend_result(
                'ARM',
                result
            )
        )

        if not dispatched:
            self._fail_operation(
                'Failed to dispatch ARM request.'
            )
            return False

        return True

    # --------------------------------------------------
    # TAKEOFF
    # --------------------------------------------------

    def request_takeoff(self) -> OperationResult:

        if not self.connected:
            return OperationResult(
                False,
                'FCU is not connected.'
            )

        self._recover_from_error_for_retry()

        if self.emergency_active:
            return OperationResult(
                False,
                'Emergency override is active.'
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
    # LAND / EMERGENCY LAND
    # --------------------------------------------------

    def request_land(self, emergency: bool = False) -> OperationResult:

        if not self.connected:
            return OperationResult(
                False,
                'FCU is not connected.'
            )

        if not emergency:
            self._recover_from_error_for_retry()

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
        else:
            if self.active_operation is not None:
                self.node.get_logger().warning(
                    f'Emergency LAND preempting active operation: '
                    f'{self.active_operation}'
                )
                self._clear_active_operation()
            self.emergency_active = True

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

        label = 'Emergency LAND' if emergency else 'LAND'
        return OperationResult(
            True,
            f'{label} request accepted for processing.'
        )

    # --------------------------------------------------
    # RTL (RETURN TO LAUNCH)
    # --------------------------------------------------

    def request_rtl(self, emergency: bool = True) -> OperationResult:

        if not self.connected:
            return OperationResult(
                False,
                'FCU is not connected.'
            )

        if not emergency:
            self._recover_from_error_for_retry()

            if self.active_operation is not None:
                return OperationResult(
                    False,
                    f'Another operation is active: '
                    f'{self.active_operation}'
                )
        else:
            if self.active_operation is not None:
                self.node.get_logger().warning(
                    f'Emergency RTL preempting active operation: '
                    f'{self.active_operation}'
                )
                self._clear_active_operation()
            self.emergency_active = True

        self.status = UAVStatus.RTL
        self._begin_operation('RTL')

        dispatched = self.backend.set_mode(
            'RTL',
            lambda result: self._on_backend_result(
                'RTL',
                result
            )
        )

        if not dispatched:
            return self._dispatch_failed('RTL')

        return OperationResult(
            True,
            'RTL request accepted for processing.'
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

        if operation == 'SET_GUIDED':
            expected_operation = 'TAKEOFF'
        elif operation == 'SET_GUIDED_ARM':
            expected_operation = 'ARM'
        else:
            expected_operation = operation

        if self.active_operation != expected_operation:
            return

        if not result.success:
            if operation == 'ARM' and self.armed:
                self._complete_operation(
                    UAVStatus.ARMED,
                    'ARM confirmed by telemetry despite delayed/rejected ACK.'
                )
                return

            self._fail_operation(result.message)
            return

        self.node.get_logger().info(result.message)

        # A successful service response is not physical
        # state confirmation. Wait for telemetry.

        if operation in ('SET_GUIDED', 'SET_GUIDED_ARM'):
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

        elif operation == 'RTL':
            self.node.get_logger().info(
                'Waiting for RTL landing confirmation.'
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
        self.last_error_message = message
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
