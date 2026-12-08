from typing import Callable

from mavros_msgs.srv import CommandBool, CommandTOL, SetMode
from rclpy.node import Node

from .control_backend import ControlBackend, CompletionCallback
from .operation_result import OperationResult


class ArduPilotBackend(ControlBackend):

    def __init__(self, node: Node):
        self.node = node

        # ARM / DISARM
        self.arm_client = node.create_client(
            CommandBool,
            'cmd/arming'
        )

        # TAKEOFF
        self.takeoff_client = node.create_client(
            CommandTOL,
            'cmd/takeoff'
        )

        # LAND
        self.land_client = node.create_client(
            CommandTOL,
            'cmd/land'
        )

        # FLIGHT MODE
        self.mode_client = node.create_client(
            SetMode,
            'set_mode'
        )

    def _send_request(
        self,
        client,
        request,
        service_name: str,
        on_complete: CompletionCallback,
        success_field: str
    ) -> bool:

        if not client.service_is_ready():
            self.node.get_logger().error(
                f'MAVROS service is not ready: {service_name}'
            )
            return False

        try:
            future = client.call_async(request)

            future.add_done_callback(
                lambda completed_future: self._handle_response(
                    completed_future,
                    service_name,
                    on_complete,
                    success_field
                )
            )

            return True

        except Exception as exc:
            self.node.get_logger().error(
                f'Failed to send {service_name} request: {exc}'
            )
            return False

    def _handle_response(
        self,
        future,
        service_name: str,
        on_complete: CompletionCallback,
        success_field: str
    ) -> None:

        try:
            response = future.result()
            success = bool(getattr(response, success_field))

            if success:
                message = f'{service_name} request accepted.'
            else:
                result_code = getattr(response, 'result', None)

                message = (
                    f'{service_name} request rejected. '
                    f'Result: {result_code}'
                )

            result = OperationResult(
                success=success,
                message=message
            )

        except Exception as exc:
            result = OperationResult(
                success=False,
                message=f'{service_name} service call failed: {exc}'
            )

        if result.success:
            self.node.get_logger().info(result.message)
        else:
            self.node.get_logger().error(result.message)

        on_complete(result)

    def arm(self, on_complete: CompletionCallback) -> bool:

        request = CommandBool.Request()
        request.value = True

        return self._send_request(
            self.arm_client,
            request,
            'ARM',
            on_complete,
            'success'
        )

    def disarm(self, on_complete: CompletionCallback) -> bool:

        request = CommandBool.Request()
        request.value = False

        return self._send_request(
            self.arm_client,
            request,
            'DISARM',
            on_complete,
            'success'
        )

    def takeoff(
        self,
        altitude: float,
        on_complete: CompletionCallback
    ) -> bool:

        request = CommandTOL.Request()
        request.altitude = float(altitude)
        request.latitude = 0.0
        request.longitude = 0.0
        request.min_pitch = 0.0
        request.yaw = 0.0

        return self._send_request(
            self.takeoff_client,
            request,
            'TAKEOFF',
            on_complete,
            'success'
        )

    def land(self, on_complete: CompletionCallback) -> bool:

        request = CommandTOL.Request()
        request.altitude = 0.0
        request.latitude = 0.0
        request.longitude = 0.0
        request.min_pitch = 0.0
        request.yaw = 0.0

        return self._send_request(
            self.land_client,
            request,
            'LAND',
            on_complete,
            'success'
        )

    def set_mode(
        self,
        mode: str,
        on_complete: CompletionCallback
    ) -> bool:

        request = SetMode.Request()
        request.custom_mode = mode

        return self._send_request(
            self.mode_client,
            request,
            f'SET_MODE({mode})',
            on_complete,
            'mode_sent'
        )
