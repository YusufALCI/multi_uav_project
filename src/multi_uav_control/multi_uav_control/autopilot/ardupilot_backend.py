from mavros_msgs.srv import (
    CommandBool,
    CommandTOL,
    SetMode,
)

from rclpy.node import Node

from .control_backend import ControlBackend


class ArduPilotBackend(ControlBackend):

    def __init__(self, node: Node):
        self.node = node

        # ARM / DISARM
        self.arm_client = self.node.create_client(
            CommandBool,
            'mavros/cmd/arming'
        )

        # TAKEOFF
        self.takeoff_client = self.node.create_client(
            CommandTOL,
            'mavros/cmd/takeoff'
        )

        # LAND
        self.land_client = self.node.create_client(
            CommandTOL,
            'mavros/cmd/land'
        )

        # FLIGHT MODE
        self.mode_client = self.node.create_client(
            SetMode,
            'mavros/set_mode'
        )

    def arm(self) -> bool:
        if not self.arm_client.wait_for_service(timeout_sec=2.0):
            self.node.get_logger().error(
                'MAVROS arming service is not available.'
            )
            return False

        request = CommandBool.Request()
        request.value = True

        future = self.arm_client.call_async(request)

        future.add_done_callback(
            self._arm_response_callback
        )

        self.node.get_logger().info(
            'ARM request sent to MAVROS.'
        )

        return True

    def disarm(self) -> bool:
        if not self.arm_client.wait_for_service(timeout_sec=2.0):
            self.node.get_logger().error(
                'MAVROS arming service is not available.'
            )
            return False

        request = CommandBool.Request()
        request.value = False

        future = self.arm_client.call_async(request)

        future.add_done_callback(
            self._disarm_response_callback
        )

        self.node.get_logger().info(
            'DISARM request sent to MAVROS.'
        )

        return True

    def takeoff(self, altitude: float) -> bool:
        if not self.takeoff_client.wait_for_service(timeout_sec=2.0):
            self.node.get_logger().error(
                'MAVROS takeoff service is not available.'
            )
            return False

        request = CommandTOL.Request()
        request.altitude = float(altitude)
        request.latitude = 0.0
        request.longitude = 0.0
        request.min_pitch = 0.0
        request.yaw = 0.0

        future = self.takeoff_client.call_async(request)

        future.add_done_callback(
            self._takeoff_response_callback
        )

        self.node.get_logger().info(
            f'TAKEOFF request sent. Target altitude: {altitude:.1f} m'
        )

        return True

    def land(self) -> bool:
        if not self.land_client.wait_for_service(timeout_sec=2.0):
            self.node.get_logger().error(
                'MAVROS land service is not available.'
            )
            return False

        request = CommandTOL.Request()
        request.altitude = 0.0
        request.latitude = 0.0
        request.longitude = 0.0
        request.min_pitch = 0.0
        request.yaw = 0.0

        future = self.land_client.call_async(request)

        future.add_done_callback(
            self._land_response_callback
        )

        self.node.get_logger().info(
            'LAND request sent to MAVROS.'
        )

        return True

    def set_mode(self, mode: str) -> bool:
        if not self.mode_client.wait_for_service(timeout_sec=2.0):
            self.node.get_logger().error(
                'MAVROS set_mode service is not available.'
            )
            return False

        request = SetMode.Request()
        request.custom_mode = mode

        future = self.mode_client.call_async(request)

        future.add_done_callback(
            self._mode_response_callback
        )

        self.node.get_logger().info(
            f'Mode change request sent: {mode}'
        )

        return True

    # ---------------------------------------------------------
    # CALLBACKS
    # ---------------------------------------------------------

    def _arm_response_callback(self, future):
        try:
            response = future.result()

            if response.success:
                self.node.get_logger().info(
                    'ArduPilot ARM command accepted.'
                )
            else:
                self.node.get_logger().error(
                    f'Arming failed. Result: {response.result}'
                )

        except Exception as exc:
            self.node.get_logger().error(
                f'ARM service call failed: {exc}'
            )

    def _disarm_response_callback(self, future):
        try:
            response = future.result()

            if response.success:
                self.node.get_logger().info(
                    'ArduPilot DISARM command accepted.'
                )
            else:
                self.node.get_logger().error(
                    f'Disarming failed. Result: {response.result}'
                )

        except Exception as exc:
            self.node.get_logger().error(
                f'DISARM service call failed: {exc}'
            )

    def _takeoff_response_callback(self, future):
        try:
            response = future.result()

            if response.success:
                self.node.get_logger().info(
                    'ArduPilot TAKEOFF command accepted.'
                )
            else:
                self.node.get_logger().error(
                    f'Takeoff failed. Result: {response.result}'
                )

        except Exception as exc:
            self.node.get_logger().error(
                f'TAKEOFF service call failed: {exc}'
            )

    def _land_response_callback(self, future):
        try:
            response = future.result()

            if response.success:
                self.node.get_logger().info(
                    'ArduPilot LAND command accepted.'
                )
            else:
                self.node.get_logger().error(
                    f'Landing failed. Result: {response.result}'
                )

        except Exception as exc:
            self.node.get_logger().error(
                f'LAND service call failed: {exc}'
            )

    def _mode_response_callback(self, future):
        try:
            response = future.result()

            if response.mode_sent:
                self.node.get_logger().info(
                    'Flight mode change accepted.'
                )
            else:
                self.node.get_logger().error(
                    'Flight mode change rejected.'
                )

        except Exception as exc:
            self.node.get_logger().error(
                f'Mode change service call failed: {exc}'
            )