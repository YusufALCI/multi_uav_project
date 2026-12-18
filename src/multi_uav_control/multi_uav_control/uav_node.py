import math
import time
from typing import Optional

import rclpy

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from std_srvs.srv import SetBool, Trigger

from mavros_msgs.msg import State
from geometry_msgs.msg import Point, PoseStamped

from multi_uav_interfaces.msg import UAVState

from .autopilot.ardupilot_backend import ArduPilotBackend
from .uav_controller import UAVController


def _extract_yaw(pose_msg: PoseStamped) -> Optional[float]:
    q = pose_msg.pose.orientation
    norm_sq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w

    if norm_sq <= 1e-9:
        return None

    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    )


class UAVNode(Node):

    def __init__(self):
        super().__init__('uav_node')

        # Telemetry values
        self.armed = False
        self.flying = False
        self.flight_mode = 'UNKNOWN'
        self.connected = False
        self.altitude = 0.0
        self.position = Point()

        # Rate-limit blocked setpoint warnings & track stream-rate setup
        self._last_setpoint_warn_time = 0.0
        self._stream_rate_configured = False

        # Takeoff & telemetry configuration
        self.declare_parameter('takeoff_altitude', 5.0)
        self.declare_parameter('telemetry_stream_rate_hz', 10)

        takeoff_altitude = float(
            self.get_parameter('takeoff_altitude').value
        )
        self.telemetry_stream_rate_hz = int(
            self.get_parameter('telemetry_stream_rate_hz').value
        )

        # Backend and FSM controller
        self.backend = ArduPilotBackend(self)

        self.controller = UAVController(
            node=self,
            backend=self.backend,
            takeoff_altitude=takeoff_altitude
        )

        # MAVROS state subscriber
        self.mavros_state_subscriber = self.create_subscription(
            State,
            'state',
            self.mavros_state_callback,
            10
        )

        # MAVROS position subscriber
        position_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            depth=10
        )

        self.position_subscriber = self.create_subscription(
            PoseStamped,
            'local_position/pose',
            self.position_callback,
            position_qos
        )

        # Navigation setpoint subscriber (Single Point of Actuation)
        self.position_setpoint_subscriber = self.create_subscription(
            PoseStamped,
            'control/position_setpoint',
            self.position_setpoint_callback,
            10
        )

        # Project UAV state publisher (5 Hz)
        self.state_publisher = self.create_publisher(
            UAVState,
            'uav_state',
            10
        )

        self.state_timer = self.create_timer(
            0.2,
            self.publish_state
        )

        # Project control services
        self.arm_service = self.create_service(
            SetBool,
            'arm',
            self.arm_callback
        )

        self.takeoff_service = self.create_service(
            Trigger,
            'takeoff',
            self.takeoff_callback
        )

        self.land_service = self.create_service(
            Trigger,
            'land',
            self.land_callback
        )

        self.emergency_land_service = self.create_service(
            Trigger,
            'emergency_land',
            self.emergency_land_callback
        )

        self.rtl_service = self.create_service(
            Trigger,
            'rtl',
            self.rtl_callback
        )

        self.reset_error_service = self.create_service(
            Trigger,
            'reset_error',
            self.reset_error_callback
        )

        self.get_logger().info(
            f'UAV node started in namespace: {self.get_namespace()}'
        )

    # --------------------------------------------------
    # TELEMETRY
    # --------------------------------------------------

    def _update_controller_telemetry(self):

        self.controller.update_telemetry(
            connected=self.connected,
            armed=self.armed,
            flight_mode=self.flight_mode,
            altitude=self.altitude
        )

    def mavros_state_callback(self, msg: State):

        self.connected = msg.connected
        self.armed = msg.armed
        self.flight_mode = msg.mode

        if not self.connected:
            self._stream_rate_configured = False
        elif not self._stream_rate_configured:
            if self.backend.configure_stream_rate(
                self.telemetry_stream_rate_hz
            ):
                self._stream_rate_configured = True

        self._update_controller_telemetry()

    def position_callback(self, msg: PoseStamped):

        self.position = msg.pose.position
        self.altitude = msg.pose.position.z

        self.flying = (
            self.armed and self.altitude > 0.5
        )

        self._update_controller_telemetry()

    # --------------------------------------------------
    # NAVIGATION SETPOINT GATEWAY
    # --------------------------------------------------

    def position_setpoint_callback(self, msg: PoseStamped):

        yaw = _extract_yaw(msg)

        result = self.controller.send_navigation_setpoint(
            x=msg.pose.position.x,
            y=msg.pose.position.y,
            z=msg.pose.position.z,
            yaw=yaw,
            frame_id=msg.header.frame_id or 'map'
        )

        if not result.success:
            now = time.monotonic()
            if now - self._last_setpoint_warn_time >= 2.0:
                self._last_setpoint_warn_time = now
                self.get_logger().warning(result.message)

    # --------------------------------------------------
    # STATE PUBLISHER
    # --------------------------------------------------

    def publish_state(self):

        msg = UAVState()

        msg.connected = self.connected
        msg.armed = self.armed
        msg.flying = self.flying
        msg.flight_mode = self.flight_mode
        msg.status = self.controller.status.name
        msg.emergency_active = self.controller.emergency_active
        msg.position = self.position

        self.state_publisher.publish(msg)

    # --------------------------------------------------
    # ARM / DISARM SERVICE
    # --------------------------------------------------

    def arm_callback(self, request, response):

        result = self.controller.request_arm(
            should_arm=request.data
        )
        self.publish_state()

        response.success = result.success
        response.message = result.message

        return response

    # --------------------------------------------------
    # TAKEOFF SERVICE
    # --------------------------------------------------

    def takeoff_callback(self, request, response):

        result = self.controller.request_takeoff()
        self.publish_state()

        response.success = result.success
        response.message = result.message

        return response

    # --------------------------------------------------
    # LAND / EMERGENCY LAND SERVICES
    # --------------------------------------------------

    def land_callback(self, request, response):

        result = self.controller.request_land(emergency=False)
        self.publish_state()

        response.success = result.success
        response.message = result.message

        return response

    def emergency_land_callback(self, request, response):

        result = self.controller.request_land(emergency=True)
        self.publish_state()

        response.success = result.success
        response.message = result.message

        return response

    # --------------------------------------------------
    # RTL SERVICE
    # --------------------------------------------------

    def rtl_callback(self, request, response):

        result = self.controller.request_rtl(emergency=True)
        self.publish_state()

        response.success = result.success
        response.message = result.message

        return response

    # --------------------------------------------------
    # RESET ERROR SERVICE
    # --------------------------------------------------

    def reset_error_callback(self, request, response):

        result = self.controller.reset_error()
        self.publish_state()

        response.success = result.success
        response.message = result.message

        return response


def main(args=None):

    rclpy.init(args=args)

    node = UAVNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
