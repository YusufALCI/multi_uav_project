import rclpy

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from std_srvs.srv import SetBool, Trigger

from mavros_msgs.msg import State
from geometry_msgs.msg import PoseStamped

from multi_uav_interfaces.msg import UAVState

from .autopilot.ardupilot_backend import ArduPilotBackend
from .uav_controller import UAVController


class UAVNode(Node):

    def __init__(self):
        super().__init__('uav_node')

        # Telemetry values
        self.armed = False
        self.flying = False
        self.flight_mode = 'UNKNOWN'
        self.connected = False
        self.altitude = 0.0

        # Takeoff configuration
        self.declare_parameter('takeoff_altitude', 5.0)

        takeoff_altitude = float(
            self.get_parameter('takeoff_altitude').value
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

        # Project UAV state publisher
        self.state_publisher = self.create_publisher(
            UAVState,
            'uav_state',
            10
        )

        self.state_timer = self.create_timer(
            0.5,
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

        self._update_controller_telemetry()

    def position_callback(self, msg: PoseStamped):

        self.altitude = msg.pose.position.z

        self.flying = (
            self.armed and self.altitude > 0.5
        )

        self._update_controller_telemetry()

    # --------------------------------------------------
    # STATE PUBLISHER
    # --------------------------------------------------

    def publish_state(self):

        msg = UAVState()

        msg.armed = self.armed
        msg.flying = self.flying
        msg.flight_mode = self.flight_mode

        self.state_publisher.publish(msg)

    # --------------------------------------------------
    # ARM / DISARM SERVICE
    # --------------------------------------------------

    def arm_callback(self, request, response):

        result = self.controller.request_arm(
            should_arm=request.data
        )

        response.success = result.success
        response.message = result.message

        return response

    # --------------------------------------------------
    # TAKEOFF SERVICE
    # --------------------------------------------------

    def takeoff_callback(self, request, response):

        result = self.controller.request_takeoff()

        response.success = result.success
        response.message = result.message

        return response

    # --------------------------------------------------
    # LAND SERVICE
    # --------------------------------------------------

    def land_callback(self, request, response):

        result = self.controller.request_land()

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