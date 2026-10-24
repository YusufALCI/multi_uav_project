import rclpy

from rclpy.node import Node

from std_srvs.srv import SetBool, Trigger

from mavros_msgs.msg import State
from geometry_msgs.msg import PoseStamped

from multi_uav_interfaces.msg import UAVState

from .autopilot.ardupilot_backend import ArduPilotBackend


class UAVNode(Node):

    def __init__(self):
        super().__init__('uav_node')

        # -----------------------------------------------------
        # UAV STATE
        # -----------------------------------------------------

        self.armed = False
        self.flying = False
        self.flight_mode = 'STANDBY'
        self.connected = False
        self.altitude = 0.0

        # -----------------------------------------------------
        # BACKEND
        # -----------------------------------------------------

        self.backend = ArduPilotBackend(self)

        # -----------------------------------------------------
        # MAVROS TELEMETRY SUBSCRIBERS
        # -----------------------------------------------------

        self.mavros_state_subscriber = self.create_subscription(
            State,
            'mavros/state',
            self.mavros_state_callback,
            10
        )

        self.position_subscriber = self.create_subscription(
            PoseStamped,
            'mavros/local_position/pose',
            self.position_callback,
            10
        )

        # -----------------------------------------------------
        # UAV STATE PUBLISHER
        # -----------------------------------------------------

        self.state_publisher = self.create_publisher(
            UAVState,
            'state',
            10
        )

        self.state_timer = self.create_timer(
            0.5,
            self.publish_state
        )

        # -----------------------------------------------------
        # SERVICES
        # -----------------------------------------------------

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

    # =========================================================
    # MAVROS CALLBACKS
    # =========================================================

    def mavros_state_callback(self, msg: State):
        self.connected = msg.connected
        self.armed = msg.armed
        self.flight_mode = msg.mode

    def position_callback(self, msg: PoseStamped):
        self.altitude = msg.pose.position.z

        # Basit uçuş durumu.
        #
        # Daha gelişmiş state machine'i ileride ekleyeceğiz.
        self.flying = self.armed and self.altitude > 0.5

    # =========================================================
    # STATE PUBLISHER
    # =========================================================

    def publish_state(self):
        msg = UAVState()

        msg.armed = self.armed
        msg.flying = self.flying
        msg.flight_mode = self.flight_mode

        self.state_publisher.publish(msg)

    # =========================================================
    # ARM / DISARM
    # =========================================================

    def arm_callback(self, request, response):

        if request.data:

            if self.armed:
                response.success = True
                response.message = 'UAV is already armed.'
                return response

            if not self.connected:
                response.success = False
                response.message = 'MAVROS is not connected to the FCU.'
                return response

            success = self.backend.arm()

            if success:
                response.success = True
                response.message = 'ARM request sent.'
            else:
                response.success = False
                response.message = 'Failed to send ARM request.'

            return response

        # DISARM
        if not self.armed:
            response.success = True
            response.message = 'UAV is already disarmed.'
            return response

        success = self.backend.disarm()

        if success:
            response.success = True
            response.message = 'DISARM request sent.'
        else:
            response.success = False
            response.message = 'Failed to send DISARM request.'

        return response

    # =========================================================
    # TAKEOFF
    # =========================================================

    def takeoff_callback(self, request, response):

        if not self.connected:
            response.success = False
            response.message = 'MAVROS is not connected to the FCU.'
            return response

        if not self.armed:
            response.success = False
            response.message = 'UAV must be armed before takeoff.'
            return response

        # ArduPilot için GUIDED modu gerekli.
        if self.flight_mode != 'GUIDED':

            self.get_logger().info(
                f'Current mode is {self.flight_mode}. '
                'Requesting GUIDED mode.'
            )

            if not self.backend.set_mode('GUIDED'):
                response.success = False
                response.message = 'Failed to request GUIDED mode.'
                return response

        success = self.backend.takeoff(5.0)

        if success:
            response.success = True
            response.message = 'TAKEOFF request sent. Target altitude: 5 m.'
        else:
            response.success = False
            response.message = 'Failed to send TAKEOFF request.'

        return response

    # =========================================================
    # LAND
    # =========================================================

    def land_callback(self, request, response):

        if not self.connected:
            response.success = False
            response.message = 'MAVROS is not connected to the FCU.'
            return response

        success = self.backend.land()

        if success:
            response.success = True
            response.message = 'LAND request sent.'
        else:
            response.success = False
            response.message = 'Failed to send LAND request.'

        return response


def main(args=None):

    rclpy.init(args=args)

    node = UAVNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
