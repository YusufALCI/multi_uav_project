from typing import Dict, List

from geometry_msgs.msg import PoseStamped
from multi_uav_interfaces.msg import SwarmStatus
from multi_uav_interfaces.srv import SetSwarmMode
import rclpy
from rclpy.node import Node

from .algorithms import LeaderFollowerAlgorithm
from .comm_interface import DDSCommAdapter
from .swarm_strategy import BaseSwarmAlgorithm, SwarmAlgorithmRegistry, SwarmCommand


class SwarmNode(Node):
    """
    Central Swarm Coordinator Node.

    Bridges the CommInterface (ROS 2 DDS) with pluggable BaseSwarmAlgorithm
    implementations (starting with LeaderFollowerAlgorithm) and forwards
    resulting SwarmCommands to /uavX/control/position_setpoint so
    multi_uav_control remains the Single Point of Actuation.
    """

    def __init__(self) -> None:
        super().__init__('swarm_node')

        self.declare_parameter('uav_count', 3)
        self.declare_parameter('control_rate_hz', 2.0)
        self.declare_parameter('default_formation', 'v')
        self.declare_parameter('default_spacing', 3.0)

        uav_count = int(self.get_parameter('uav_count').value)
        control_rate_hz = float(self.get_parameter('control_rate_hz').value)
        default_formation = str(self.get_parameter('default_formation').value)
        default_spacing = float(self.get_parameter('default_spacing').value)

        if control_rate_hz <= 0.0:
            raise ValueError('control_rate_hz must be positive.')

        default_leader = 'uav1'
        default_followers = [
            f'uav{i}' for i in range(2, max(2, uav_count + 1))
        ]

        # Algorithm plugin registry (extensible for ABC, MARL, MAPPO, consensus)
        self.registry = SwarmAlgorithmRegistry()
        self.registry.register('leader_follower', LeaderFollowerAlgorithm)

        self.algorithm_name = 'leader_follower'
        self.leader_namespace = default_leader
        self.follower_namespaces: List[str] = default_followers
        self.formation = default_formation
        self.spacing = default_spacing
        self.active = False
        self.status_message = 'Swarm mode is OFF.'

        self.algorithm: BaseSwarmAlgorithm = self.registry.create(
            self.algorithm_name,
            leader_namespace=self.leader_namespace,
            follower_namespaces=self.follower_namespaces,
            formation=self.formation,
            spacing=self.spacing,
        )

        # Inter-UAV communication adapter (ROS 2 DDS)
        initial_peers = [self.leader_namespace] + list(self.follower_namespaces)
        self.comm = DDSCommAdapter(self, initial_peers)

        # Lazy per-UAV setpoint publishers (routed through multi_uav_control)
        self._setpoint_pubs: Dict[str, object] = {}

        # Status publisher & mode control service
        self._status_pub = self.create_publisher(
            SwarmStatus,
            '~/swarm_status',
            10,
        )

        self._mode_service = self.create_service(
            SetSwarmMode,
            '~/set_swarm_mode',
            self._set_swarm_mode_callback,
        )

        # Control & status loop (2 Hz default)
        self._control_timer = self.create_timer(
            1.0 / control_rate_hz,
            self._control_step,
        )

        self.get_logger().info(
            f'SwarmNode started (algorithm={self.algorithm_name}, '
            f'leader={self.leader_namespace}, '
            f'followers={self.follower_namespaces}, '
            f'formation={self.formation}, spacing={self.spacing:.1f}m).'
        )

    def _get_setpoint_publisher(self, uav_ns: str):
        pub = self._setpoint_pubs.get(uav_ns)
        if pub is None:
            pub = self.create_publisher(
                PoseStamped,
                f'/{uav_ns}/control/position_setpoint',
                10,
            )
            self._setpoint_pubs[uav_ns] = pub
        return pub

    def _publish_command(self, cmd: SwarmCommand) -> None:
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = f'{cmd.uav_namespace}/map'
        msg.pose.position.x = float(cmd.target_x)
        msg.pose.position.y = float(cmd.target_y)
        msg.pose.position.z = float(cmd.target_z)
        msg.pose.orientation.w = 1.0

        self._get_setpoint_publisher(cmd.uav_namespace).publish(msg)

    def _publish_status(self) -> None:
        msg = SwarmStatus()
        msg.active = self.active
        msg.algorithm = self.algorithm_name
        msg.leader_namespace = self.leader_namespace
        msg.follower_namespaces = list(self.follower_namespaces)
        msg.formation = self.formation
        msg.spacing = float(self.spacing)
        msg.message = self.status_message
        self._status_pub.publish(msg)

    def _set_swarm_mode_callback(
        self,
        request: SetSwarmMode.Request,
        response: SetSwarmMode.Response,
    ) -> SetSwarmMode.Response:
        target_algorithm = (
            request.algorithm.strip().lower()
            if request.algorithm.strip()
            else self.algorithm_name
        )
        target_leader = (
            request.leader_namespace.strip().strip('/')
            if request.leader_namespace.strip()
            else self.leader_namespace
        )
        target_followers = (
            [
                ns.strip().strip('/')
                for ns in request.follower_namespaces
                if ns.strip().strip('/')
            ]
            if len(request.follower_namespaces) > 0
            else list(self.follower_namespaces)
        )
        target_followers = [
            ns for ns in target_followers if ns != target_leader
        ]
        target_formation = (
            request.formation.strip().lower()
            if request.formation.strip()
            else self.formation
        )
        target_spacing = (
            float(request.spacing)
            if request.spacing > 0.0
            else self.spacing
        )

        try:
            new_algo = self.registry.create(
                target_algorithm,
                leader_namespace=target_leader,
                follower_namespaces=target_followers,
                formation=target_formation,
                spacing=target_spacing,
            )
        except ValueError as exc:
            response.success = False
            response.message = str(exc)
            response.active = self.active
            self.get_logger().warning(f'SetSwarmMode rejected: {exc}')
            return response

        self.algorithm = new_algo
        self.algorithm_name = target_algorithm
        self.leader_namespace = target_leader
        self.follower_namespaces = target_followers
        self.formation = target_formation
        self.spacing = target_spacing
        self.active = bool(request.enable)

        # Ensure DDS communication monitors all participating UAVs
        self.comm.ensure_peer(self.leader_namespace)
        for follower_ns in self.follower_namespaces:
            self.comm.ensure_peer(follower_ns)

        if self.active:
            self.status_message = (
                f'Swarm mode ACTIVE ({self.algorithm_name}, '
                f'leader={self.leader_namespace}, '
                f'followers={self.follower_namespaces}, '
                f'formation={self.formation}, spacing={self.spacing:.1f}m).'
            )
        else:
            self.status_message = 'Swarm mode is OFF.'

        self.get_logger().info(self.status_message)
        self._publish_status()

        response.success = True
        response.message = self.status_message
        response.active = self.active
        return response

    def _control_step(self) -> None:
        if self.active:
            peers = self.comm.get_all_peers()
            commands = self.algorithm.compute_commands(peers)
            for cmd in commands:
                self._publish_command(cmd)

        self._publish_status()


def main(args=None) -> None:
    rclpy.init(args=args)

    node = SwarmNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
