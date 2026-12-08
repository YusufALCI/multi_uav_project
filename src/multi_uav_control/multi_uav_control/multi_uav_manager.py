import rclpy
from rclpy.node import Node

from multi_uav_config import UAVConfig, UAVConfigFactory


class MultiUAVManager(Node):

    def __init__(self):
        super().__init__('multi_uav_manager')

        self.declare_parameter('uav_count', 2)
        uav_count = self.get_parameter('uav_count').value

        self.uav_configs: dict[int, UAVConfig] = {}

        configs = UAVConfigFactory.create_many(
            uav_count=uav_count
        )

        for config in configs:
            self.uav_configs[config.uav_id] = config

            self.get_logger().info(
                f'Registered {config.namespace}: '
                f'SITL={config.sitl_instance}, '
                f'SYSID={config.system_id}, '
                f'MAVROS_PORT={config.mavros_udp_port}'
            )

        self.get_logger().info(
            f'MultiUAV Manager started with {len(self.uav_configs)} UAV(s).'
        )

    def get_uav_config(self, uav_id: int) -> UAVConfig:
        """
        Returns the configuration for the requested UAV.
        Raises KeyError if the UAV is not registered.
        """
        return self.uav_configs[uav_id]


def main(args=None):
    rclpy.init(args=args)

    node = MultiUAVManager()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()