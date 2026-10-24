import rclpy
from rclpy.node import Node


class MultiUAVManager(Node):

    def __init__(self):
        super().__init__('multi_uav_manager')

        self.get_logger().info('MultiUAV Manager started.')

        self.uav_names = [
            'uav1',
            'uav2',
            'uav3'
        ]

        for uav in self.uav_names:
            self.get_logger().info(
                f'Registered UAV: {uav}'
            )


def main(args=None):
    rclpy.init(args=args)

    node = MultiUAVManager()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()