from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    return LaunchDescription([

        Node(
            package='multi_uav_control',
            executable='multi_uav_manager',
            name='multi_uav_manager',
            output='screen'
        ),

        Node(
            package='multi_uav_control',
            executable='uav_node',
            namespace='uav1',
            name='uav_node',
            output='screen'
        ),

        Node(
            package='multi_uav_control',
            executable='uav_node',
            namespace='uav2',
            name='uav_node',
            output='screen'
        ),

        Node(
            package='multi_uav_control',
            executable='uav_node',
            namespace='uav3',
            name='uav_node',
            output='screen'
        ),

    ])