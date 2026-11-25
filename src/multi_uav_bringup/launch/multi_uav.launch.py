import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def launch_setup(context, *args, **kwargs):
    uav_count = int(LaunchConfiguration('uav_count').perform(context))

    if uav_count < 1:
        raise ValueError("uav_count must be at least 1")

    actions = []

    for i in range(1, uav_count + 1):
        namespace = f'uav{i}'
        
        sys_id = i
        # Portlar: uav1=14550, uav2=14560, vb.
        mavros_udp_port = 14550 + ((i-1) * 10)
        
        # 1. İzole MAVROS Düğümü
        actions.append(Node(
            package='mavros',
            executable='mavros_node',
            namespace=namespace,
            output='screen',
            parameters=[{
                'fcu_url': f'udp://0.0.0.0:{mavros_udp_port}@',
                'target_system_id': sys_id,
                'target_component_id': 1,
                'fcu_protocol': 'v2.0',
                # Koordinat çakışmalarını önlemek için:
                'frame_id': f'{namespace}/base_link',
                'base_frame_id': f'{namespace}/base_link',
                'odom_frame_id': f'{namespace}/odom',
                'map_frame_id': f'{namespace}/map',
            }]
        ))

        # 2. Otonom Kontrol Düğümün (Python kodun)
        actions.append(Node(
            package='multi_uav_control',
            executable='uav_node',
            namespace=namespace,
            name='uav_node',
            output='screen'
        ))

    return actions

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('uav_count', default_value='2'),
        OpaqueFunction(function=launch_setup)
    ])
