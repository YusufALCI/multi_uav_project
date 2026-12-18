from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    uav_count = int(LaunchConfiguration('uav_count').perform(context))
    fcu_transport = (
        LaunchConfiguration('fcu_transport').perform(context).strip().lower()
    )

    if uav_count < 1:
        raise ValueError("uav_count must be at least 1")

    if fcu_transport not in ('tcp', 'udp'):
        raise ValueError("fcu_transport must be 'tcp' or 'udp'")

    actions = []

    for i in range(1, uav_count + 1):
        namespace = f'uav{i}'
        sys_id = i

        if fcu_transport == 'tcp':
            # Isolated direct ArduPilot SITL TCP ports: uav1=5760, uav2=5770, uav3=5780
            fcu_port = 5760 + ((i - 1) * 10)
            fcu_url = f'tcp://127.0.0.1:{fcu_port}'
        else:
            # Optional UDP mode (e.g. external MAVProxy): uav1=14550, uav2=14560, ...
            fcu_port = 14550 + ((i - 1) * 10)
            fcu_url = f'udp://0.0.0.0:{fcu_port}@'

        # 1. İzole MAVROS Düğümü
        actions.append(Node(
            package='mavros',
            executable='mavros_node',
            namespace=namespace,
            output='screen',
            respawn=True,
            respawn_delay=2.0,
            parameters=[{
                'fcu_url': fcu_url,
                'gcs_url': '',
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

        # 2. Otonom Kontrol Düğümü
        actions.append(Node(
            package='multi_uav_control',
            executable='uav_node',
            namespace=namespace,
            name='uav_node',
            output='screen'
        ))

        # 3. Navigasyon ve Waypoint Action Düğümü
        actions.append(Node(
            package='multi_uav_navigation',
            executable='navigation_node',
            namespace=namespace,
            name='navigation_node',
            output='screen'
        ))

    # 4. Merkezi Çoklu-İHA Görev Yöneticisi (MissionManager)
    actions.append(Node(
        package='multi_uav_mission',
        executable='mission_manager',
        name='mission_manager',
        output='screen'
    ))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('uav_count', default_value='2'),
        DeclareLaunchArgument(
            'fcu_transport',
            default_value='tcp',
            description="FCU transport: 'tcp' (direct SITL 5760+) or 'udp' (14550+).",
        ),
        OpaqueFunction(function=launch_setup)
    ])
