from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    sensors = [('front', '192.168.55.10'), ('rear', '192.168.55.11')]
    return LaunchDescription([
        ComposableNodeContainer(
            name='lidars', namespace='', package='rclcpp_components',
            executable='component_container_mt', output='screen',
            composable_node_descriptions=[
                ComposableNode(
                    package='urg_node', plugin='urg_node::UrgNode', name='urg_node',
                    namespace=name,
                    parameters=[{
                        'ip_address': address, 'ip_port': 10940,
                        'laser_frame_id': name + '_laser',
                        'angle_min': -3.14, 'angle_max': 3.14,
                        'cluster': 1, 'skip': 0,
                        'publish_intensity': False, 'publish_multiecho': False,
                        'calibrate_time': False, 'get_detailed_status': False,
                        'connection_timeout_ms': 2000, 'read_timeout_ms': 1000,
                        'scan_watchdog_timeout_ms': 1000,
                    }],
                    extra_arguments=[{'use_intra_process_comms': True}],
                ) for name, address in sensors
            ],
        ),
    ])
