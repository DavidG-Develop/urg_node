import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    def make_node(context):
        interface = LaunchConfiguration('sensor_interface').perform(context)
        if interface not in ('serial', 'ethernet'):
            raise ValueError('sensor_interface must be serial or ethernet')
        parameters = os.path.join(get_package_share_directory('urg_node'), 'launch',
                                  'urg_node_' + interface + '.yaml')
        return [Node(package='urg_node', executable='urg_node_driver', output='screen',
                     parameters=[parameters])]

    return LaunchDescription([
        DeclareLaunchArgument('sensor_interface', default_value='serial'),
        OpaqueFunction(function=make_node),
    ])
