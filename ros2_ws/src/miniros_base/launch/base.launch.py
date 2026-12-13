import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('miniros_base'), 'config', 'base.yaml')
    return LaunchDescription([
        Node(
            package='miniros_base',
            executable='serial_bridge',
            name='serial_bridge',
            parameters=[params],
            output='screen',
        ),
    ])
