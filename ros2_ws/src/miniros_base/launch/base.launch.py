import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

from miniros_base.robot_env import bridge_overrides


def generate_launch_description():
    params = os.path.join(get_package_share_directory('miniros_base'), 'config', 'base.yaml')
    # per-robot values (e.g. MINIROS_TICKS_PER_REV) from config/robot.env win over base.yaml
    overrides = bridge_overrides(os.environ)
    return LaunchDescription([
        Node(
            package='miniros_base',
            executable='serial_bridge',
            name='serial_bridge',
            parameters=[params] + ([overrides] if overrides else []),
            output='screen',
        ),
    ])
