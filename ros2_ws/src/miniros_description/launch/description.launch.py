"""robot_state_publisher with the Mini ROS Lab URDF.

Publishes TF base_link -> base_footprint, wheels (from /joint_states),
laser_link, imu_link, caster_link, camera_link. Never odom -> base_link (EKF only).

Args:
  sim:=true           add Gazebo plugins/sensors (miniros.gazebo.xacro)
  use_sim_time:=true  follow /clock (Gazebo)
With no args the behaviour is the real robot's, unchanged.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    xacro_file = os.path.join(get_package_share_directory('miniros_description'),
                              'urdf', 'miniros.urdf.xacro')
    sim = LaunchConfiguration('sim')
    use_sim_time = LaunchConfiguration('use_sim_time')
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' sim:=', sim]), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_description,
                         'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
            output='screen',
        ),
    ])
