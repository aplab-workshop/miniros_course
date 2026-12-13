"""Mini ROS Lab in Gazebo Harmonic: the same topics and TF tree as the real robot.

    ros2 launch miniros_gazebo sim.launch.py                 # Gazebo GUI + RViz2
    ros2 launch miniros_gazebo sim.launch.py gui:=false      # headless (weak laptops / tests)
    ros2 launch miniros_gazebo sim.launch.py rviz:=false
    ros2 launch miniros_gazebo sim.launch.py world:=practice_arena   # or maze, aplab_field

Drive it like the real robot: publish to /cmd_vel_teleop (cmd_vel_mux forwards to
/cmd_vel, 0.20 m/s and 1.0 rad/s limits are enforced inside Gazebo's diff drive).

TF: odom -> base_link from the EKF only, base_link -> sensors from
robot_state_publisher. Gazebo's own TF is never bridged.
"""
import glob
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = 'miniros_gazebo'


def _spawn_pose(share, world):
    """spawn from the config/field_*.yaml whose name is this world (origin if none)."""
    for path in sorted(glob.glob(os.path.join(share, 'config', 'field_*.yaml'))):
        with open(path) as fh:
            field = yaml.safe_load(fh)
        if field.get('name') == world:
            return field['spawn']
    return {'x': 0.0, 'y': 0.0, 'yaw': 0.0}


def _setup(context):
    share = get_package_share_directory(PKG)
    world = LaunchConfiguration('world').perform(context)
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    world_sdf = os.path.join(share, 'worlds', world + '.sdf')
    spawn = _spawn_pose(share, world)
    sim_time = {'use_sim_time': True}

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ('-r ' if gui else '-r -s ') + world_sdf,
                          'on_exit_shutdown': 'true'}.items())

    description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('miniros_description'), 'launch',
            'description.launch.py')),
        launch_arguments={'sim': 'true', 'use_sim_time': 'true'}.items())

    spawn_robot = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-topic', 'robot_description', '-name', 'miniros',
                   '-x', str(spawn['x']), '-y', str(spawn['y']), '-z', '0.045',
                   '-Y', str(spawn['yaw'])])

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        parameters=[{'config_file': os.path.join(share, 'config', 'bridge.yaml')}])

    image = Node(
        package='ros_gz_image', executable='image_bridge', output='screen',
        arguments=['/camera/image_raw'], parameters=[sim_time])

    relay = Node(package=PKG, executable='odom_relay', output='screen', parameters=[sim_time])

    ekf = Node(
        package='robot_localization', executable='ekf_node', name='ekf_filter_node',
        output='screen',
        parameters=[os.path.join(share, 'config', 'ekf.yaml'), sim_time])

    mux = Node(package='miniros_base', executable='cmd_vel_mux', output='screen',
               parameters=[sim_time])

    rviz = Node(
        package='rviz2', executable='rviz2', output='screen',
        arguments=['-d', os.path.join(share, 'rviz', 'phase1_sim.rviz')],
        parameters=[sim_time], condition=IfCondition(LaunchConfiguration('rviz')))

    return [gz, description, spawn_robot, bridge, image, relay, ekf, mux, rviz]


def generate_launch_description():
    share = get_package_share_directory(PKG)
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='Gazebo window (false = server only)'),
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz2'),
        DeclareLaunchArgument('world', default_value='aplab_field',
                              description='aplab_field, practice_arena or maze'),
        # Lets Gazebo find media/ (field texture) next to the world file.
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(share, 'worlds')),
        # package://miniros_description/meshes/... (CAD robot meshes) resolve under share/.
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(
            get_package_share_directory('miniros_description'))),
        OpaqueFunction(function=_setup),
    ])
