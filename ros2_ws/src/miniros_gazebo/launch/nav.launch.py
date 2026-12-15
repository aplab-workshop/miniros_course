"""Nav2 in the simulation: map_server + AMCL + Nav2 (+ RViz2) on a saved map.

    ros2 launch miniros_gazebo sim.launch.py world:=aplab_field rviz:=false   # terminal 1
    ros2 launch miniros_gazebo nav.launch.py map:=$HOME/maps/aplab_field.yaml  # terminal 2

The robot must start where the map was started (fresh sim, spawn pose): that is the
map origin, so AMCL's initial pose defaults to x=0 y=0 yaw=0. Otherwise give x/y/yaw
or use "2D Pose Estimate" in RViz2. Send goals with "2D Goal Pose" or a Python script.

Same nodes as miniros_bringup/navigation.launch.py (real robot) with use_sim_time.
controller_server and behavior_server publish /cmd_vel_nav into cmd_vel_mux, so
teleop (/cmd_vel_teleop) always overrides Nav2.
Do NOT run together with SLAM Toolbox (AMCL owns map -> odom).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('miniros_gazebo')
    params = os.path.join(share, 'config', 'nav2_sim.yaml')
    sim_time = {'use_sim_time': True}
    nav_cmd = [('cmd_vel', 'cmd_vel_nav')]          # into cmd_vel_mux, never /cmd_vel

    def number(name):
        return ParameterValue(LaunchConfiguration(name), value_type=float)

    def nav_node(package, executable, remap=(), extra=None):
        return Node(package=package, executable=executable, name=executable,
                    output='screen', parameters=[params, sim_time, extra or {}],
                    remappings=list(remap))

    def manager(group, delay, node_names):
        # Started after the nodes it manages. When all start at once, a node can answer
        # change_state before DDS has matched the manager's reader; the answer is lost
        # ("client will not receive response") and the manager waits for it forever.
        return TimerAction(period=delay, actions=[Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_' + group, output='screen',
            parameters=[sim_time, {'autostart': True, 'node_names': node_names}])])

    initial_pose = {'initial_pose.x': number('x'), 'initial_pose.y': number('y'),
                    'initial_pose.yaw': number('yaw')}

    return LaunchDescription([
        DeclareLaunchArgument('map', description='Map yaml, e.g. $HOME/maps/aplab_field.yaml'),
        DeclareLaunchArgument('x', default_value='0.0', description='Initial x in the map (m)'),
        DeclareLaunchArgument('y', default_value='0.0', description='Initial y in the map (m)'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Initial yaw (rad)'),
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz2'),

        # ---- localization ----
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen',
             parameters=[params, sim_time, {'yaml_filename': LaunchConfiguration('map')}]),
        nav_node('nav2_amcl', 'amcl', extra=initial_pose),
        manager('localization', 3.0, ['map_server', 'amcl']),

        # ---- navigation ----
        nav_node('nav2_controller', 'controller_server', nav_cmd),
        nav_node('nav2_planner', 'planner_server'),
        nav_node('nav2_behaviors', 'behavior_server', nav_cmd),
        nav_node('nav2_bt_navigator', 'bt_navigator'),
        manager('navigation', 6.0, ['controller_server', 'planner_server',
                                    'behavior_server', 'bt_navigator']),

        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', os.path.join(share, 'rviz', 'nav_sim.rviz')],
             parameters=[sim_time], condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
