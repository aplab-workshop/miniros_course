"""bridge.yaml: the topic contract between Gazebo and ROS; TF is never bridged."""
import os

import pytest
import yaml

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BRIDGE = os.path.join(PKG, 'config', 'bridge.yaml')
EKF = os.path.join(PKG, 'config', 'ekf.yaml')
BRINGUP_EKF = os.path.join(PKG, '..', 'miniros_bringup', 'config', 'ekf.yaml')


def _entries():
    with open(BRIDGE) as fh:
        return yaml.safe_load(fh)


def test_expected_entries():
    got = {(e['ros_topic_name'], e['ros_type_name'], e['direction']) for e in _entries()}
    assert got == {
        ('/clock', 'rosgraph_msgs/msg/Clock', 'GZ_TO_ROS'),
        ('/cmd_vel', 'geometry_msgs/msg/Twist', 'ROS_TO_GZ'),
        ('/sim/odom', 'nav_msgs/msg/Odometry', 'GZ_TO_ROS'),
        ('/joint_states', 'sensor_msgs/msg/JointState', 'GZ_TO_ROS'),
        ('/scan', 'sensor_msgs/msg/LaserScan', 'GZ_TO_ROS'),
        ('/imu/data_raw', 'sensor_msgs/msg/Imu', 'GZ_TO_ROS'),
        ('/camera/camera_info', 'sensor_msgs/msg/CameraInfo', 'GZ_TO_ROS'),
    }
    js = next(e for e in _entries() if e['ros_topic_name'] == '/joint_states')
    assert js['gz_topic_name'] == '/joint_states'   # set in miniros.gazebo.xacro, world-independent


def test_no_tf_bridged():
    for e in _entries():
        assert 'tf' not in e['ros_topic_name'] and 'tf' not in e['gz_topic_name'], e


@pytest.mark.skipif(not os.path.exists(BRINGUP_EKF), reason='miniros_bringup not in this workspace')
def test_ekf_matches_real_robot():
    with open(EKF) as a, open(BRINGUP_EKF) as b:
        assert yaml.safe_load(a) == yaml.safe_load(b)
