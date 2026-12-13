"""odom_relay.with_covariance: gz odometry -> /odom_raw with the real robot's covariances."""
import pytest
from nav_msgs.msg import Odometry

from miniros_gazebo.odom_relay import with_covariance

POSE = [0.01, 0.01, 1e6, 1e6, 1e6, 0.05]
TWIST = [0.001, 0.001, 1e6, 1e6, 1e6, 0.01]


def _odom():
    m = Odometry()
    m.header.frame_id = 'odom'
    m.child_frame_id = 'base_link'
    m.twist.twist.linear.x = 0.12
    m.twist.twist.angular.z = -0.3
    return m


def test_with_covariance_sets_diagonals():
    out = with_covariance(_odom(), POSE, TWIST)
    p, t = list(out.pose.covariance), list(out.twist.covariance)
    assert p[0] == 0.01 and p[35] == 0.05
    assert t[0] == 0.001 and t[35] == 0.01
    for i in range(36):
        if i % 7:
            assert p[i] == 0.0 and t[i] == 0.0


def test_with_covariance_keeps_frames_and_values():
    out = with_covariance(_odom(), POSE, TWIST)
    assert out.header.frame_id == 'odom' and out.child_frame_id == 'base_link'
    assert out.twist.twist.linear.x == pytest.approx(0.12)
    assert out.twist.twist.angular.z == pytest.approx(-0.3)


def test_with_covariance_rejects_wrong_length():
    with pytest.raises(ValueError):
        with_covariance(_odom(), POSE[:5], TWIST)
    with pytest.raises(ValueError):
        with_covariance(_odom(), POSE, TWIST + [0.0])
