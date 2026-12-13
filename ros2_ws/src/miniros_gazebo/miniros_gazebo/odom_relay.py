"""/sim/odom (Gazebo diff-drive) -> /odom_raw with the real robot's covariances.

Gazebo's odometry carries no usable covariance; the EKF weighs sources by it,
so the relay sets the same diagonals as miniros_base/config/base.yaml.
"""
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node

POSE_DIAG = [0.01, 0.01, 1e6, 1e6, 1e6, 0.05]
TWIST_DIAG = [0.001, 0.001, 1e6, 1e6, 1e6, 0.01]


def _diag36(diag):
    if len(diag) != 6:
        raise ValueError('covariance diagonal needs 6 values')
    cov = [0.0] * 36
    for i, v in enumerate(diag):
        cov[i * 7] = float(v)
    return cov


def with_covariance(msg, pose_diag, twist_diag):
    """Return msg with its pose/twist covariance set to the given 6-value diagonals."""
    pose, twist = _diag36(pose_diag), _diag36(twist_diag)
    msg.pose.covariance = pose
    msg.twist.covariance = twist
    return msg


class OdomRelay(Node):
    def __init__(self):
        super().__init__('odom_relay')
        self.pose_diag = list(self.declare_parameter('pose_covariance_diagonal', POSE_DIAG).value)
        self.twist_diag = list(self.declare_parameter('twist_covariance_diagonal', TWIST_DIAG).value)
        _diag36(self.pose_diag), _diag36(self.twist_diag)   # fail fast on bad params
        self.pub = self.create_publisher(Odometry, '/odom_raw', 10)
        self.create_subscription(Odometry, '/sim/odom', self.on_odom, 10)

    def on_odom(self, msg):
        self.pub.publish(with_covariance(msg, self.pose_diag, self.twist_diag))


def main(args=None):
    rclpy.init(args=args)
    node = OdomRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
