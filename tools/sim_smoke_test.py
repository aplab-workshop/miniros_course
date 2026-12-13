#!/usr/bin/env python3
"""Whole-system smoke test for the Gazebo simulation (M1).

    ros2 launch miniros_gazebo sim.launch.py gui:=false     # other terminal, wait ~15 s
    python3 tests/sim_smoke_test.py

Prints one PASS/FAIL/SKIP line per check and exits 0 only if nothing FAILs.
Durations are measured in simulation time (/clock); waits for data have a
wall-clock timeout so the script never hangs when the sim is not running.
The robot must be at its spawn pose (parking bay P) when the test starts:
checks 7-11 drive it out of the bay.
"""
import math
import os
import sys
import time

import rclpy
import yaml
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage, Imu, JointState, LaserScan
from tf2_ros import Buffer, TransformListener

WAIT = 8.0   # wall seconds to wait for a topic's first messages


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def rate(msgs):
    """Messages per second of sim time, from header stamps."""
    if len(msgs) < 3:
        return 0.0
    dt = stamp(msgs[-1]) - stamp(msgs[0])
    return (len(msgs) - 1) / dt if dt > 0 else 0.0


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Smoke(Node):
    TOPICS = {
        'scan': ('/scan', LaserScan),
        'imu': ('/imu/data_raw', Imu),
        'odom_raw': ('/odom_raw', Odometry),
        'filtered': ('/odometry/filtered', Odometry),
        'joints': ('/joint_states', JointState),
        'image': ('/camera/image_raw/compressed', CompressedImage),
    }

    def __init__(self):
        super().__init__('sim_smoke_test',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.msgs = {k: [] for k in self.TOPICS}
        for key, (topic, typ) in self.TOPICS.items():
            self.create_subscription(typ, topic, lambda m, k=key: self.msgs[k].append(m),
                                     qos_profile_sensor_data)
        self.cmd = self.create_publisher(Twist, '/cmd_vel_teleop', 10)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.results = []

    # ---------- helpers ----------
    def spin_wall(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def collect(self, key, sim_seconds, wall_cap=WAIT + 6):
        """Clear and collect messages of one topic for sim_seconds of sim time."""
        self.msgs[key] = []
        start_wall = time.monotonic()
        while not self.msgs[key] and time.monotonic() - start_wall < WAIT:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not self.msgs[key]:
            return []
        t0 = stamp(self.msgs[key][0])
        while (stamp(self.msgs[key][-1]) - t0 < sim_seconds
               and time.monotonic() - start_wall < wall_cap):
            rclpy.spin_once(self, timeout_sec=0.02)
        return list(self.msgs[key])

    def sim_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def drive(self, v, w, sim_seconds, watch='filtered'):
        """Send v, w at 20 Hz for sim_seconds; return the watched messages received meanwhile."""
        self.msgs[watch] = []
        tw = Twist()
        tw.linear.x, tw.angular.z = float(v), float(w)
        t0 = self.sim_now()
        wall0 = time.monotonic()
        next_pub = 0.0
        while self.sim_now() - t0 < sim_seconds and time.monotonic() - wall0 < sim_seconds * 5 + 5:
            if time.monotonic() >= next_pub:
                self.cmd.publish(tw)
                next_pub = time.monotonic() + 0.05
            rclpy.spin_once(self, timeout_sec=0.01)
        return list(self.msgs[watch])

    def latest(self, key):
        self.msgs[key] = []
        end = time.monotonic() + WAIT
        while not self.msgs[key] and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return self.msgs[key][-1] if self.msgs[key] else None

    def stop(self):
        for _ in range(5):
            self.cmd.publish(Twist())
            self.spin_wall(0.05)

    def report(self, n, name, ok, detail):
        status = 'SKIP' if ok is None else ('PASS' if ok else 'FAIL')
        self.results.append(status)
        print(f'{n:>2}  {status}  {name:<28} {detail}', flush=True)

    # ---------- checks ----------
    def run(self):
        scans = self.collect('scan', 2.0)
        if not scans:
            self.report(1, '/scan', False, 'no /scan — is sim.launch.py running? (same ROS_DOMAIN_ID?)')
            for n in range(2, 12):
                self.report(n, '-', False, 'not run: no simulation')
            return
        s = scans[-1]
        r = rate(scans)
        self.report(1, '/scan', 4 <= r <= 6 and len(s.ranges) == 360
                    and s.header.frame_id == 'laser_link' and abs(s.angle_min) < 1e-6,
                    f'{r:.1f} Hz, {len(s.ranges)} ranges, frame {s.header.frame_id}, '
                    f'angle_min {s.angle_min:.3f}')

        imu = self.collect('imu', 1.0)
        r = rate(imu)
        frame = imu[-1].header.frame_id if imu else '-'
        self.report(2, '/imu/data_raw', r >= 80 and frame == 'imu_link', f'{r:.1f} Hz, frame {frame}')

        raw = self.collect('odom_raw', 1.0)
        filt = self.collect('filtered', 1.0)
        cov0 = raw[-1].pose.covariance[0] if raw else float('nan')
        self.report(3, '/odom_raw + /odometry/filtered',
                    rate(raw) >= 20 and rate(filt) >= 20 and abs(cov0 - 0.01) < 1e-9,
                    f'{rate(raw):.1f} Hz / {rate(filt):.1f} Hz, odom_raw cov[0] {cov0}')

        js = self.latest('joints')
        names = set(js.name) if js else set()
        self.report(4, '/joint_states', {'left_wheel_joint', 'right_wheel_joint'} <= names,
                    f'joints {sorted(names)}')

        img = self.collect('image', 1.0)
        fmt = img[-1].format if img else '-'
        self.report(5, '/camera/image_raw/compressed', rate(img) >= 5 and 'jpeg' in fmt,
                    f'{rate(img):.1f} Hz, format "{fmt}"')

        ok = False
        end = time.monotonic() + WAIT
        while not ok and time.monotonic() < end:
            ok = self.tf.can_transform('odom', 'base_link', Time())
            rclpy.spin_once(self, timeout_sec=0.05)
        self.report(6, 'TF odom -> base_link', ok, 'lookup ok' if ok else 'no transform')

        self.check_lidar_direction()

        p0 = self.latest('filtered')
        self.drive(0.15, 0.0, 2.0)
        self.stop()
        self.spin_wall(0.5)
        p1 = self.latest('filtered')
        d = math.dist((p0.pose.pose.position.x, p0.pose.pose.position.y),
                      (p1.pose.pose.position.x, p1.pose.pose.position.y)) if p0 and p1 else 0.0
        self.report(8, 'drive 0.15 m/s for 2 s', abs(d - 0.30) <= 0.06, f'moved {d:.3f} m (0.30 +- 0.06)')

        # 10 before 9: turn away from the block ahead before the fast straight run
        msgs = self.drive(0.0, 2.0, 1.5)
        self.stop()
        wmax = max((abs(m.twist.twist.angular.z) for m in msgs), default=0.0)
        self.report(10, 'angular limit (asked 2.0)', 0.5 < wmax <= 1.05, f'max |w| {wmax:.3f} rad/s (<= 1.05)')
        self.spin_wall(0.5)

        msgs = self.drive(0.5, 0.0, 1.5)
        vmax = max((abs(m.twist.twist.linear.x) for m in msgs), default=0.0)
        self.report(9, 'linear limit (asked 0.5)', 0.1 < vmax <= 0.21, f'max |v| {vmax:.3f} m/s (<= 0.21)')

        # 11: stop publishing and watch the wheels' own odometry
        self.msgs['odom_raw'] = []
        t0 = self.sim_now()
        wall0 = time.monotonic()
        stopped_at = None
        while self.sim_now() - t0 < 2.0 and time.monotonic() - wall0 < 8:
            rclpy.spin_once(self, timeout_sec=0.01)
            if self.msgs['odom_raw'] and abs(self.msgs['odom_raw'][-1].twist.twist.linear.x) < 0.01:
                stopped_at = self.sim_now() - t0
                break
        self.report(11, 'stops when commands stop', stopped_at is not None and stopped_at <= 1.0,
                    f'|v| < 0.01 after {stopped_at:.2f} s' if stopped_at is not None else 'still moving after 2 s')
        self.stop()

    def check_lidar_direction(self):
        try:
            from ament_index_python.packages import get_package_share_directory
            path = os.path.join(get_package_share_directory('miniros_gazebo'), 'config', 'field_aplab.yaml')
            with open(path) as fh:
                block_h = yaml.safe_load(fh)['heights']['block']
        except Exception as exc:   # package not sourced: still run the check
            print(f'    (field yaml not found: {exc}; assuming blocks present)')
            block_h = 0.2
        if block_h == 0:
            self.report(7, 'LiDAR direction at spawn', None, 'skipped: heights.block == 0')
            return
        s = self.latest('scan')
        front, back = s.ranges[0], s.ranges[180]
        self.report(7, 'LiDAR direction at spawn',
                    abs(front - 0.63) <= 0.05 and abs(back - 0.21) <= 0.03,
                    f'front {front:.3f} m (0.63 +- 0.05), back {back:.3f} m (0.21 +- 0.03)')


def main():
    rclpy.init()
    node = Smoke()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        fails = node.results.count('FAIL')
        print(f'\n{node.results.count("PASS")} PASS, {fails} FAIL, {node.results.count("SKIP")} SKIP')
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(1 if fails or not node.results else 0)


if __name__ == '__main__':
    main()
