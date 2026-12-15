"""serial_bridge: connects the ESP32 robot_controller to ROS 2.

Subscribes
  /cmd_vel               geometry_msgs/Twist   -> CMD frames at cmd_rate_hz
  /emergency_stop_reset  std_msgs/Bool         -> RST frame (data == true)
  /lidar/enable          std_msgs/Bool         LiDAR motor on/off (overrides lidar_enabled)
  /lidar/pwm             std_msgs/Int32        0 = automatic 300 RPM, 1..255 = manual PWM
  /buzzer                std_msgs/Int32MultiArray [mode, hz, duty, ms] -> BUZ frame
                         (mode 0 off, 1 active, 2 passive; repeat to keep it on)
  /led                   std_msgs/Int32MultiArray [on, ms] -> LED frame (ms 0 = status)
Publishes
  /emergency_stop        std_msgs/Bool         latched E-stop state
  /emergency_stop_pressed std_msgs/Bool        switch pressed right now
  /lidar/state           std_msgs/Float32MultiArray [on, rpm, pwm, manual]   (fw >= v0.5)
  /indicators            std_msgs/Int32MultiArray [led, buzzer]              (fw >= v0.5)
  /wheel_debug           std_msgs/Float32MultiArray
                         [target_L, target_R, measured_L, measured_R, pwm_L, pwm_R]
  /odom_raw              nav_msgs/Odometry     wheel odometry (odom -> base_link)
  /joint_states          sensor_msgs/JointState  wheel angles for robot_state_publisher
  /imu/data_raw          sensor_msgs/Imu       MPU6050, gyro bias removed, no orientation
  /scan                  sensor_msgs/LaserScan LDS02RR, 360 readings, ~5 Hz
Services
  /reset_odometry        std_srvs/Trigger      pose back to (0, 0, 0)

TF: this node does NOT broadcast odom -> base_link. That transform belongs to
the robot_localization EKF only (project rule: no duplicate TF publishers).

Safety notes
  * A /cmd_vel older than cmd_timeout is replaced by zero (explicit stop).
  * The ESP32 has its own 500 ms watchdog, so a crashed bridge or unplugged
    cable also stops the robot. This node is not a safety device.
"""

import math
import signal
import threading
import time

import rclpy
import serial
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.event_handler import PublisherEventCallbacks, SubscriptionEventCallbacks
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import Bool, Float32MultiArray, Int32, Int32MultiArray
from std_srvs.srv import Trigger

from miniros_base import protocol
from miniros_base.imu_bias import GyroBias
from miniros_base.lidar import NUM_READINGS, ScanAssembler
from miniros_base.odometry import DiffDriveOdometry
from miniros_base.startup_reset import StartupReset


def stamp_now(offset_s: float = 0.0) -> Time:
    """Header stamp from the system clock (cheap; node.get_clock().now() costs
    ~0.3 ms per call on the Pi). This driver does not support use_sim_time."""
    t = time.time_ns() + int(offset_s * 1e9)
    return Time(sec=t // 1_000_000_000, nanosec=t % 1_000_000_000)


def diagonal_covariance(diag):
    """N diagonal values -> row-major NxN covariance (6 -> 36 floats, 3 -> 9)."""
    n = len(diag)
    if n not in (3, 6):
        raise ValueError('covariance diagonal needs 3 or 6 values')
    cov = [0.0] * (n * n)
    for i, value in enumerate(diag):
        cov[i * (n + 1)] = float(value)
    return cov


class SerialBridge(Node):

    def __init__(self):
        super().__init__('serial_bridge')
        self.port = self.declare_parameter('port', '/dev/esp32').value
        self.baud = int(self.declare_parameter('baud', 460800).value)
        self.cmd_rate = float(self.declare_parameter('cmd_rate_hz', 20.0).value)
        self.cmd_timeout = float(self.declare_parameter('cmd_timeout', 0.5).value)

        # Odometry geometry (real values live in base.yaml)
        wheel_radius = float(self.declare_parameter('wheel_radius', 0.0425).value)
        wheel_base = float(self.declare_parameter('wheel_base', 0.183).value)
        ticks_per_rev = int(self.declare_parameter('ticks_per_rev', 2900).value)
        velocity_window = float(self.declare_parameter('velocity_window', 0.1).value)
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        self.publish_joints = bool(self.declare_parameter('publish_joint_states', True).value)
        self.joint_names = [
            self.declare_parameter('left_wheel_joint', 'left_wheel_joint').value,
            self.declare_parameter('right_wheel_joint', 'right_wheel_joint').value,
        ]
        self.pose_cov = diagonal_covariance(self.declare_parameter(
            'pose_covariance_diagonal', [0.01, 0.01, 1e6, 1e6, 1e6, 0.05]).value)
        self.twist_cov = diagonal_covariance(self.declare_parameter(
            'twist_covariance_diagonal', [0.001, 0.001, 1e6, 1e6, 1e6, 0.01]).value)
        self.odometry = DiffDriveOdometry(wheel_radius, wheel_base, ticks_per_rev,
                                          velocity_window)
        self.get_logger().info(
            f'Odometry: wheel_radius={wheel_radius} wheel_base={wheel_base} '
            f'ticks_per_rev={ticks_per_rev} (must match firmware config.h)')

        # IMU
        self.imu_frame = self.declare_parameter('imu_frame', 'imu_link').value
        self.gyro_bias = GyroBias(float(self.declare_parameter('imu_bias_seconds', 3.0).value))
        # measured scale correction for gyro z (real / gyro), see base.yaml
        self.gyro_z_scale = float(self.declare_parameter('gyro_z_scale', 1.0).value)
        self.gyro_cov = diagonal_covariance(self.declare_parameter(
            'angular_velocity_covariance_diagonal', [0.0001, 0.0001, 0.0001]).value)
        self.accel_cov = diagonal_covariance(self.declare_parameter(
            'linear_acceleration_covariance_diagonal', [0.01, 0.01, 0.01]).value)
        self.last_imu_ok = None

        # LiDAR
        self.laser_frame = self.declare_parameter('laser_frame', 'laser_link').value
        self.lidar_enabled = bool(self.declare_parameter('lidar_enabled', True).value)
        self.scans = ScanAssembler(
            range_min=float(self.declare_parameter('lidar_range_min', 0.15).value),
            range_max=float(self.declare_parameter('lidar_range_max', 6.0).value),
            reverse=bool(self.declare_parameter('lidar_reverse', True).value),
            offset_deg=float(self.declare_parameter('lidar_angle_offset_deg', 0.0).value))
        self.lidar_pwm = 0               # 0 = automatic RPM control in the ESP32
        self.lidar_bad = 0
        self.lidar_bad_reported = 0

        self.ser = None
        self.parser = protocol.FrameParser()
        self.last_cmd = (0.0, 0.0)
        self.last_cmd_time = 0.0
        self.last_rx_time = 0.0
        # reset a silent ESP32 at start-up only (never after the first frame: E-stop latch)
        self.startup_reset = StartupReset() if bool(
            self.declare_parameter('startup_reset', True).value) else None
        self.last_estop = None

        # No default QoS event handlers: rclpy re-adds them to the wait set on every
        # executor wake-up (measurable CPU on the Pi) and we do not use them.
        pub_ev = {'event_callbacks': PublisherEventCallbacks(use_default_callbacks=False)}
        sub_ev = {'event_callbacks': SubscriptionEventCallbacks(use_default_callbacks=False)}
        self.estop_pub = self.create_publisher(Bool, 'emergency_stop', 10, **pub_ev)
        self.debug_pub = self.create_publisher(Float32MultiArray, 'wheel_debug', 10, **pub_ev)
        self.odom_pub = self.create_publisher(Odometry, 'odom_raw', 10, **pub_ev)
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10, **pub_ev)
        self.imu_pub = self.create_publisher(Imu, 'imu/data_raw', 10, **pub_ev)
        self.scan_pub = self.create_publisher(LaserScan, 'scan', 10, **pub_ev)
        self.pressed_pub = self.create_publisher(Bool, 'emergency_stop_pressed', 10, **pub_ev)
        self.lidar_state_pub = self.create_publisher(Float32MultiArray, 'lidar/state', 10,
                                                     **pub_ev)
        self.indicator_pub = self.create_publisher(Int32MultiArray, 'indicators', 10, **pub_ev)
        self.create_subscription(Bool, 'lidar/enable', self.on_lidar_enable, 10, **sub_ev)
        self.create_subscription(Int32, 'lidar/pwm', self.on_lidar_pwm, 10, **sub_ev)
        self.create_subscription(Int32MultiArray, 'buzzer', self.on_buzzer, 10, **sub_ev)
        self.create_subscription(Int32MultiArray, 'led', self.on_led, 10, **sub_ev)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd_vel, 10, **sub_ev)
        self.create_subscription(Bool, 'emergency_stop_reset', self.on_reset, 10, **sub_ev)
        self.create_service(Trigger, 'reset_odometry', self.on_reset_odometry)
        self.esp_resets_reported = 0

        self.reset_odom_requested = False

        # Threads: the ROS executor (main thread) handles /cmd_vel, services and
        # the slow timers; a reader thread blocks on the serial port and publishes
        # what the ESP32 sends. (A 100 Hz polling timer cost ~half a CPU core in
        # rclpy executor overhead.) rclpy publishers are thread-safe.
        self.ser_lock = threading.Lock()
        self.create_timer(1.0 / self.cmd_rate, self.send_cmd)
        self.create_timer(5.0, self.report_link)
        self.create_timer(1.0, self.check_startup_reset)
        self.create_timer(1.0, self.send_lidar_state)   # ESP32 stops the LiDAR after 3 s without it
        self.open_serial()
        self.running = True
        self.reader = threading.Thread(target=self.reader_loop, name='serial_reader', daemon=True)
        self.reader.start()

    # ---------------- serial port ----------------

    def open_serial(self):
        with self.ser_lock:
            if self.ser is not None:
                return
            try:
                # exclusive: a second bridge (or test script) cannot open the port,
                # so two programs never send commands to the robot at the same time
                self.ser = serial.Serial(self.port, self.baud, timeout=0.05,
                                         write_timeout=0.1, exclusive=True)
                self.get_logger().info(f'Opened {self.port} @ {self.baud}')
                if self.startup_reset is not None:
                    self.startup_reset.on_open(time.monotonic())
            except serial.SerialException as e:
                self.ser = None
                self.get_logger().warn(f'Cannot open {self.port}: {e}',
                                       throttle_duration_sec=5.0)

    def close_serial(self):
        with self.ser_lock:
            ser, self.ser = self.ser, None
        if ser is not None:
            try:
                ser.close()
            except (serial.SerialException, OSError):
                pass

    def write(self, frame: bytes):
        failed = None
        with self.ser_lock:
            if self.ser is None:
                return
            try:
                self.ser.write(frame)
            except (serial.SerialException, OSError) as e:
                failed = e
        if failed is not None:
            self.get_logger().error(f'Serial write failed: {failed}')
            self.close_serial()

    # ---------------- ROS -> ESP32 ----------------

    def on_cmd_vel(self, msg: Twist):
        self.last_cmd = (float(msg.linear.x), float(msg.angular.z))
        self.last_cmd_time = time.monotonic()

    def send_cmd(self):
        if self.ser is None:
            self.open_serial()
            return
        fresh = time.monotonic() - self.last_cmd_time < self.cmd_timeout
        v, w = self.last_cmd if fresh else (0.0, 0.0)
        self.write(protocol.encode_cmd(v, w))

    def send_lidar_state(self):
        # repeated every second, so an ESP32 restart picks the settings up again
        self.write(protocol.encode_lid(self.lidar_enabled))
        self.write(protocol.encode_ldp(self.lidar_pwm))

    def on_lidar_enable(self, msg: Bool):
        if bool(msg.data) != self.lidar_enabled:
            self.get_logger().info(f'LiDAR motor {"ON" if msg.data else "OFF"}')
        self.lidar_enabled = bool(msg.data)
        self.write(protocol.encode_lid(self.lidar_enabled))

    def on_lidar_pwm(self, msg: Int32):
        self.lidar_pwm = max(0, min(255, int(msg.data)))
        self.write(protocol.encode_ldp(self.lidar_pwm))

    def on_buzzer(self, msg: Int32MultiArray):
        if len(msg.data) == 4:
            self.write(protocol.encode_buz(*msg.data))

    def on_led(self, msg: Int32MultiArray):
        if len(msg.data) == 2:
            self.write(protocol.encode_led(bool(msg.data[0]), msg.data[1]))

    def on_reset(self, msg: Bool):
        if msg.data:
            self.get_logger().info('Sending E-stop reset')
            self.write(protocol.encode('RST'))

    def on_reset_odometry(self, request, response):
        # applied by the reader thread before the next ODO frame (no data race)
        self.reset_odom_requested = True
        self.get_logger().info('Odometry reset to (0, 0, 0)')
        response.success = True
        response.message = 'odometry pose reset to x=0 y=0 theta=0'
        return response

    # ---------------- ESP32 -> ROS (reader thread) ----------------

    def reader_loop(self):
        while self.running:
            ser = self.ser
            if ser is None:
                time.sleep(0.1)          # send_cmd() re-opens the port
                continue
            try:
                data = ser.read(ser.in_waiting or 1)    # blocks up to 50 ms
            except (serial.SerialException, OSError, TypeError) as e:
                if self.running:
                    self.get_logger().error(f'Serial read failed: {e}')
                self.close_serial()
                continue
            if not data:
                continue
            for body in self.parser.feed(data):
                self.last_rx_time = time.monotonic()
                if self.startup_reset is not None and self.startup_reset.armed:
                    self.startup_reset.on_frame()
                try:
                    self.handle_frame(body)
                except Exception as e:     # never let one bad frame kill the thread
                    self.get_logger().error(f'Frame handling failed ({body[:20]}): {e}',
                                            throttle_duration_sec=5.0)

    def stop_reader(self):
        self.running = False
        self.reader.join(timeout=1.0)

    # NOTE: do not name this `handle` - rclpy.Node already uses that attribute
    def handle_frame(self, body: str):
        kind = body.split(',', 1)[0]
        if kind == 'LDS':
            lds = protocol.parse_lds(body)
            if lds is not None:
                scan = self.scans.feed(lds.index, lds.rpm, lds.dist_mm)
                if scan is not None:
                    self.publish_scan(scan)
        elif kind == 'IMU':
            imu = protocol.parse_imu(body)
            if imu is not None:
                self.publish_imu(imu)
        elif kind == 'ODO':
            odo = protocol.parse_odo(body)
            if odo is not None:
                msg = Float32MultiArray()
                msg.data = [odo.target_left, odo.target_right, odo.vel_left,
                            odo.vel_right, float(odo.pwm_left), float(odo.pwm_right)]
                self.debug_pub.publish(msg)
                self.publish_odometry(odo)
        elif kind == 'STA':
            sta = protocol.parse_status(body)
            if sta is not None:
                self.estop_pub.publish(Bool(data=sta.estop_latched))
                self.pressed_pub.publish(Bool(data=sta.estop_pressed))
                if sta.extended:
                    self.lidar_state_pub.publish(Float32MultiArray(data=[
                        float(sta.lidar_on), float(sta.lidar_rpm), float(sta.lidar_pwm),
                        float(sta.lidar_manual)]))
                    self.indicator_pub.publish(Int32MultiArray(data=[
                        int(sta.led_on), int(sta.buzzer_on)]))
                # one logger call per severity: rclpy refuses a call site whose
                # severity changes between calls
                if sta.estop_latched != self.last_estop:
                    if sta.estop_latched:
                        self.get_logger().warn('E-stop latched: True')
                    else:
                        self.get_logger().info('E-stop latched: False')
                    self.last_estop = sta.estop_latched
                if sta.imu_ok != self.last_imu_ok:
                    if sta.imu_ok:
                        self.get_logger().info('IMU ok: True')
                    else:
                        self.get_logger().warn('IMU ok: False')
                    self.last_imu_ok = sta.imu_ok
                self.lidar_bad = sta.lidar_bad
        elif kind == 'LOG':
            self.get_logger().info(f'[esp32] {body[4:]}')

    def publish_odometry(self, odo):
        if self.reset_odom_requested:
            self.reset_odom_requested = False
            self.odometry.reset_pose()
        s = self.odometry.update(odo.ms, odo.ticks_left, odo.ticks_right)
        if self.odometry.resets != self.esp_resets_reported:
            self.esp_resets_reported = self.odometry.resets
            self.get_logger().warn('ESP32 restart detected - odometry pose kept')
        stamp = stamp_now()

        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x = s.x
        msg.pose.pose.position.y = s.y
        msg.pose.pose.orientation.z = math.sin(s.theta / 2.0)
        msg.pose.pose.orientation.w = math.cos(s.theta / 2.0)
        msg.pose.covariance = self.pose_cov
        msg.twist.twist.linear.x = s.v
        msg.twist.twist.angular.z = s.w
        msg.twist.covariance = self.twist_cov
        self.odom_pub.publish(msg)

        if self.publish_joints:
            js = JointState()
            js.header.stamp = stamp
            js.name = self.joint_names
            js.position = [s.left_angle, s.right_angle]
            js.velocity = [s.left_speed, s.right_speed]
            self.joint_pub.publish(js)

    def publish_imu(self, imu):
        s = self.odometry.state
        still = abs(s.v) < 0.002 and abs(s.w) < 0.02
        if self.gyro_bias.add(time.monotonic(), imu.gyro, still):
            b = self.gyro_bias.bias
            self.get_logger().info(
                f'Gyro bias calibrated: x={b[0]:+.4f} y={b[1]:+.4f} z={b[2]:+.4f} rad/s')
        gx, gy, gz = self.gyro_bias.correct(imu.gyro)

        msg = Imu()
        msg.header.stamp = stamp_now()
        msg.header.frame_id = self.imu_frame
        msg.orientation_covariance[0] = -1.0          # no orientation estimate
        msg.angular_velocity.x = gx
        msg.angular_velocity.y = gy
        msg.angular_velocity.z = gz * self.gyro_z_scale
        msg.angular_velocity_covariance = self.gyro_cov
        msg.linear_acceleration.x = imu.accel[0]
        msg.linear_acceleration.y = imu.accel[1]
        msg.linear_acceleration.z = imu.accel[2]
        msg.linear_acceleration_covariance = self.accel_cov
        self.imu_pub.publish(msg)

    def publish_scan(self, scan):
        scan_time = 60.0 / scan.rpm if scan.rpm > 1.0 else 0.2
        msg = LaserScan()
        msg.header.stamp = stamp_now(-scan_time)      # time of the first reading
        msg.header.frame_id = self.laser_frame
        msg.angle_min = 0.0
        msg.angle_increment = 2.0 * math.pi / NUM_READINGS
        msg.angle_max = msg.angle_increment * (NUM_READINGS - 1)
        msg.scan_time = scan_time
        msg.time_increment = scan_time / NUM_READINGS
        msg.range_min = self.scans.range_min
        msg.range_max = self.scans.range_max
        msg.ranges = scan.ranges
        self.scan_pub.publish(msg)

    def check_startup_reset(self):
        if self.startup_reset is None or not self.startup_reset.should_reset(time.monotonic()):
            return
        self.get_logger().warn(
            f'No frame from the ESP32 since start-up (bad frames {self.parser.bad}): '
            f'resetting it through the USB-UART and re-opening the port '
            f'(try {self.startup_reset.tries}/{self.startup_reset.max_tries})')
        with self.ser_lock:
            if self.ser is None:
                return
            try:
                # like esptool's hard reset: GPIO0 high (DTR off), EN low (RTS on), release
                self.ser.dtr = False
                self.ser.rts = True
                time.sleep(0.1)
                self.ser.rts = False
            except (serial.SerialException, OSError) as e:
                self.get_logger().error(f'ESP32 reset failed: {e}')
        # re-open: sets 460800 again in case another program (e.g. ModemManager probing a
        # new tty at boot) changed the port settings; send_cmd() opens it on its next tick
        self.close_serial()

    def report_link(self):
        age = time.monotonic() - self.last_rx_time
        if self.ser is not None and age > 1.0:
            self.get_logger().warn(f'No valid data from ESP32 for {age:.1f} s')
        if self.lidar_bad - self.lidar_bad_reported > 20:
            self.get_logger().warn(
                f'LiDAR: {self.lidar_bad - self.lidar_bad_reported} bad packets in 5 s')
        self.lidar_bad_reported = self.lidar_bad
        self.get_logger().debug(f'frames good={self.parser.good} bad={self.parser.bad}')


def _raise_interrupt(signum, frame):
    raise KeyboardInterrupt


def main(args=None):
    # Handle Ctrl+C / SIGINT / SIGTERM ourselves so the shutdown below always
    # runs (send a zero command, close the port). With rclpy's own handler the
    # context is shut down first and spin() dies with an RCLError instead.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _raise_interrupt)
    signal.signal(signal.SIGTERM, _raise_interrupt)
    node = SerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down: sending zero command')
    finally:
        node.stop_reader()
        node.write(protocol.encode_cmd(0.0, 0.0))   # best-effort stop
        node.write(protocol.encode_lid(False))
        node.close_serial()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
