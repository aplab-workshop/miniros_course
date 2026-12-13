"""cmd_vel_mux: command-source arbitration (manual teleop vs Nav2).

    /cmd_vel_teleop  (web / keyboard teleop)  priority 1 (highest)
    /cmd_vel_nav     (Nav2, later)            priority 2
        -> /cmd_vel  (serial_bridge -> ESP32)
    /cmd_vel_source  std_msgs/String  name of the active source ('' = none)

A source is active while its messages keep arriving (timeout per source).
A higher-priority source always wins: touching teleop overrides Nav2.
When the active source stops, ONE zero command is published, then nothing
(so test scripts may still publish /cmd_vel directly when no source is active).
This node is not a safety device: serial_bridge and the ESP32 keep their own
watchdogs, the ESP32 clamps the speed limits.
"""

from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import rclpy
from geometry_msgs.msg import Twist
from rclpy.event_handler import PublisherEventCallbacks, SubscriptionEventCallbacks
from rclpy.node import Node
from std_msgs.msg import String


@dataclass
class Source:
    name: str
    topic: str
    priority: int        # smaller = more important
    timeout: float       # s


class TwistMux:
    """Pure arbitration logic (no ROS), unit-tested."""

    def __init__(self, sources: List[Source]):
        self.sources = sorted(sources, key=lambda s: s.priority)
        self.last: Dict[str, Tuple[float, float, float]] = {}   # name -> (t, v, w)

    def update(self, name: str, v: float, w: float, now: float):
        self.last[name] = (now, v, w)

    def active(self, now: float) -> Optional[str]:
        for s in self.sources:
            t = self.last.get(s.name)
            if t is not None and now - t[0] <= s.timeout:
                return s.name
        return None

    def command(self, now: float) -> Optional[Tuple[float, float]]:
        name = self.active(now)
        if name is None:
            return None
        _, v, w = self.last[name]
        return v, w


class CmdVelMux(Node):

    def __init__(self):
        super().__init__('cmd_vel_mux')
        teleop_timeout = float(self.declare_parameter('teleop_timeout', 0.5).value)
        nav_timeout = float(self.declare_parameter('nav_timeout', 0.5).value)
        rate = float(self.declare_parameter('rate_hz', 20.0).value)
        self.mux = TwistMux([
            Source('teleop', 'cmd_vel_teleop', 1, teleop_timeout),
            Source('nav', 'cmd_vel_nav', 2, nav_timeout),
        ])
        pub_ev = {'event_callbacks': PublisherEventCallbacks(use_default_callbacks=False)}
        sub_ev = {'event_callbacks': SubscriptionEventCallbacks(use_default_callbacks=False)}
        self.out = self.create_publisher(Twist, 'cmd_vel', 10, **pub_ev)
        self.source_pub = self.create_publisher(String, 'cmd_vel_source', 10, **pub_ev)
        for s in self.mux.sources:
            self.create_subscription(Twist, s.topic,
                                     lambda m, n=s.name: self.on_cmd(n, m), 10, **sub_ev)
        self.current = None
        self.last_source_pub = 0.0
        self.create_timer(1.0 / rate, self.tick)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd(self, name: str, msg: Twist):
        self.mux.update(name, float(msg.linear.x), float(msg.angular.z), self.now())

    def tick(self):
        now = self.now()
        name = self.mux.active(now)
        if name != self.current:
            if name is None:
                self.out.publish(Twist())          # source released: stop once
            self.get_logger().info(f'Active command source: {name or "none"}')
            self.current = name
            self.source_pub.publish(String(data=name or ''))
            self.last_source_pub = now
        elif now - self.last_source_pub >= 1.0:    # heartbeat for late joiners
            self.source_pub.publish(String(data=name or ''))
            self.last_source_pub = now
        cmd = self.mux.command(now)
        if cmd is not None:
            t = Twist()
            t.linear.x, t.angular.z = cmd
            self.out.publish(t)


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelMux()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.out.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
