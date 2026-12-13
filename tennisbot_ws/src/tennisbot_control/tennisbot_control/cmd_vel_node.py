"""Translate fresh stamped body velocity commands into wheel commands."""
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import TwistStamped
from tennisbot_interfaces.msg import WheelCommand
from .common import parameters, geometry, stamp_ns
from .kinematics import wheels


class CmdVelNode(Node):
    def __init__(self):
        super().__init__('cmd_vel_node')
        p = parameters(self, dict(wheel_radius_m=0.040, wheel_track_m=0.135,
                                   frequency_hz=25.0,
                                   input_timeout_s=0.20, max_linear_m_s=1.5,
                                   max_angular_rad_s=2.0, max_wheel_rpm=200.0))
        self.radius, self.track = geometry(p)
        if not (20 <= p['frequency_hz'] <= 50 and 0.08 <= p['input_timeout_s'] <= 0.25
                and all(math.isfinite(p[k]) and p[k] > 0 for k in
                        ('max_linear_m_s', 'max_angular_rad_s', 'max_wheel_rpm'))
                and p['max_wheel_rpm'] <= 467):
            raise ValueError('Invalid controller parameters')
        self.p = p
        self.max_wheel = p['max_wheel_rpm'] * 2 * math.pi / 60
        self.last_stamp = None
        self.last_published_stamp = None
        self.command = None
        self.last_rx = None
        self.sent_active = False
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        self.pub = self.create_publisher(WheelCommand, '/wheel_commands', qos)
        self.sub = self.create_subscription(TwistStamped, '/cmd_vel', self.receive, qos)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(1 / p['frequency_hz'], self.tick, clock=self.steady)
        self.get_logger().info('Waiting for fresh TwistStamped commands; no automatic movement.')

    def invalidate(self):
        self.command = None
        self.last_rx = None
        if self.sent_active:
            # A new, deliberate zero safety command, not a refreshed stale target.
            self.publish_zero()
            self.sent_active = False

    def publish_zero(self):
        msg = WheelCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(msg)

    def receive(self, msg):
        t = stamp_ns(msg.header)
        if self.last_stamp is not None and t <= self.last_stamp:
            return  # ignore duplicate or out-of-order input before freshness checks
        age = (self.get_clock().now().nanoseconds - t) / 1e9
        v, w = msg.twist.linear.x, msg.twist.angular.z
        unused = (msg.twist.linear.y, msg.twist.linear.z,
                  msg.twist.angular.x, msg.twist.angular.y)
        if (t <= 0 or age < -0.05 or age > self.p['input_timeout_s']
                or msg.header.frame_id not in ('', 'base_link')
                or not all(math.isfinite(x) for x in (v, w, *unused))
                or any(abs(x) > 1e-9 for x in unused)):
            self.invalidate()
            return
        self.last_stamp = t
        # Scale both body components together, preserving curvature.
        scale = min(1.0, self.p['max_linear_m_s'] / abs(v) if v else 1.0,
                    self.p['max_angular_rad_s'] / abs(w) if w else 1.0)
        l, r = wheels(v * scale, w * scale, self.radius, self.track, self.max_wheel)
        self.command = (msg.header.stamp, l, r)
        self.last_rx = time.monotonic()

    def tick(self):
        if self.command is None:
            return
        stamp, l, r = self.command
        age = (self.get_clock().now().nanoseconds - self.last_stamp) / 1e9
        if (time.monotonic() - self.last_rx > self.p['input_timeout_s']
                or age > self.p['input_timeout_s'] or age < -0.05):
            self.invalidate()
            return  # silence lets the motor node timeout and disarm
        if self.last_published_stamp == self.last_stamp:
            return  # one publish per unique upstream command
        msg = WheelCommand()
        msg.header.stamp = stamp  # preserve original upstream timestamp
        msg.header.frame_id = 'base_link'
        msg.left_rad_s = l
        msg.right_rad_s = r
        self.pub.publish(msg)
        self.last_published_stamp = self.last_stamp
        self.sent_active = True


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CmdVelNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.publish_zero()  # best effort; motor timeout is fallback
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
