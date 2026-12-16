"""Drive a set distance or turn a set angle using odometry. For testing the base.

    ros2 run tennisbot_base move forward 0.5      # metres, negative = backward
    ros2 run tennisbot_base move turn 90          # degrees, positive = left
"""
import argparse
import math

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class Move(Node):
    def __init__(self, kind, amount, speed):
        super().__init__('move')
        self.kind = kind
        self.goal = amount if kind == 'forward' else math.radians(amount)
        self.speed = speed
        self.travelled = 0.0
        self.last = None
        self.start = None
        self.done = False
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)

    def on_odom(self, msg):
        position, yaw = msg.pose.pose.position, yaw_of(msg.pose.pose.orientation)
        if self.start is None:
            self.start = (position.x, position.y, yaw)
        if self.last is not None:
            x, y, last_yaw = self.last
            if self.kind == 'forward':
                step = math.hypot(position.x - x, position.y - y)
                self.travelled += math.copysign(step, msg.twist.twist.linear.x)
            else:
                self.travelled += wrap(yaw - last_yaw)
        self.last = (position.x, position.y, yaw)

        remaining = self.goal - self.travelled
        tolerance = 0.005 if self.kind == 'forward' else math.radians(1)
        command = Twist()
        if abs(remaining) <= tolerance or remaining * self.goal < 0:
            self.done = True
        else:
            # Slow down near the goal, but keep enough speed to actually move.
            # Turn floor 0.8 rad/s = about 13 wheel RPM: below about 8 RPM a wheel can stall
            # against floor friction (STALL fault at 6 RPM, 2026-12-16).
            gain, floor = (2.0, 0.05) if self.kind == 'forward' else (2.0, 0.8)
            value = math.copysign(max(floor, min(self.speed, gain * abs(remaining))), remaining)
            if self.kind == 'forward':
                command.linear.x = value
            else:
                command.angular.z = value
        self.pub.publish(command)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('kind', choices=['forward', 'turn'])
    parser.add_argument('amount', type=float, help='metres or degrees')
    parser.add_argument('--speed', type=float, help='m/s or rad/s (default 0.2 / 1.0)')
    args = parser.parse_args()
    speed = args.speed or (0.2 if args.kind == 'forward' else 1.0)

    rclpy.init()
    node = Move(args.kind, args.amount, speed)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=1.0)
            if node.last is None:
                node.get_logger().info('Waiting for /odom...', throttle_duration_sec=2.0)
        if args.kind == 'forward':
            print(f'Done: moved {node.travelled:.3f} m')
        else:
            print(f'Done: turned {math.degrees(node.travelled):.1f} deg')
        if node.start is not None and node.last is not None:
            x0, y0, yaw0 = node.start
            x, y, yaw = node.last
            sideways = -(x - x0) * math.sin(yaw0) + (y - y0) * math.cos(yaw0)
            print(f'      heading change {math.degrees(wrap(yaw - yaw0)):+.1f} deg, '
                  f'sideways drift {sideways * 100:+.1f} cm (positive = left)')
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
