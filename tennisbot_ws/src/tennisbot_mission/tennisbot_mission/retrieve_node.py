"""Retrieve one tennis ball on request.

    ros2 service call /retrieve/start std_srvs/srv/Trigger
    ros2 service call /retrieve/cancel std_srvs/srv/Trigger

Needs base_node, arm_node, the camera and the vision node running.
Subscribes:  /odom, /vision/balls_2d
Publishes:   /cmd_vel, /retrieve/state (std_msgs/String)
Calls:       /arm/open, /arm/close
"""
from collections import deque
from dataclasses import asdict
import math

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tennisbot_base.params import declare_all
from vision_msgs.msg import Detection2DArray

from .retrieval import ACTIVE, Retriever, Settings


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class RetrieveNode(Node):
    def __init__(self):
        super().__init__('retrieve_node')
        p = declare_all(self, dict(asdict(Settings()), rate_hz=20., dry_run=False))
        self.dry_run = p.pop('dry_run')
        rate_hz = p.pop('rate_hz')

        self.retriever = Retriever(Settings(**p))
        self.poses = deque(maxlen=60)   # (time, (x, y, yaw)): about 2 s of odometry
        self.reported = None

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/retrieve/state', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Detection2DArray, '/vision/balls_2d', self.on_balls,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.arm = {name: self.create_client(Trigger, f'/arm/{name}')
                    for name in ('open', 'close')}
        self.create_service(Trigger, '/retrieve/start', self.on_start)
        self.create_service(Trigger, '/retrieve/cancel', self.on_cancel)
        self.create_timer(1 / rate_hz, self.tick)
        if self.dry_run:
            self.get_logger().warn('Dry run: deciding and logging, not driving or moving the arm')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg):
        p = msg.pose.pose
        self.poses.append((seconds(msg.header.stamp),
                           (p.position.x, p.position.y, yaw_of(p.orientation))))

    def pose_at(self, t):
        """Odometry pose closest in time to t (the moment an image was taken)."""
        if not self.poses:
            return None
        return min(self.poses, key=lambda tp: abs(tp[0] - t))[1]

    def on_balls(self, msg):
        pose = self.pose_at(seconds(msg.header.stamp))
        if pose is None:
            return
        balls = [(d.bbox.center.position.x, d.bbox.center.position.y, d.bbox.size_x,
                  d.bbox.size_y) for d in msg.detections]
        self.retriever.on_balls(self.now(), pose, balls)

    def on_start(self, request, response):
        if not self.poses:
            response.success, response.message = False, 'No /odom yet: is base_node running?'
            return response
        self.call_arm('open')
        self.retriever.start(self.now())
        response.success, response.message = True, 'Retrieving'
        return response

    def on_cancel(self, request, response):
        self.retriever.cancel(self.now())
        self.stop()
        response.success, response.message = True, 'Cancelled'
        return response

    def tick(self):
        r = self.retriever
        if r.state in ACTIVE and self.poses:
            cmd = r.step(self.now(), self.poses[-1][1])
            if cmd.arm:
                self.call_arm(cmd.arm)
            self.drive(cmd.v, cmd.w)
        if (r.state, r.reason) != self.reported:
            if self.reported is not None and self.reported[0] in ACTIVE and r.state not in ACTIVE:
                self.stop()
            self.reported = (r.state, r.reason)
            self.get_logger().info(f'{r.state}: {r.reason}')
            self.state_pub.publish(String(data=r.state))

    def drive(self, v, w):
        if self.dry_run:
            return
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(v), float(w)
        self.cmd_pub.publish(cmd)

    def stop(self):
        if not self.dry_run:
            self.cmd_pub.publish(Twist())

    def call_arm(self, name):
        if self.dry_run:
            self.get_logger().info(f'(dry run) arm {name}')
            return
        client = self.arm[name]
        if not client.service_is_ready():
            self.get_logger().warn(f'/arm/{name} not available: is arm_node running?')
            return
        client.call_async(Trigger.Request())


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = RetrieveNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.stop()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
