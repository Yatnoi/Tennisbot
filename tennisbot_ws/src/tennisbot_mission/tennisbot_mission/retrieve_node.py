"""The ball-boy loop: on the player's signal, sweep the court, return every ball, park at
the nearer net post, and wait facing the player for the next signal.

    ros2 run tennisbot_mission fetch all --player 12.0 5.0    # the easy way: see fetch.py

    ros2 service call /mission/start std_srvs/srv/Trigger    # the signal: collect them all
    ros2 service call /fetch/start std_srvs/srv/Trigger      # the same, but just the nearest
    ros2 service call /retrieve/start std_srvs/srv/Trigger   # collect a ball, keep it
    ros2 service call /deliver/start std_srvs/srv/Trigger    # push the held ball to the player
    ros2 service call /fetch/cancel std_srvs/srv/Trigger     # stop whatever is running

Needs base_node, arm_node, the camera and the vision node running (or the simulation).
Subscribes:  /odom, /vision/balls_2d,
             /player/point (geometry_msgs/PointStamped, odom frame; latched): where the
             player is. Typed in for now; later the start cue publishes it.
Publishes:   /cmd_vel, /mission/state, /retrieve/state, /deliver/state (std_msgs/String)
Calls:       /arm/open, /arm/close
"""
from collections import deque
from dataclasses import asdict
import math

from geometry_msgs.msg import PointStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tennisbot_base.params import declare_all
from vision_msgs.msg import Detection2DArray

from . import delivery, mission, retrieval
from .delivery import Deliverer, DeliverySettings
from .mission import Mission, MissionSettings
from .retrieval import Retriever, Settings

# Delivery settings that are the same as retrieval's, so they are set only once.
SHARED = ('mouth_x_m', 'turn_max_rad_s', 'turn_min_rad_s', 'turn_gain', 'align_tolerance_deg',
          'decel_m_s2')


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def declare_group(node, prefix, defaults):
    values = declare_all(node, {f'{prefix}.{k}': v for k, v in defaults.items()})
    return {k.split('.', 1)[1]: v for k, v in values.items()}


class RetrieveNode(Node):
    def __init__(self):
        super().__init__('retrieve_node')
        p = declare_all(self, dict(asdict(Settings()), rate_hz=20., dry_run=False))
        self.dry_run = p.pop('dry_run')
        rate_hz = p.pop('rate_hz')
        d = declare_group(self, 'deliver', {k: v for k, v in asdict(DeliverySettings()).items()
                                            if k not in SHARED})
        m = declare_group(self, 'mission', asdict(MissionSettings()))

        self.retriever = Retriever(Settings(**p))
        self.deliverer = Deliverer(DeliverySettings(**d, **{k: p[k] for k in SHARED}))
        self.mission = Mission(MissionSettings(**m), self.retriever, self.deliverer)
        self.max_balls = m['max_balls']
        self.player = None              # (x, y) in the odom frame
        self.poses = deque(maxlen=60)   # (time, (x, y, yaw)): about 2 s of odometry
        self.reported = {}

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.state_pub = {name: self.create_publisher(String, f'/{name}/state', 10)
                          for name in ('mission', 'retrieve', 'deliver')}
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Detection2DArray, '/vision/balls_2d', self.on_balls,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(PointStamped, '/player/point', self.on_player, latched)
        self.arm = {name: self.create_client(Trigger, f'/arm/{name}')
                    for name in ('open', 'close')}
        self.create_service(Trigger, '/mission/start', self.on_mission)
        self.create_service(Trigger, '/fetch/start', self.on_fetch)
        self.create_service(Trigger, '/retrieve/start', self.on_retrieve)
        self.create_service(Trigger, '/deliver/start', self.on_deliver)
        self.create_service(Trigger, '/retrieve/cancel', self.on_cancel)
        self.create_service(Trigger, '/fetch/cancel', self.on_cancel)
        self.create_timer(1 / rate_hz, self.tick)
        if self.dry_run:
            self.get_logger().warn('Dry run: deciding and logging, not driving or moving the arm')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ---- inputs -------------------------------------------------------------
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
        if self.mission.state in mission.ACTIVE:
            self.mission.on_balls(self.now(), pose, balls)
        else:
            self.retriever.on_balls(self.now(), pose, balls)

    def on_player(self, msg):
        if msg.header.frame_id not in ('', 'odom'):
            self.get_logger().warn(f'/player/point is in "{msg.header.frame_id}", '
                                   'expected odom: using it as odom anyway')
        self.player = (msg.point.x, msg.point.y)
        self.get_logger().info(f'player at odom ({self.player[0]:.2f}, {self.player[1]:.2f})')

    # ---- services -----------------------------------------------------------
    def problem(self, need_player):
        if not self.poses:
            return 'No /odom yet: is base_node (or the simulation) running?'
        if need_player and self.player is None:
            return 'No player position yet: use "fetch --player X Y"'
        return None

    def refuse(self, response, why):
        response.success, response.message = False, why
        return response

    def stop_all(self):
        now = self.now()
        self.mission.cancel(now)
        self.retriever.cancel(now)
        self.deliverer.cancel(now)

    def on_mission(self, request, response):
        return self.begin_mission(response, self.max_balls, 'Collecting all the balls')

    def on_fetch(self, request, response):
        return self.begin_mission(response, 1, 'Fetching the nearest ball')

    def begin_mission(self, response, max_balls, message):
        why = self.problem(need_player=True)
        if why:
            return self.refuse(response, why)
        self.stop_all()
        self.call_arm('open')
        self.mission.start(self.now(), self.player, self.poses[-1][1], max_balls=max_balls)
        response.success, response.message = True, message
        return response

    def on_retrieve(self, request, response):
        why = self.problem(need_player=False)
        if why:
            return self.refuse(response, why)
        self.stop_all()
        self.call_arm('open')
        self.retriever.start(self.now())
        response.success, response.message = True, 'Retrieving'
        return response

    def on_deliver(self, request, response):
        why = self.problem(need_player=True)
        if why:
            return self.refuse(response, why)
        self.stop_all()
        self.call_arm('close')      # in case it is not closed already
        self.deliverer.start(self.now(), self.player)
        response.success, response.message = True, 'Delivering'
        return response

    def on_cancel(self, request, response):
        self.stop_all()
        self.stop()
        response.success, response.message = True, 'Cancelled'
        return response

    # ---- control loop -------------------------------------------------------
    def tick(self):
        parts = (('mission', self.mission, mission.ACTIVE),
                 ('retrieve', self.retriever, retrieval.ACTIVE),
                 ('deliver', self.deliverer, delivery.ACTIVE))
        was_active = any(self.reported.get(name, ('',))[0] in active
                         for name, _, active in parts)
        task = next((part for _, part, active in parts if part.state in active), None)
        if task is not None and self.poses:
            cmd = task.step(self.now(), self.poses[-1][1])
            if cmd.arm:
                self.call_arm(cmd.arm)
            self.drive(cmd.v, cmd.w)
        for name, part, _ in parts:
            if (part.state, part.reason) != self.reported.get(name):
                self.reported[name] = (part.state, part.reason)
                if part.reason:
                    self.get_logger().info(f'{name} {part.state}: {part.reason}')
                self.state_pub[name].publish(String(data=part.state))
        if was_active and not any(part.state in active for _, part, active in parts):
            self.stop()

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
