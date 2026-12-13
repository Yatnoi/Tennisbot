"""Wheel-only odometry from cumulative joint positions, not commands."""
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from tf2_ros import TransformBroadcaster
from .common import parameters, geometry, stamp_ns
from .kinematics import body, integrate

JOINTS = ('left_wheel_joint', 'right_wheel_joint')


class OdometryNode(Node):
    def __init__(self):
        super().__init__('odometry_node')
        p = parameters(self, dict(wheel_radius_m=0.040, wheel_track_m=0.135,
                                   feedback_timeout_s=0.25,
                                   max_wheel_rpm=550.0, publish_tf=True,
                                   odom_frame='odom', base_frame='base_link',
                                   odom_topic='/odom'))
        self.radius, self.track = geometry(p)
        if (not 0.08 <= p['feedback_timeout_s'] <= 0.5
                or not 0 < p['max_wheel_rpm'] <= 550
                or not p['odom_frame'] or not p['base_frame']
                or p['odom_frame'] == p['base_frame']):
            raise ValueError('Invalid odometry parameters')
        self.p = p
        self.pose = (0., 0., 0.)
        self.travel = 0.
        self.rotation = 0.
        self.prev = None
        self.prev_stamp = None
        self.last_rx = None
        self.fault = ''
        self.pub = self.create_publisher(Odometry, p['odom_topic'], 10)
        self.diag = self.create_publisher(DiagnosticArray, '/odom/status', 10)
        self.tf = TransformBroadcaster(self) if p['publish_tf'] else None
        self.sub = self.create_subscription(JointState, '/wheel_states', self.feedback, 10)
        self.motor_diag = self.create_subscription(DiagnosticArray, '/motor/status', self.motor_status, 10)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.1, self.monitor, clock=self.steady)

    def invalidate(self, reason):
        if not self.fault:
            self.fault = reason
            self.get_logger().error(reason + '; odometry invalid. Restart while stopped after investigation.')

    def motor_status(self, msg):
        if any(s.name in ('motor/left', 'motor/right') and s.level >= DiagnosticStatus.ERROR
               for s in msg.status):
            self.invalidate('Motor diagnostics report error or stale data')

    def monitor(self):
        if self.last_rx is not None and time.monotonic() - self.last_rx > self.p['feedback_timeout_s']:
            self.invalidate('Wheel feedback timeout')
        d = DiagnosticStatus(name='wheel_odometry', hardware_id='wheel_encoders')
        d.level = (DiagnosticStatus.ERROR if self.fault else
                   DiagnosticStatus.WARN if self.prev is None else DiagnosticStatus.OK)
        d.message = self.fault or ('Waiting for feedback' if self.prev is None else 'Wheel odometry valid')
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.status = [d]
        self.diag.publish(msg)

    def feedback(self, msg):
        if self.fault:
            return
        t = stamp_ns(msg.header)
        age = (self.get_clock().now().nanoseconds - t) / 1e9
        try:
            if any(msg.name.count(j) != 1 for j in JOINTS):
                raise ValueError('Missing or duplicate wheel names')
            idx = [msg.name.index(j) for j in JOINTS]
            pos = tuple(msg.position[i] for i in idx)
            vel = tuple(msg.velocity[i] for i in idx)
            if not all(math.isfinite(x) for x in (*pos, *vel)):
                raise ValueError('Nonfinite feedback')
            if t <= 0 or not -0.05 <= age <= self.p['feedback_timeout_s']:
                raise ValueError('Invalid or stale wheel timestamp')
            max_rate = self.p['max_wheel_rpm'] * 2 * math.pi / 60
            if max(abs(v) for v in vel) > max_rate:
                raise ValueError('Wheel speed outside odometry plausibility limit')
            if self.prev is not None:
                dt = (t - self.prev_stamp) / 1e9
                if dt == 0:
                    return
                if not 0 < dt <= self.p['feedback_timeout_s']:
                    raise ValueError('Feedback stamp discontinuity')
                if time.monotonic() - self.last_rx > self.p['feedback_timeout_s']:
                    raise ValueError('Feedback arrival discontinuity')
                dl, dr = (pos[i] - self.prev[i] for i in range(2))
                if max(abs(dl), abs(dr)) > max_rate * dt + 0.10:
                    raise ValueError('Encoder position discontinuity')
                ds, dyaw = body(dl, dr, self.radius, self.track)
                self.pose = integrate(*self.pose, ds, dyaw)
                self.travel += abs(ds)
                self.rotation += abs(dyaw)
            self.prev, self.prev_stamp = pos, t
            self.last_rx = time.monotonic()
        except (ValueError, IndexError) as exc:
            self.invalidate(str(exc))
            return
        v, w = body(*vel, self.radius, self.track)
        self.publish(msg.header.stamp, v, w)

    def publish(self, stamp, v, w):
        x, y, yaw = self.pose
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = self.p['odom_frame']
        msg.child_frame_id = self.p['base_frame']
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        msg.twist.twist.linear.x = v
        msg.twist.twist.angular.z = w
        # Provisional heuristic covariance, NOT a calibrated noise model.
        xy_var = (0.02 + 0.05 * self.travel)**2
        yaw_var = (0.05 + 0.05 * self.travel + 0.05 * self.rotation)**2
        for i, val in enumerate((xy_var, xy_var, 1e6, 1e6, 1e6, yaw_var)):
            msg.pose.covariance[i * 7] = val
        for i, val in enumerate((0.01, 0.04, 1e6, 1e6, 1e6, 0.04)):
            msg.twist.covariance[i * 7] = val
        self.pub.publish(msg)
        if self.tf is not None:
            tf = TransformStamped()
            tf.header = msg.header
            tf.child_frame_id = msg.child_frame_id
            tf.transform.translation.x = x
            tf.transform.translation.y = y
            tf.transform.rotation = msg.pose.pose.orientation
            self.tf.sendTransform(tf)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = OdometryNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
