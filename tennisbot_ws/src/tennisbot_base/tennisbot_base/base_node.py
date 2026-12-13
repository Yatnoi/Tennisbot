"""The robot base: /cmd_vel in, wheel odometry out. Sole owner of the motor I2C bus.

On start it configures, calibrates and arms the motors by itself. If a motor
faults or the bus drops out, it brings the motors back up by itself.

Subscribes:  /cmd_vel (geometry_msgs/Twist)
Publishes:   /odom, /joint_states, /base/status, TF odom -> base_link
Services:    /base/estop  stop and stay stopped
             /base/enable resume after an estop
"""
from dataclasses import asdict
import math
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from .drive import DriveConfig, DualDrive
from .kinematics import body, integrate, wheels
from .v4 import COUNTS_PER_REV, fault_text, I2CBus, MotorError, State

RAD_S_TO_RPM = 60 / (2 * math.pi)
RETRY_S = 2.0           # pause between bring-up attempts
MAX_IO_ERRORS = 5       # consecutive failed ticks before a new bring-up
JOINTS = ['left_wheel_joint', 'right_wheel_joint']


class BaseNode(Node):
    def __init__(self):
        super().__init__('base_node')
        defaults = dict(asdict(DriveConfig()), i2c_bus=1, wheel_radius_m=0.040,
                        wheel_track_m=0.135, rate_hz=30.0, cmd_timeout_s=0.5,
                        publish_tf=True, odom_frame='odom', base_frame='base_link')
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        p = {name: self.get_parameter(name).value for name in defaults}
        self.p = p
        self.radius, self.track = p['wheel_radius_m'], p['wheel_track_m']

        self.bus = I2CBus(p['i2c_bus'])
        self.drive = DualDrive(self.bus, DriveConfig.from_dict(p), log=self.get_logger().info)
        self.max_wheel_rad_s = self.drive.config.max_rpm / RAD_S_TO_RPM

        self.ready = False          # motors armed and accepting commands
        self.estopped = False
        self.next_attempt = 0.0
        self.io_errors = 0
        self.cmd = (0.0, 0.0)
        self.cmd_time = -math.inf
        self.pose = (0.0, 0.0, 0.0)
        self.wheel_angle = [0.0, 0.0]
        self.last_counts = None
        self.telemetry = None

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.status_pub = self.create_publisher(DiagnosticArray, '/base/status', 10)
        self.tf = TransformBroadcaster(self) if p['publish_tf'] else None
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 10)
        self.create_service(Trigger, '/base/estop', self.on_estop)
        self.create_service(Trigger, '/base/enable', self.on_enable)
        self.create_timer(1 / p['rate_hz'], self.tick)
        self.create_timer(0.5, self.publish_status)

    # ---- inputs ----

    def on_cmd_vel(self, msg):
        if math.isfinite(msg.linear.x) and math.isfinite(msg.angular.z):
            self.cmd = (msg.linear.x, msg.angular.z)
            self.cmd_time = time.monotonic()

    def on_estop(self, request, response):
        self.estopped = True
        self.ready = False
        try:
            self.drive.stop()
            response.success = True
            response.message = 'Stopped. Call /base/enable to resume.'
        except OSError as exc:
            response.message = f'STOP could not be sent: {exc}'
        self.get_logger().warn(response.message)
        return response

    def on_enable(self, request, response):
        self.estopped = False
        self.next_attempt = 0.0
        response.success = True
        response.message = 'Bringing motors up.'
        return response

    # ---- control loop ----

    def tick(self):
        try:
            self.telemetry = self.drive.read()
            self.update_odometry(self.telemetry)
            if self.estopped:
                return
            if not self.ready:
                self.try_bring_up()
                return
            if any(t.state not in (State.ARMED, State.RUNNING) for t in self.telemetry):
                self.get_logger().error(
                    'Motor dropped out: ' + ' | '.join(str(t) for t in self.telemetry))
                self.lost()
                return
            fresh = time.monotonic() - self.cmd_time <= self.p['cmd_timeout_s']
            v, w = self.cmd if fresh else (0.0, 0.0)
            left, right = wheels(v, w, self.radius, self.track, self.max_wheel_rad_s)
            self.drive.command(left * RAD_S_TO_RPM, right * RAD_S_TO_RPM)
            self.io_errors = 0
        except (OSError, MotorError) as exc:
            self.io_errors += 1
            if self.io_errors >= MAX_IO_ERRORS and self.ready:
                self.get_logger().error(f'Lost contact with motors: {exc}')
                self.lost()
            elif not self.ready:
                self.get_logger().warn(f'No answer from motors: {exc}',
                                       throttle_duration_sec=10.0)

    def lost(self):
        """Stop what can be stopped and schedule a fresh bring-up."""
        self.ready = False
        self.next_attempt = time.monotonic() + RETRY_S
        try:
            self.drive.stop()
        except OSError:
            pass

    def try_bring_up(self):
        if time.monotonic() < self.next_attempt:
            return
        try:
            self.drive.bring_up()   # blocks about 5 s when calibration is needed
            self.ready = True
            self.io_errors = 0
            self.cmd_time = -math.inf
            self.get_logger().info('Motors armed.')
        except (OSError, MotorError) as exc:
            self.next_attempt = time.monotonic() + RETRY_S
            self.get_logger().error(f'Motor bring-up failed, will retry: {exc}',
                                    throttle_duration_sec=10.0)

    # ---- outputs ----

    def update_odometry(self, telemetry):
        counts = [t.counts * sign for t, sign in zip(telemetry, self.drive.signs)]
        if self.last_counts is None:
            self.last_counts = counts
        delta = [((c - last + 2**31) % 2**32 - 2**31) * 2 * math.pi / COUNTS_PER_REV
                 for c, last in zip(counts, self.last_counts)]
        self.last_counts = counts
        if max(abs(d) for d in delta) > 4 * math.pi:
            delta = [0.0, 0.0]      # a controller reset its counter; skip this step
        self.wheel_angle = [a + d for a, d in zip(self.wheel_angle, delta)]
        self.pose = integrate(*self.pose, *body(*delta, self.radius, self.track))

        rates = [t.rpm * sign / RAD_S_TO_RPM for t, sign in zip(telemetry, self.drive.signs)]
        v, w = body(*rates, self.radius, self.track)
        x, y, yaw = self.pose
        stamp = self.get_clock().now().to_msg()

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.p['odom_frame']
        odom.child_frame_id = self.p['base_frame']
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation.z = math.sin(yaw / 2)
        odom.pose.pose.orientation.w = math.cos(yaw / 2)
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        self.odom_pub.publish(odom)

        joints = JointState()
        joints.header.stamp = stamp
        joints.name = JOINTS
        joints.position = self.wheel_angle
        joints.velocity = rates
        self.joint_pub.publish(joints)

        if self.tf is not None:
            transform = TransformStamped()
            transform.header = odom.header
            transform.child_frame_id = odom.child_frame_id
            transform.transform.translation.x = x
            transform.transform.translation.y = y
            transform.transform.rotation = odom.pose.pose.orientation
            self.tf.sendTransform(transform)

    def publish_status(self):
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        mode = 'estopped' if self.estopped else 'armed' if self.ready else 'bringing up'
        for name, t in zip(('left', 'right'), self.telemetry or (None, None)):
            status = DiagnosticStatus(name=f'base/{name}_motor', message=mode)
            if t is None:
                status.level = DiagnosticStatus.STALE
                status.message = 'no telemetry'
            else:
                status.level = (DiagnosticStatus.ERROR if t.faults
                                else DiagnosticStatus.OK if self.ready
                                else DiagnosticStatus.WARN)
                values = dict(state=t.state.name, faults=fault_text(t.faults), rpm=t.rpm,
                              target_rpm=t.target_rpm, vq_v=t.vq_v)
                status.values = [KeyValue(key=k, value=str(v)) for k, v in values.items()]
            msg.status.append(status)
        self.status_pub.publish(msg)

    def close(self):
        try:
            self.drive.stop()
        except OSError as exc:
            self.get_logger().error(f'STOP on shutdown failed: {exc}')
        self.bus.close()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = BaseNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
