"""The robot base: /cmd_vel in, wheel odometry out. Sole owner of the motor I2C bus.

On start it configures, calibrates and arms the motors by itself. If a motor
faults or the bus drops out, it brings the motors back up by itself.

Heading comes from the MPU6500 gyro when it is available (wheels give the
distance). While driving straight (angular.z = 0) the base holds the heading
it started with, so the robot does not curve.

Subscribes:  /cmd_vel (geometry_msgs/Twist)
Publishes:   /odom, /imu/data, /joint_states, /base/status, TF odom -> base_link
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
from sensor_msgs.msg import Imu, JointState
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from .drive import DriveConfig, DualDrive
from .imu import Gyro
from .kinematics import body, integrate, wheels
from .params import declare_all
from .v4 import COUNTS_PER_REV, fault_text, I2CBus, MotorError, State

RAD_S_TO_RPM = 60 / (2 * math.pi)
RETRY_S = 2.0           # pause between bring-up attempts
MAX_IO_ERRORS = 5       # consecutive failed ticks before a new bring-up
MAX_BRING_UP_TRIES = 3  # then stop and wait for /base/enable
JOINTS = ['left_wheel_joint', 'right_wheel_joint']


class BaseNode(Node):
    def __init__(self):
        super().__init__('base_node')
        defaults = dict(asdict(DriveConfig()), i2c_bus=1, wheel_radius_m=0.040,
                        wheel_track_m=0.135, rate_hz=30.0, cmd_timeout_s=0.5,
                        publish_tf=True, odom_frame='odom', base_frame='base_link',
                        use_imu=True, imu_address=0x68, imu_yaw_sign=1,
                        heading_hold=True, heading_gain=3.0, heading_damping=0.2,
                        heading_max_rad_s=0.6)
        p = declare_all(self, defaults)
        self.p = p
        self.radius, self.track = p['wheel_radius_m'], p['wheel_track_m']

        self.bus = I2CBus(p['i2c_bus'])
        self.drive = DualDrive(self.bus, DriveConfig.from_dict(p), log=self.get_logger().info)
        self.max_wheel_rad_s = self.drive.config.max_rpm / RAD_S_TO_RPM
        self.gyro = self.start_gyro() if p['use_imu'] else None
        self.last_rate = None       # previous gyro reading, rad/s
        self.last_tick = None
        self.hold_yaw = None        # heading to keep while driving straight
        self.gyro_errors = 0
        self.sign_mismatch = 0

        self.ready = False          # motors armed and accepting commands
        self.estopped = False
        self.next_attempt = 0.0
        self.failed_tries = 0
        self.io_errors = 0
        self.cmd = (0.0, 0.0)
        self.cmd_time = -math.inf
        self.pose = (0.0, 0.0, 0.0)
        self.wheel_angle = [0.0, 0.0]
        self.last_counts = None
        self.telemetry = None

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data', 10)
        self.status_pub = self.create_publisher(DiagnosticArray, '/base/status', 10)
        self.tf = TransformBroadcaster(self) if p['publish_tf'] else None
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 10)
        self.create_service(Trigger, '/base/estop', self.on_estop)
        self.create_service(Trigger, '/base/enable', self.on_enable)
        self.create_timer(1 / p['rate_hz'], self.tick)
        self.create_timer(0.5, self.publish_status)

    def start_gyro(self):
        log = self.get_logger()
        try:
            gyro = Gyro(self.bus, self.p['imu_address'], self.p['imu_yaw_sign'])
            bias, spread = gyro.calibrate(1.0)
        except OSError as exc:
            log.error(f'IMU not available, using wheels for heading: {exc}')
            return None
        log.info(f'Gyro zero offset {math.degrees(bias):+.2f} deg/s '
                 f'(noise {math.degrees(spread):.2f} deg/s)')
        if math.degrees(spread) > 3.0:
            log.warn('Gyro was not still during start-up; heading may drift until it settles')
        return gyro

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
        self.failed_tries = 0
        response.success = True
        response.message = 'Bringing motors up.'
        return response

    # ---- control loop ----

    def tick(self):
        try:
            self.telemetry = self.drive.read()
            yaw_change = self.read_gyro(self.telemetry)
            self.update_odometry(self.telemetry, yaw_change)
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
            w = self.hold_heading(v, w)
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

    def read_gyro(self, telemetry):
        """Return the yaw change since the last tick from the gyro, or None to use the wheels."""
        now = time.monotonic()
        dt = 0.0 if self.last_tick is None else now - self.last_tick
        self.last_tick = now
        if self.gyro is None:
            return None
        try:
            raw = self.gyro.raw_rate()
            self.gyro_errors = 0
        except OSError as exc:
            # A failing I2C read can block for ~0.3 s, long enough to trip the motors'
            # 200 ms watchdog. Give up on a gyro that keeps failing rather than lose the motors.
            self.last_rate = None
            self.gyro_errors += 1
            if self.gyro_errors >= 3:
                self.get_logger().error(
                    f'Gyro failed {self.gyro_errors} reads in a row ({exc}); using wheels for '
                    'heading until restart. Check the IMU wiring.')
                self.gyro = None
            return None
        still = (all(abs(t.rpm) < 0.5 for t in telemetry)
                 and time.monotonic() - self.cmd_time > self.p['cmd_timeout_s'])
        if still:
            self.gyro.track_bias(raw)
        rate = raw - self.gyro.bias
        previous, self.last_rate = self.last_rate, rate
        if previous is None or dt > 0.2:
            return None
        return 0.5 * (rate + previous) * dt      # trapezoid

    def hold_heading(self, v, w):
        """While driving straight, steer back to the heading the straight run started at.

        PD control: P pulls toward the held heading, D (from the gyro rate, so no
        noisy differentiation) resists turning and damps the weave.
        """
        if not (self.p['heading_hold'] and self.gyro is not None
                and abs(w) < 1e-3 and abs(v) > 1e-3):
            self.hold_yaw = None
            return w
        yaw = self.pose[2]
        if self.hold_yaw is None:
            self.hold_yaw = yaw
        error = math.atan2(math.sin(self.hold_yaw - yaw), math.cos(self.hold_yaw - yaw))
        rate = self.last_rate or 0.0
        correction = self.p['heading_gain'] * error - self.p['heading_damping'] * rate
        limit = self.p['heading_max_rad_s']
        return max(-limit, min(limit, correction))

    def check_imu_sign(self, wheel_rate):
        """Warn once if the gyro and the wheels disagree about which way the robot turns."""
        if self.gyro is None or self.last_rate is None or abs(wheel_rate) < 0.5:
            return
        if self.last_rate * wheel_rate < 0:
            self.sign_mismatch += 1
        else:
            self.sign_mismatch = max(0, self.sign_mismatch - 1)
        if self.sign_mismatch == 15:
            self.get_logger().error(
                'Gyro and wheels disagree on turn direction: flip imu_yaw_sign in base.yaml '
                '(or the IMU is not mounted flat)')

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
            self.failed_tries = 0
            self.cmd_time = -math.inf
            self.get_logger().info('Motors armed.')
        except (OSError, MotorError) as exc:
            self.failed_tries += 1
            self.next_attempt = time.monotonic() + RETRY_S
            if self.failed_tries < MAX_BRING_UP_TRIES:
                self.get_logger().error(f'Motor bring-up failed, will retry: {exc}')
                return
            # Each retry can run a calibration sweep; do not keep shaking the robot.
            self.estopped = True
            try:
                self.drive.stop()
            except OSError:
                pass
            self.get_logger().error(
                f'Motor bring-up failed {self.failed_tries} times, giving up: {exc}\n'
                'Lift the wheels off the ground, then call /base/enable '
                '(ros2 service call /base/enable std_srvs/srv/Trigger).')

    # ---- outputs ----

    def update_odometry(self, telemetry, yaw_change=None):
        counts = [t.counts * sign for t, sign in zip(telemetry, self.drive.signs)]
        if self.last_counts is None:
            self.last_counts = counts
        delta = [((c - last + 2**31) % 2**32 - 2**31) * 2 * math.pi / COUNTS_PER_REV
                 for c, last in zip(counts, self.last_counts)]
        self.last_counts = counts
        if max(abs(d) for d in delta) > 4 * math.pi:
            delta = [0.0, 0.0]      # a controller reset its counter; skip this step
        self.wheel_angle = [a + d for a, d in zip(self.wheel_angle, delta)]
        distance, wheel_yaw_change = body(*delta, self.radius, self.track)
        if yaw_change is None:
            yaw_change = wheel_yaw_change
        self.pose = integrate(*self.pose, distance, yaw_change)

        rates = [t.rpm * sign / RAD_S_TO_RPM for t, sign in zip(telemetry, self.drive.signs)]
        v, w = body(*rates, self.radius, self.track)
        self.check_imu_sign(w)
        if self.gyro is not None and self.last_rate is not None:
            w = self.last_rate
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

        if self.gyro is not None and self.last_rate is not None:
            imu = Imu()
            imu.header.stamp = stamp
            imu.header.frame_id = self.p['base_frame']
            imu.orientation_covariance[0] = -1.0    # no orientation estimate here
            imu.angular_velocity.z = self.last_rate
            self.imu_pub.publish(imu)

        joints = JointState()
        joints.header.stamp = stamp
        joints.name = JOINTS
        joints.position = self.wheel_angle
        joints.velocity = rates
        joints.effort = [t.vq_v * sign for t, sign in zip(telemetry, self.drive.signs)]  # volts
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
