"""ROS 2 Jazzy hardware interface for the two TennisBot V4 motor nodes."""
import math
import time
import fcntl
import os

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rcl_interfaces.msg import ParameterDescriptor
from sensor_msgs.msg import JointState
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from std_srvs.srv import Trigger
from smbus2 import SMBus
from tennisbot_interfaces.msg import WheelCommand
from .motor_protocol import Motor, STATES, ACTIVE_STATES, IDLE_STATES, count_delta, command_deadline

JOINTS = ['left_wheel_joint', 'right_wheel_joint']
NAMES = ['left', 'right']


class MotorNode(Node):
    def __init__(self):
        super().__init__('motor_node')
        defaults = dict(i2c_bus=1, left_address=16, right_address=17,
                        left_sign=1, right_sign=-1, gear_ratio=1.0,
                        frequency_hz=25.0, command_timeout_s=0.30,
                        worker_deadline_s=0.15, max_motor_rpm=200.0,
                        max_configured_cap_v=1.0, allow_drive=True)
        for key, default in defaults.items():
            self.declare_parameter(key, default, ParameterDescriptor(read_only=True))
        p = {key: self.get_parameter(key).value for key in defaults}
        self.p = p
        self.signs = [p['left_sign'], p['right_sign']]
        self.ratio = p['gear_ratio']
        self.bus = None
        self.lock_fd = None
        self.motors = []
        self.protocol_verified = False
        self.armed = False
        self.host_fault = ''
        self.target = (0.0, 0.0)
        self.last_command_stamp = None
        self.command_expiry = None
        self.arm_time = 0.0
        self.arm_stamp = 0
        self.last_tick = time.monotonic()
        self.last_diag = 0.0
        self.previous_counts = None
        self.total_counts = [0, 0]
        self.previous_feedback = None
        self.last_states = None
        self.encoder_valid = [False, False]
        self.last_config = 0.0
        if (self.signs[0] not in (-1, 1) or self.signs[1] not in (-1, 1)
                or not 0 < self.ratio <= 100
                or not 20 <= p['frequency_hz'] <= 50
                or not 0.1 <= p['command_timeout_s'] <= 0.5
                or not 2 / p['frequency_hz'] <= p['worker_deadline_s'] < 0.2
                or not 0 < p['max_motor_rpm'] <= 467
                or not 0.1 <= p['max_configured_cap_v'] <= 3
                or {p['left_address'], p['right_address']} != {16, 17}):
            raise ValueError('Invalid motor parameters')
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        self.wheel_pub = self.create_publisher(JointState, '/wheel_states', 10)
        self.diag_pub = self.create_publisher(DiagnosticArray, '/motor/status', 10)
        self.create_subscription(WheelCommand, '/wheel_commands', self.command, qos)
        self.create_service(Trigger, '/motor/arm', self.arm_service)
        self.create_service(Trigger, '/motor/stop', self.stop_service)
        try:
            # This lock protects against duplicate instances of THIS node only.
            # Do not run other raw-I2C motor clients concurrently.
            lock_path = f'/tmp/tennisbot_ros_motor_i2c_{p["i2c_bus"]}.lock'
            self.lock_fd = os.open(lock_path, os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
            fcntl.flock(self.lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self.bus = SMBus(p['i2c_bus'])
            self.motors = [Motor(self.bus, p['left_address']),
                           Motor(self.bus, p['right_address'])]
            self.read_both()  # confirm both V4 before any writes
            self.protocol_verified = True
            self.stop_and_verify()
            self.read_configs()
        except Exception:
            self.close()
            self.destroy_node()
            raise
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.last_tick = time.monotonic()
        self.timer = self.create_timer(1 / p['frequency_hz'], self.tick,
                                       clock=self.steady_clock)
        self.get_logger().info('V4 connected; disarmed. No automatic calibration or arm.')

    def read_both(self):
        return [motor.status() for motor in self.motors]

    def read_configs(self):
        configs = [motor.config() for motor in self.motors]
        self.encoder_valid = [bool(c.flags & 1) for c in configs]
        self.last_config = time.monotonic()
        return configs

    def stop_all(self):
        self.armed = False
        self.target = (0.0, 0.0)
        self.last_command_stamp = None
        self.command_expiry = None
        errors = []
        if self.protocol_verified:
            for motor in self.motors:
                try:
                    motor.stop()
                except Exception as exc:
                    errors.append(f'0x{motor.address:02x}: {exc}')
        return errors

    def stop_and_verify(self):
        errors = self.stop_all()
        if errors:
            raise RuntimeError('STOP write failed: ' + '; '.join(errors))
        end = time.monotonic() + 0.12
        while time.monotonic() < end:
            states = self.read_both()
            if all(s.state in IDLE_STATES and s.target_rpm == 0 and s.vq_v == 0
                   for s in states):
                if all(not (c.flags & 4) for c in self.read_configs()):
                    return
            time.sleep(0.005)
        raise RuntimeError('Both outputs not confirmed disabled; use physical cutoff')

    def trip(self, reason):
        if not self.host_fault:
            self.host_fault = str(reason)
            errors = self.stop_all()
            self.get_logger().error(f'{reason}; STOP attempted on both. '
                                    f'{"; ".join(errors)} Use physical cutoff if needed. '
                                    'Restart node only after investigating.')
        self.previous_counts = None

    def check_healthy(self, states, allowed):
        for name, s in zip(NAMES, states):
            if s.faults or s.state not in allowed:
                raise RuntimeError(f'{name}: {STATES[s.state]}, fault={s.fault_text}')

    def arm_service(self, request, response):
        if self.armed:
            response.success = True
            response.message = 'Already armed; existing command lease unchanged.'
            return response
        if not self.p['allow_drive'] or self.host_fault:
            response.success = False
            response.message = self.host_fault or 'Drive administratively disabled by allow_drive.'
            return response
        try:
            states = self.read_both()
            configs = self.read_configs()
            if any(s.faults or s.state not in IDLE_STATES for s in states):
                raise RuntimeError('Motor fault or unexpected active state during arm')
            if not all(s.state == 3 for s in states) or not all(
                    c.ready_disabled and 0 < c.cap_mv <= self.p['max_configured_cap_v'] * 1000
                    and c.bus_mv > 0 for c in configs):
                response.success = False
                response.message = 'Motors not calibrated/disabled or cap exceeds configured ceiling'
                return response
            # No motion from ARM alone. Zero RPM packets keep V4 coast-idle.
            for motor in self.motors:
                motor.arm()
            deadline = time.monotonic() + 0.10
            while time.monotonic() < deadline:
                states = self.read_both()
                self.check_healthy(states, (3, 4))
                if all(s.state == 4 for s in states):
                    break
                time.sleep(0.005)
            else:
                raise RuntimeError('ARM not acknowledged by both nodes')
            for motor in self.motors:
                motor.rpm(0)
            self.armed = True
            self.arm_time = time.monotonic()
            self.arm_stamp = self.get_clock().now().nanoseconds
            self.last_tick = self.arm_time
            self.last_command_stamp = None
            self.command_expiry = self.arm_time + self.p['command_timeout_s']
            self.target = (0.0, 0.0)
            response.success = True
            response.message = 'Armed in coast-idle; fresh wheel commands required.'
        except Exception as exc:
            self.trip(exc)
            response.success = False
            response.message = self.host_fault
        return response

    def stop_service(self, request, response):
        try:
            self.stop_and_verify()
            response.success = True
            response.message = 'Both nodes report disabled; STOP coasts.'
        except Exception as exc:
            self.trip(exc)
            response.success = False
            response.message = str(exc)
        return response

    def command(self, msg):
        if not self.armed or self.host_fault:
            return
        values = (msg.left_rad_s, msg.right_rad_s)
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if stamp <= max(self.arm_stamp, self.last_command_stamp or 0):
            return  # Ignore replays and old DDS queue entries.
        if (msg.header.frame_id not in ('', 'base_link')
                or not all(math.isfinite(v) for v in values)):
            self.trip('Invalid wheel command')
            return
        expiry = command_deadline(stamp, self.get_clock().now().nanoseconds,
                                  time.monotonic(), self.p['command_timeout_s'],
                                  max(self.arm_stamp, self.last_command_stamp or 0))
        if expiry is None:
            return  # Existing command expires on its original deadline.
        rpm = tuple(v * self.ratio * 60 / (2 * math.pi) for v in values)
        if not all(math.isfinite(v) for v in rpm):
            self.trip('Nonfinite motor RPM')
            return
        # Scale together to preserve requested curvature.
        peak = max(abs(v) for v in rpm)
        scale = min(1.0, self.p['max_motor_rpm'] / peak) if peak else 1.0
        self.target = tuple(v * scale * sign for v, sign in zip(rpm, self.signs))
        self.last_command_stamp = stamp
        self.command_expiry = expiry

    def publish_feedback(self, states, now):
        # Do not silently bridge gaps/reset states in odometry.
        if self.host_fault:
            return
        if any(s.faults or s.state == 2 for s in states) or not all(self.encoder_valid):
            if self.previous_counts is not None:
                self.trip('Encoder feedback invalid; odometry continuity lost')
            return
        counts = [s.counts for s in states]
        if self.previous_counts is None:
            self.previous_counts = counts
            self.previous_feedback = now
            self.last_states = [s.state for s in states]
        else:
            dt = now - self.previous_feedback
            delta = [count_delta(c, prev) for c, prev in zip(counts, self.previous_counts)]
            reset_suspected = any(s.state == 0 and old != 0 for s, old in zip(states, self.last_states))
            if dt > self.p['worker_deadline_s'] or reset_suspected or any(
                    abs(d) > (550 / 60 * 4096 * dt + 128) for d in delta):
                self.trip('Wheel feedback continuity lost; reset odometry after investigation')
                return
            self.total_counts = [a + b for a, b in zip(self.total_counts, delta)]
            self.previous_counts = counts
            self.previous_feedback = now
            self.last_states = [s.state for s in states]
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINTS
        msg.position = [c * sign * 2 * math.pi / (4096 * self.ratio)
                        for c, sign in zip(self.total_counts, self.signs)]
        msg.velocity = [s.rpm * sign * 2 * math.pi / (60 * self.ratio)
                        for s, sign in zip(states, self.signs)]
        self.wheel_pub.publish(msg)

    def diagnostics(self, states=None):
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        for i, name in enumerate(NAMES):
            d = DiagnosticStatus()
            d.name = f'motor/{name}'
            d.hardware_id = f'i2c:0x{self.motors[i].address:02x}'
            if states is None:
                d.level = DiagnosticStatus.STALE
                d.message = self.host_fault or 'No telemetry'
            else:
                s = states[i]
                d.level = (DiagnosticStatus.ERROR if s.faults or self.host_fault else
                           DiagnosticStatus.WARN if s.state not in (3, 4, 5) or not self.encoder_valid[i]
                           else DiagnosticStatus.OK)
                d.message = self.host_fault or STATES[s.state]
                vals = dict(state=STATES[s.state], fault=s.fault_text, rpm=s.rpm,
                            target_rpm=s.target_rpm, vq_v=s.vq_v, raw_counts=s.counts,
                            encoder_valid=self.encoder_valid[i], host_armed=self.armed,
                            max_motor_rpm=self.p['max_motor_rpm'])
                d.values = [KeyValue(key=k, value=str(v)) for k, v in vals.items()]
            msg.status.append(d)
        self.diag_pub.publish(msg)

    def command_expired(self):
        if self.command_expiry is None or time.monotonic() >= self.command_expiry:
            return True
        if self.last_command_stamp is not None:
            age = (self.get_clock().now().nanoseconds - self.last_command_stamp) / 1e9
            return not -0.05 <= age < self.p['command_timeout_s']
        return False

    def expire_command(self):
        self.stop_and_verify()
        self.get_logger().warn('Wheel command timeout; disarmed.')

    def tick(self):
        now = time.monotonic()
        gap = now - self.last_tick
        self.last_tick = now
        states = None
        try:
            if self.armed and gap > self.p['worker_deadline_s']:
                raise RuntimeError('Motor worker deadline missed')
            if self.armed and self.command_expired():
                self.expire_command()
            states = self.read_both()
            if self.armed:
                self.check_healthy(states, ACTIVE_STATES)
                if time.monotonic() - now > self.p['worker_deadline_s']:
                    raise RuntimeError('Motor read deadline missed')
                for motor, target in zip(self.motors, self.target):
                    if self.command_expired():
                        self.expire_command()
                        break
                    motor.rpm(target)
                states = self.read_both()
                self.check_healthy(states, ACTIVE_STATES if self.armed else IDLE_STATES)
                if time.monotonic() - now > self.p['worker_deadline_s']:
                    raise RuntimeError('Motor transaction deadline missed')
            else:
                if any(s.state not in IDLE_STATES for s in states):
                    raise RuntimeError('Unexpected enabled or calibrating motor')
                if now - self.last_config > 1.0:
                    configs = self.read_configs()
                    if any(c.flags & 4 for c in configs):
                        raise RuntimeError('Gate active while disarmed')
            if any(s.faults or s.state == 6 for s in states):
                self.trip('STM32 fault: ' + ', '.join(f'{n}={s.fault_text}' for n, s in zip(NAMES, states)))
            self.publish_feedback(states, time.monotonic())
        except Exception as exc:
            self.trip(exc)
            states = None
        if now - self.last_diag >= 0.1:
            self.diagnostics(states)
            self.last_diag = now

    def close(self):
        errors = self.stop_all()
        if errors:
            self.get_logger().error('Shutdown STOP failed; use cutoff: ' + '; '.join(errors))
        if self.bus is not None:
            self.bus.close()
            self.bus = None
        if self.lock_fd is not None:
            os.close(self.lock_fd)
            self.lock_fd = None


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = MotorNode()
        rclpy.spin(node)  # one executor; serialize all bus access
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
