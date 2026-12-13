"""Run the real node against the fake controllers: cmd_vel in, odometry out."""
import math
import time
from unittest.mock import patch

from fake_firmware import FakeBus
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import pytest
import rclpy
from std_srvs.srv import Trigger
from tennisbot_base import base_node
from tennisbot_base.v4 import Fault, State


@pytest.fixture
def robot():
    bus = FakeBus()
    bus.close = lambda: None
    rclpy.init()
    with patch.object(base_node, 'I2CBus', lambda number: bus), \
            patch('tennisbot_base.drive.time.sleep'):
        node = base_node.BaseNode()
        helper = rclpy.create_node('helper')
        yield node, helper, bus
        node.close()
    node.destroy_node()
    helper.destroy_node()
    rclpy.shutdown()


def spin(node, helper, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.01)
        rclpy.spin_once(helper, timeout_sec=0.01)


def test_drives_and_reports_odometry(robot):
    node, helper, bus = robot
    left, right = bus.nodes[0x10], bus.nodes[0x11]
    odom = []
    helper.create_subscription(Odometry, '/odom', odom.append, 10)
    pub = helper.create_publisher(Twist, '/cmd_vel', 10)

    spin(node, helper, 0.3)
    assert left.state == right.state == State.ARMED

    command = Twist()
    command.linear.x = 0.2
    pub.publish(command)
    spin(node, helper, 0.3)
    expected_rpm = 0.2 / 0.040 * 60 / (2 * math.pi)
    assert left.target == pytest.approx(expected_rpm, abs=0.1)
    assert right.target == pytest.approx(-expected_rpm, abs=0.1)    # right motor is mirrored

    # One wheel turn forward on both sides = one circumference of travel.
    left.counts += 4096
    right.counts -= 4096
    spin(node, helper, 0.2)
    assert odom[-1].pose.pose.position.x == pytest.approx(2 * math.pi * 0.040, abs=1e-3)
    assert odom[-1].pose.pose.position.y == pytest.approx(0, abs=1e-6)

    # No more commands: coast after the timeout.
    spin(node, helper, 0.8)
    assert left.target == right.target == 0


def test_heading_hold_steers_back(robot):
    node, helper, bus = robot
    left, right = bus.nodes[0x10], bus.nodes[0x11]
    pub = helper.create_publisher(Twist, '/cmd_vel', 10)
    command = Twist()
    command.linear.x = 0.2

    def drive(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            pub.publish(command)
            spin(node, helper, 0.05)

    drive(0.3)
    assert abs(left.target) == pytest.approx(abs(right.target), abs=0.1)
    bus.gyro.rate_dps = 30.0            # the robot starts drifting left
    drive(0.5)
    bus.gyro.rate_dps = 0.0
    drive(0.2)
    assert node.pose[2] > 0.1           # the gyro heading saw the drift
    assert left.target > abs(right.target) + 1    # left wheel faster = steering right


def test_heading_damping_resists_turning(robot):
    node, helper, bus = robot
    node.pose = (0.0, 0.0, 0.0)
    node.hold_yaw = 0.0                 # on the held heading ...
    node.last_rate = 0.5                # ... but turning left at 0.5 rad/s
    assert node.hold_heading(0.2, 0.0) == pytest.approx(-0.2 * 0.5)


def test_whole_numbers_accepted_for_decimal_settings():
    rclpy.init()
    try:
        node = rclpy.create_node('params_test', parameter_overrides=[
            rclpy.parameter.Parameter('heading_gain', value=3)])
        from tennisbot_base.params import declare_all
        values = declare_all(node, {'heading_gain': 1.5, 'max_rpm': 200})
        assert values == {'heading_gain': 3.0, 'max_rpm': 200}
        assert isinstance(values['heading_gain'], float)
        node.destroy_node()
    finally:
        rclpy.shutdown()


def test_gives_up_after_repeated_failed_bring_up(robot):
    node, helper, bus = robot
    spin(node, helper, 0.3)
    bus.nodes[0x10].latch(Fault.INIT)       # a fault bring-up can never clear
    with patch.object(base_node, 'RETRY_S', 0.05):
        spin(node, helper, 1.0)
    assert node.estopped and node.failed_tries == base_node.MAX_BRING_UP_TRIES
    tries = node.failed_tries
    spin(node, helper, 0.3)
    assert node.failed_tries == tries       # stopped trying


def test_recovers_from_fault_and_estop(robot):
    node, helper, bus = robot
    spin(node, helper, 0.3)
    bus.nodes[0x10].latch(Fault.WATCHDOG)
    spin(node, helper, base_node.RETRY_S + 0.5)
    assert all(n.state == State.ARMED for n in bus.nodes.values())

    estop = helper.create_client(Trigger, '/base/estop')
    estop.call_async(Trigger.Request())
    spin(node, helper, 0.5)
    assert all(n.state == State.READY for n in bus.nodes.values())

    helper.create_client(Trigger, '/base/enable').call_async(Trigger.Request())
    spin(node, helper, 0.5)
    assert all(n.state == State.ARMED for n in bus.nodes.values())
