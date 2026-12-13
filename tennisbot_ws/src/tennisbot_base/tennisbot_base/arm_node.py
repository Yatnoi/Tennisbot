"""The ball chamber arm (SG90 servo).

Services:   /arm/open, /arm/close (std_srvs/Trigger)
Publishes:  /arm/closed (std_msgs/Bool, latched)
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from .servo import Servo


class ArmNode(Node):
    def __init__(self):
        super().__init__('arm_node')
        defaults = dict(
            gpio=11,                 # BCM number; physical pin 23
            open_pulse_us=1000,      # tune both on the real arm
            closed_pulse_us=2000,
            hold_closed=True,        # keep driving the servo while closed
            travel_s=0.5,
        )
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.p = {name: self.get_parameter(name).value for name in defaults}
        self.servo = Servo(self.p['gpio'])
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(Bool, '/arm/closed', latched)
        self.create_service(Trigger, '/arm/open', lambda req, res: self.set_closed(False, res))
        self.create_service(Trigger, '/arm/close', lambda req, res: self.set_closed(True, res))
        self.set_closed(False)

    def set_closed(self, closed, response=None):
        if closed:
            self.servo.move(self.p['closed_pulse_us'], hold=self.p['hold_closed'],
                            travel_s=self.p['travel_s'])
        else:
            self.servo.move(self.p['open_pulse_us'], hold=False, travel_s=self.p['travel_s'])
        self.state_pub.publish(Bool(data=closed))
        if response is not None:
            response.success = True
            response.message = 'closed' if closed else 'open'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ArmNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.servo.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
