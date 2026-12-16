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

from .params import declare_all
from .servo import Servo


class ArmNode(Node):
    def __init__(self):
        super().__init__('arm_node')
        defaults = dict(
            gpio=18,                 # BCM number; physical pin 12
            open_pulse_us=610,       # arm 45 deg up (tuned 2026-12-15)
            closed_pulse_us=1110,    # arm at the bottom; longer pulses push it into a stall
            hold_closed=False,       # True jitters on software PWM
            closed_hold_s=0.0,       # keep pushing closed this long, then let go (jitters on software PWM)
            travel_s=0.3,
        )
        self.p = declare_all(self, defaults)
        self.servo = Servo(self.p['gpio'])
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(Bool, '/arm/closed', latched)
        self.create_service(Trigger, '/arm/open', lambda req, res: self.set_closed(False, res))
        self.create_service(Trigger, '/arm/close', lambda req, res: self.set_closed(True, res))
        self.release_timer = None
        self.set_closed(False)

    def set_closed(self, closed, response=None):
        if self.release_timer is not None:
            self.release_timer.cancel()
            self.release_timer = None
        if closed:
            hold = self.p['hold_closed'] or self.p['closed_hold_s'] > 0
            self.servo.move(self.p['closed_pulse_us'], hold=hold, travel_s=self.p['travel_s'])
            if not self.p['hold_closed'] and self.p['closed_hold_s'] > 0:
                # Hold long enough that a ball pushing on the arm cannot lift it while it
                # settles, then stop the pulses (software PWM makes a held servo jitter).
                self.release_timer = self.create_timer(self.p['closed_hold_s'], self.release)
        else:
            self.servo.move(self.p['open_pulse_us'], hold=False, travel_s=self.p['travel_s'])
        self.state_pub.publish(Bool(data=closed))
        if response is not None:
            response.success = True
            response.message = 'closed' if closed else 'open'
        return response

    def release(self):
        self.release_timer.cancel()
        self.release_timer = None
        self.servo.release()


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
