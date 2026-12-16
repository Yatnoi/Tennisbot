"""Stand-in for arm_node in simulation: same services, moves the simulated arm.

Services:   /arm/open, /arm/close (std_srvs/Trigger)
Publishes:  /arm/closed (std_msgs/Bool, latched), /arm/cmd (std_msgs/Float64, to Gazebo)
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Float64
from std_srvs.srv import Trigger


class SimArmNode(Node):
    def __init__(self):
        super().__init__('arm_node')
        # Arm angle in radians: 0 hangs straight down (closed); positive swings it up.
        # 90 deg up from closed: the SG90's travel between 1110 us (closed) and 610 us (open).
        self.open_rad = self.declare_parameter('open_rad', 1.571).value
        self.closed_rad = self.declare_parameter('closed_rad', 0.0).value
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(Bool, '/arm/closed', latched)
        self.cmd_pub = self.create_publisher(Float64, '/arm/cmd', 10)
        self.create_service(Trigger, '/arm/open', lambda req, res: self.set_closed(False, res))
        self.create_service(Trigger, '/arm/close', lambda req, res: self.set_closed(True, res))
        self.closed = False
        # Gazebo may start after this node: keep sending the target.
        self.create_timer(.5, self.send)
        self.set_closed(False)

    def send(self):
        self.cmd_pub.publish(Float64(data=self.closed_rad if self.closed else self.open_rad))

    def set_closed(self, closed, response=None):
        self.closed = closed
        self.send()
        self.state_pub.publish(Bool(data=closed))
        if response is not None:
            response.success = True
            response.message = 'closed' if closed else 'open'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SimArmNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
