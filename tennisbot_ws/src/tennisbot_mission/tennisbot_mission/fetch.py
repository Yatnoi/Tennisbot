"""Manual trigger for retrieve_node, until the high-five cue takes over.

    ros2 run tennisbot_mission fetch signal --player 12.0 5.0     # the player's signal: sweep,
                                                                  # return every ball, park,
                                                                  # wait for the next signal
    ros2 run tennisbot_mission fetch all                          # the same as signal
    ros2 run tennisbot_mission fetch --player 12.0 5.0            # sweep, return the nearest
    ros2 run tennisbot_mission fetch deliver --player 12.0 5.0    # push the ball already held
    ros2 run tennisbot_mission fetch retrieve                     # collect a ball and keep it
    ros2 run tennisbot_mission fetch cancel

--player is where the player stands in the odom frame: metres from where the robot
started, x straight ahead of its starting direction, y to its left. The node
remembers it, so later commands can leave it out. In the simulation the player
stands at odom (12.0, 5.0) when the robot spawns at its default spot.
"""
import argparse
import time

from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_srvs.srv import Trigger

SERVICES = {'fetch': '/fetch/start', 'signal': '/mission/start', 'all': '/mission/start',
            'deliver': '/deliver/start',
            'retrieve': '/retrieve/start', 'cancel': '/fetch/cancel'}


def main(args=None):
    parser = argparse.ArgumentParser(description='Trigger retrieve_node by hand.')
    parser.add_argument('action', nargs='?', default='fetch', choices=list(SERVICES))
    parser.add_argument('--player', nargs=2, type=float, metavar=('X', 'Y'),
                        help='player position in the odom frame (m)')
    parsed, ros_args = parser.parse_known_args(args)

    rclpy.init(args=ros_args)
    node = rclpy.create_node('fetch_cli')
    try:
        if parsed.player:
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            pub = node.create_publisher(PointStamped, '/player/point', latched)
            msg = PointStamped()
            msg.header.frame_id = 'odom'
            msg.point.x, msg.point.y = parsed.player
            pub.publish(msg)
            # Give retrieve_node a moment to receive it before the service call.
            deadline = time.monotonic() + 3.
            while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.1)
            for _ in range(5):
                rclpy.spin_once(node, timeout_sec=.1)

        client = node.create_client(Trigger, SERVICES[parsed.action])
        if not client.wait_for_service(timeout_sec=5.):
            print(f'{SERVICES[parsed.action]} not available: is retrieve_node running?')
            return 1
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.)
        result = future.result()
        if result is None:
            print('No answer from retrieve_node')
            return 1
        print(('OK: ' if result.success else 'Refused: ') + result.message)
        return 0 if result.success else 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
