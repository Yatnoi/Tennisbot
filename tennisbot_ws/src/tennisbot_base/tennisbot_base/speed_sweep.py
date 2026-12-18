"""Step through rising speeds and record wheel speed and motor voltage at each.

    ros2 run tennisbot_base speed_sweep --lifted                 # wheels off the ground
    ros2 run tennisbot_base speed_sweep --floor --room 2.0       # on the floor, 2 m of space

Needs base_node running with its speed limit raised, for example:
    ros2 run tennisbot_base base_node --ros-args --params-file config/base.yaml \\
        -p max_rpm:=467 -p rpm_ramp:=200

Each step drives straight at one speed. --lifted holds it for --hold seconds.
--floor drives forward until the speed has been steady for --hold seconds or
--room metres are used, stops, then reverses back to the start at a gentle
speed, so a power cable never runs out. The sweep stops early when the motors
run out of voltage (at the cap and short of the target speed) or a step fails.
Results are printed as a table and saved as a CSV in ~/tennisbot_logs/.
"""
import argparse
import csv
from datetime import datetime
import math
from pathlib import Path
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

RAD_S_TO_RPM = 60 / (2 * math.pi)
WHEEL_RADIUS = .040
RPM_TO_M_S = 2 * math.pi * WHEEL_RADIUS / 60


class Sweep(Node):
    def __init__(self):
        super().__init__('speed_sweep')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 50)
        self.create_subscription(Odometry, '/odom', self.on_odom, 50)
        self.joints = []        # (time, left rpm, right rpm, left V, right V)
        self.position = None

    def on_joints(self, msg):
        if len(msg.velocity) >= 2 and len(msg.effort) >= 2:
            self.joints.append((time.monotonic(), msg.velocity[0] * RAD_S_TO_RPM,
                                msg.velocity[1] * RAD_S_TO_RPM, msg.effort[0], msg.effort[1]))

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.position = (p.x, p.y)

    def send(self, v):
        twist = Twist()
        twist.linear.x = float(v)
        self.pub.publish(twist)

    def spin_for(self, seconds, v=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if v is not None:
                self.send(v)
            rclpy.spin_once(self, timeout_sec=.02)

    def travelled(self, start):
        return math.dist(self.position, start) if self.position and start else 0.

    def wait_for_data(self):
        end = time.monotonic() + 10
        while time.monotonic() < end and (not self.joints or self.position is None):
            rclpy.spin_once(self, timeout_sec=.1)
        if not self.joints or self.position is None:
            raise SystemExit('No /joint_states or /odom: is base_node running?')

    def step(self, rpm, hold_s, room_m, lifted):
        """Run one speed. Returns the steady samples (empty if it never settled)."""
        v = rpm * RPM_TO_M_S
        start, t0 = self.position, time.monotonic()
        steady_since = None
        self.joints = []
        while True:
            self.send(v)
            rclpy.spin_once(self, timeout_sec=.02)
            now = time.monotonic()
            recent = [j for j in self.joints if j[0] > now - .3]
            if recent:
                mean = sum(abs(j[1]) + abs(j[2]) for j in recent) / (2 * len(recent))
                if mean >= .95 * rpm and steady_since is None:
                    steady_since = now
            if steady_since is not None and now - steady_since >= hold_s:
                break
            if not lifted and self.travelled(start) >= room_m:
                break
            if now - t0 > hold_s + 8:
                break       # never reached the target: out of voltage, most likely
        self.send(0.)
        samples = [j for j in self.joints if steady_since is None or j[0] >= steady_since]
        if steady_since is None:
            samples = [j for j in self.joints if j[0] >= now - .5]      # the best it managed
        self.spin_for(1.5, 0.)
        if not lifted:
            self.go_back(start)
        return samples, steady_since is not None, self.travelled(start)

    def go_back(self, start):
        """Reverse to the start of the run at a gentle speed."""
        t0 = time.monotonic()
        while self.travelled(start) > .03 and time.monotonic() - t0 < 30:
            self.send(-.25)
            rclpy.spin_once(self, timeout_sec=.02)
        self.spin_for(1., 0.)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--lifted', action='store_true', help='wheels off the ground')
    mode.add_argument('--floor', action='store_true', help='on the floor (forward and back)')
    parser.add_argument('--rpms', default='50,100,150,200,250,300,350,400',
                        help='wheel speeds to try, RPM (467 = motor rating)')
    parser.add_argument('--hold', type=float, default=2.0, help='seconds at speed per step')
    parser.add_argument('--room', type=float, default=2.0, help='floor: metres of space ahead')
    parser.add_argument('--cap', type=float, default=3.0,
                        help='voltage_cap base_node runs with, V (for the note only)')
    args = parser.parse_args()
    rpms = [float(r) for r in args.rpms.split(',')]

    rclpy.init()
    node = Sweep()
    rows = []
    try:
        node.wait_for_data()
        print(f'{"target":>7} {"speed":>6} {"left":>6} {"right":>6} {"mean V":>7} '
              f'{"peak V":>7}  note')
        for rpm in rpms:
            samples, settled, dist = node.step(rpm, args.hold, args.room, args.lifted)
            if not samples:
                print(f'{rpm:7.0f}  no data: stopping')
                break
            left = sum(abs(s[1]) for s in samples) / len(samples)
            right = sum(abs(s[2]) for s in samples) / len(samples)
            volts = [max(abs(s[3]), abs(s[4])) for s in samples]
            mean_v, peak_v = sum(volts) / len(volts), max(volts)
            capped = peak_v >= .97 * args.cap
            note = 'steady' if settled else 'did not reach the target'
            if not args.lifted:
                note += f', {dist:.2f} m'
            if capped:
                note += ', touched the voltage cap'
            print(f'{rpm:7.0f} {(left + right) / 2 * RPM_TO_M_S:5.2f}  {left:6.0f} {right:6.0f} '
                  f'{mean_v:7.2f} {peak_v:7.2f}  {note}', flush=True)
            rows.append([rpm, round(left, 1), round(right, 1), round(mean_v, 3),
                         round(peak_v, 3), settled, round(dist, 2)])
            if not settled:
                print('Stopping: the wheels could not reach this speed (out of voltage?).')
                break
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):
            node.send(0.)
            time.sleep(.02)
        folder = Path.home() / 'tennisbot_logs'
        folder.mkdir(exist_ok=True)
        path = folder / f'sweep_{"lifted" if args.lifted else "floor"}_' \
                        f'{datetime.now():%Y%m%d_%H%M%S}.csv'
        with open(path, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['target_rpm', 'left_rpm', 'right_rpm', 'mean_v', 'peak_v',
                             'settled', 'distance_m'])
            writer.writerows(rows)
        print(f'Saved {path}')
        node.destroy_node()
        rclpy.shutdown()
