"""Run the delivery logic against a simple simulated robot and ball."""
import math
import unittest

from tennisbot_mission.delivery import DONE, Deliverer, DeliverySettings
from tennisbot_mission.retrieval import wrap

DT = .05
ACCEL = .34         # m/s^2, the wheel ramp in Gazebo and base.yaml
ROLL_DECEL = .05    # m/s^2, a ball rolling on a hard court slowing down


class Sim:
    """Unicycle robot with an acceleration limit, carrying a ball in its chamber.
    The ball stays in while the arm is closed; with the arm open it leaves at the
    robot's speed as soon as the robot slows down, then rolls straight on."""

    def __init__(self, pose=(0., 0., 0.), s=None):
        self.s = s or DeliverySettings()
        self.pose = pose
        self.v = 0.
        self.arm_open = False
        self.ball = None            # once released: [x, y, heading, speed]
        self.closest = math.inf     # closest the rolling ball got to the player

    def move(self, cmd, player):
        if cmd.arm == 'open':
            self.arm_open = True
        dv = clamp(cmd.v - self.v, -ACCEL * DT, ACCEL * DT)
        slowing = dv < 0 and self.v > 0
        self.v += dv
        x, y, yaw = self.pose
        yaw = wrap(yaw + cmd.w * DT)
        self.pose = (x + self.v * DT * math.cos(yaw), y + self.v * DT * math.sin(yaw), yaw)
        if self.ball is None and self.arm_open and slowing:
            mouth = (self.pose[0] + self.s.mouth_x_m * math.cos(yaw),
                     self.pose[1] + self.s.mouth_x_m * math.sin(yaw))
            self.ball = [*mouth, yaw, self.v - dv]
            self.release_speed = self.v - dv
        if self.ball is not None:
            bx, by, heading, speed = self.ball
            self.ball = [bx + speed * DT * math.cos(heading), by + speed * DT * math.sin(heading),
                         heading, max(speed - ROLL_DECEL * DT, 0.)]
            self.closest = min(self.closest, math.dist(self.ball[:2], player))

    def robot_to(self, player):
        return math.dist(self.pose[:2], player)


def clamp(value, low, high):
    return max(low, min(high, value))


def run(sim, deliverer, player, limit_s=120.):
    t = 0.
    deliverer.start(t, player)
    log = []
    while t < limit_s and deliverer.state != DONE:
        state = deliverer.state
        sim.move(deliverer.step(t, sim.pose), player)
        if deliverer.state != state:
            log.append(f'{t:5.1f}s {state} -> {deliverer.state}: {deliverer.reason}')
        t += DT
    # Let the ball finish rolling.
    for _ in range(int(20 / DT)):
        sim.move(Deliverer().step(t, sim.pose), player)
    return log


class TestDelivery(unittest.TestCase):
    def check_delivered(self, player, pose=(0., 0., 0.), settings=None):
        sim = Sim(pose)
        d = Deliverer(settings)
        log = run(sim, d, player)
        msg = '\n'.join(log)
        self.assertEqual(d.state, DONE, msg)
        self.assertIsNotNone(sim.ball, 'ball never left the chamber\n' + msg)
        self.assertLess(sim.closest, .3, f'ball missed by {sim.closest:.2f} m\n' + msg)
        self.assertGreater(sim.robot_to(player), .8, 'robot ended up too close\n' + msg)
        return sim, log

    def test_player_straight_ahead(self):
        self.check_delivered((8., 0.))

    def test_player_behind_and_to_the_side(self):
        # As after a retrieval: the player is well off to one side.
        self.check_delivered((-6., 4.))

    def test_sim_world_player_from_the_first_ball(self):
        # The default sim world: first ball at world (2, -3) = odom (1.6, 3.0),
        # the player at odom (12.0, 5.0); the robot faces back after backing off.
        self.check_delivered((12., 5.), pose=(1.25, 3., math.pi / 2))

    def test_fast_carry_slows_for_the_push(self):
        sim, log = self.check_delivered((12., 5.), pose=(1.25, 3., math.pi / 2),
                                        settings=DeliverySettings(carry_speed_m_s=1.5))
        self.assertLess(sim.release_speed, .5, 'ball left too fast: the carry did not slow down')

    def test_push_from_the_service_line(self):
        # As in the sim: player behind the baseline at odom (12, 5); stop by odom x 6.5.
        s = DeliverySettings(carry_speed_m_s=1.5, push_speed_m_s=1., push_run_m=1.5,
                             release_line_x_m=6.5)
        for pose in ((1.25, 3., math.pi / 2), (2.5, -1.5, -math.pi / 2)):
            sim, log = self.check_delivered((12., 5.), pose=pose, settings=s)
            self.assertLess(sim.pose[0], 6.5 + .3, 'went past the line\n' + '\n'.join(log))
        # Already at the line: no reversing for a run-up, a short push from where it is.
        sim, log = self.check_delivered((12., 5.), pose=(6.2, 4., 0.), settings=s)
        self.assertFalse(any('backing up' in line for line in log), '\n'.join(log))
        self.assertLess(sim.pose[0], 6.2 + 2., 'pushed too far\n' + '\n'.join(log))

    def test_too_close_backs_up_first(self):
        sim, log = self.check_delivered((1.2, 0.))
        self.assertTrue(any('backing up' in line for line in log), '\n'.join(log))


if __name__ == '__main__':
    unittest.main()
