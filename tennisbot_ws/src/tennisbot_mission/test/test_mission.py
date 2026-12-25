"""Run the whole collect-every-ball mission against a simple simulated court."""
import math
import random
import unittest

from tennisbot_mission.delivery import Deliverer, DeliverySettings
from tennisbot_mission.mission import Mission, MissionSettings, SCAN, WAIT
from tennisbot_mission.retrieval import Retriever, Settings, ball_box, from_odom, wrap

DT = .05
CAMERA_DT = .1
ACCEL = .34                 # m/s^2 wheel ramp
MOUTH_HALF_WIDTH = .04
BOUNCE_M_S = .15            # into the chamber faster than this and the ball bounces out
PLAYER = (12., 5.)          # the sim player, odom frame


class Court:
    """Unicycle robot with a wheel ramp, several balls, a camera that sees every ball in
    its field of view, and an arm. A pushed ball rolls to the player."""

    def __init__(self, balls, s, pose=(0., 0., 0.), roll_to=(PLAYER[0] - .5, PLAYER[1]),
                 accel=ACCEL):
        self.s = s
        self.accel = accel
        self.roll_to = roll_to      # where a pushed ball ends up
        self.balls = [tuple(b) for b in balls]
        self.pose, self.v = pose, 0.
        self.held = None
        self.delivered = []
        self.bounced = 0
        self.closes = 0

    def move(self, cmd):
        self.closes += cmd.arm == 'close'
        self.v += max(-self.accel * DT, min(self.accel * DT, cmd.v - self.v))
        x, y, yaw = self.pose
        yaw = wrap(yaw + cmd.w * DT)
        self.pose = (x + self.v * DT * math.cos(yaw), y + self.v * DT * math.sin(yaw), yaw)
        for i, b in enumerate(self.balls):
            bx, by = from_odom(b, self.pose)
            if abs(by) < MOUTH_HALF_WIDTH and -.03 < bx < self.s.mouth_x_m:
                if self.v > BOUNCE_M_S:
                    self.bounced += 1
                    self.balls[i] = (b[0] + .4 * math.cos(yaw), b[1] + .4 * math.sin(yaw))
                elif cmd.arm == 'close' and self.held is None:
                    self.held = self.balls.pop(i)
                    break
        if cmd.arm == 'open' and self.held is not None:
            # Released while driving at the player: it rolls on to them.
            if self.v > .3:
                self.delivered.append(self.held)
                self.balls.append(self.roll_to)
            else:
                self.balls.append(self.pose[:2])
            self.held = None

    def camera(self):
        s, seen = self.s, []
        for b in self.balls:
            bx, by = from_odom(b, self.pose)
            forward = bx - s.camera_x_m
            if forward <= .01:
                continue
            box = ball_box(bx, by, s)
            if box is None:
                continue
            x_px, y_px, w_px, h_px = box
            if (h_px >= 6 and w_px / 2 < x_px < s.image_width - w_px / 2
                    and y_px + h_px / 2 < s.image_height - 1):
                seen.append(box)
        return seen


def make(balls, court_args=None, rs_args=None, **mission_args):
    rs = Settings(approach_speed_m_s=2., miss_radius_m=.6, **(rs_args or {}))
    ds = DeliverySettings(carry_speed_m_s=2., push_speed_m_s=1., push_run_m=1.5,
                          release_line_x_m=6.5, stop_s=2.)
    ms = MissionSettings(home_speed_m_s=2., **mission_args)
    m = Mission(ms, Retriever(rs), Deliverer(ds))
    return Court(balls, rs, **(court_args or {})), m


def run(court, m, limit_s=600., t=0.):
    """Signal, then run until it has been waiting at a post for 5 s."""
    m.start(t, PLAYER, court.pose)
    return run_from(court, m, limit_s, t)


def run_from(court, m, limit_s=600., t=0.):
    next_frame, log = t, []
    court.swept, court.t = 0., t
    end = t + limit_s
    while t < end and not (m.state == WAIT and t - m.since > 5.):
        yaw = court.pose[2]
        if t >= next_frame:
            m.on_balls(t, court.pose, court.camera())
            next_frame += CAMERA_DT
        before = (m.state, m.reason)
        court.move(m.step(t, court.pose))
        if m.state == SCAN:
            court.swept += abs(math.degrees(wrap(court.pose[2] - yaw)))
        if (m.state, m.reason) != before:
            log.append(f'{t:6.1f}s {m.state}: {m.reason}')
        t += DT
    court.t = t
    return log


class TestMission(unittest.TestCase):
    def test_collects_every_ball(self):
        # Like the sim: three balls in the near half (odom frame, robot at the net post).
        balls = [(1.6, 3.), (4.1, 7.), (-.2, 4.)]
        court, m = make(balls)
        log = run(court, m)
        msg = '\n'.join(log)
        self.assertEqual(m.state, WAIT, msg)
        self.assertEqual(m.found, 3, msg)
        self.assertEqual(len(court.delivered), 3, msg)
        self.assertEqual(court.bounced, 0, msg)
        self.assert_parked(court, m, msg)

    def test_sim_settings_fast_ramp_short_crawl(self):
        # retrieve_sim.yaml: wheels ramp at 1.26 m/s^2, the plan brakes at 1.0 and crawls
        # only the last 0.15 m. Random layouts on our half: no ball may bounce out.
        rng = random.Random(3)
        for _ in range(4):
            balls = []
            while len(balls) < 4:
                p = (rng.uniform(-.2, 11.4), rng.uniform(.6, 11.4))
                if (math.dist(p, PLAYER) > 3.5 and math.dist(p, (0., 0.)) > 1.
                        and all(math.dist(p, b) > .5 for b in balls)):
                    balls.append(p)
            court, m = make(balls, court_args=dict(accel=1.26),
                            rs_args=dict(decel_m_s2=1., crawl_m=.15))
            log = run(court, m)
            msg = f'{balls}\n' + '\n'.join(log)
            self.assertEqual(m.state, WAIT, msg)
            self.assertEqual(court.bounced, 0, msg)
            self.assertEqual(len(court.delivered), m.found, msg)

    def assert_parked(self, court, m, msg):
        posts = [(0., 0.), (0., m.s.other_post_y_m)]
        nearest = min(math.dist(p, court.pose[:2]) for p in posts)
        self.assertLess(nearest, .3, 'not parked at a net post\n' + msg)
        x, y = from_odom(PLAYER, court.pose)
        self.assertLess(abs(math.atan2(y, x)), math.radians(10), 'not facing the player\n' + msg)

    def test_sweeps_only_the_court(self):
        # From the post the court spans about 90 deg; a ball behind the robot, off the court,
        # is not looked for.
        court, m = make([(1.6, 3.), (4.1, 7.), (-2., -1.)])
        log = run(court, m)
        msg = '\n'.join(log)
        self.assertEqual(m.found, 2, msg)
        self.assertLess(court.swept, 110., msg)
        self.assertEqual(len(court.delivered), 2, msg)

    def test_sweep_from_either_post(self):
        m = Mission()
        first, last = (math.degrees(e) for e in m.sweep_for((0., 0., math.radians(22.6))))
        self.assertAlmostEqual(first, 22.5, delta=2)        # the nearer end first
        self.assertAlmostEqual(last, 108.7, delta=2)
        ends = sorted(math.degrees(e) for e in m.sweep_for((0., 12., 0.)))
        self.assertAlmostEqual(ends[0], -108.7, delta=2)     # mirrored: the court is right
        self.assertAlmostEqual(ends[1], -22.5, delta=2)
        self.assertEqual(m.sweep_for((5., 5., 0.)), [])     # on the court: all round

    def test_two_signals(self):
        # Round one, wait at the post facing the player, then a second signal.
        court, m = make([(1.6, 3.), (4.1, 7.)])
        msg = '\n'.join(run(court, m))
        self.assertEqual(len(court.delivered), 2, msg)
        court.balls.append((3., 2.))        # a new ball lands on our side
        msg += '\n' + '\n'.join(run(court, m, t=court.t))
        self.assertEqual(m.found, 1, msg)
        self.assertEqual(len(court.delivered), 3, msg)
        self.assert_parked(court, m, msg)

    def test_delivered_ball_rolling_away_is_left(self):
        # Pushed balls end up off to the side, far from the player: the count of 2 from
        # the scan still ends the job; it does not go back for them.
        court, m = make([(1.6, 3.), (-.2, 4.)], court_args={'roll_to': (9., -3.)})
        log = run(court, m)
        msg = '\n'.join(log)
        self.assertEqual(len(court.delivered), 2, msg)
        self.assertEqual(court.closes, 2, msg)
        self.assert_parked(court, m, msg)

    def test_parks_at_the_nearer_post(self):
        # The last ball is by the far post: it parks there, not back at the start.
        court, m = make([(.8, 11.)], court_args={'roll_to': (9., 10.)})
        log = run(court, m)
        msg = '\n'.join(log)
        self.assertEqual(len(court.delivered), 1, msg)
        self.assertLess(math.dist(court.pose[:2], (0., 12.)), .3, msg)

    def test_nearest_first(self):
        # Two balls in line from the start: it must take the near one, not run it over.
        court, m = make([(2., 1.), (5., 2.5)])
        log = run(court, m)
        msg = '\n'.join(log)
        self.assertEqual(court.delivered[0], (2., 1.), msg)
        self.assertEqual(court.bounced, 0, msg)

    def test_max_balls(self):
        court, m = make([(2., 1.), (3., -2.)], max_balls=1)
        run(court, m)
        self.assertEqual(len(court.delivered), 1)

    def test_ghost_in_map_is_not_caught(self):
        # A false sighting during the scan: it must not drive there blind and report a catch.
        court, m = make([(2., 1.)])
        m.start(0., PLAYER, court.pose)
        m.map.add((0., 0., 0.), [(3., -3.)] * 3)
        log = run_from(court, m)
        self.assertEqual(len(court.delivered), 1, '\n'.join(log))
        self.assertEqual(court.closes, 1, 'closed the arm on a ghost\n' + '\n'.join(log))

    def test_no_balls_finishes(self):
        court, m = make([])
        log = run(court, m)
        self.assertEqual(m.state, WAIT, '\n'.join(log))
        self.assert_parked(court, m, '\n'.join(log))


if __name__ == '__main__':
    unittest.main()
