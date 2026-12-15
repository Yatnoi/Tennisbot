"""Run the retrieval logic against a simple simulated robot, camera and arm."""
import math
import unittest

from tennisbot_mission.retrieval import (DONE, FAILED, Retriever, Settings, from_odom,
                                         to_base, wrap)

MOUTH_HALF_WIDTH = .04      # 80 mm mouth (measured)
DT = .05                    # 20 Hz control
CAMERA_DT = .1              # 10 fps


class Sim:
    """Ideal unicycle robot. The camera sees a ball unless it is off to the side or
    so close that it drops out of the bottom of the image."""

    def __init__(self, ball, s, focal_scale=1., catch=True, pose=(0., 0., 0.)):
        self.s = s
        self.ball = ball
        self.pose = pose
        self.focal = s.focal_px * focal_scale   # the real lens, maybe not what settings say
        self.catch = catch                      # False: the first capture always misses
        self.caught = False
        self.arm_closed = False

    def move(self, cmd):
        x, y, yaw = self.pose
        yaw = wrap(yaw + cmd.w * DT)
        self.pose = (x + cmd.v * DT * math.cos(yaw), y + cmd.v * DT * math.sin(yaw), yaw)
        if cmd.arm == 'close':
            self.arm_closed = True
            bx, by = from_odom(self.ball, self.pose)
            # The ball (67 mm) must pass the mouth: only about 6 mm to spare each side.
            inside = (abs(by) < MOUTH_HALF_WIDTH - self.s.ball_diameter_m / 2
                      and bx < self.s.mouth_x_m)
            if inside and self.catch:
                self.caught = True
            elif inside:
                self.catch = True       # missed once; push the ball a little forward
                self.ball = (self.ball[0] + .1 * math.cos(yaw), self.ball[1] + .1 * math.sin(yaw))
        elif cmd.arm == 'open':
            self.arm_closed = False

    def camera(self):
        if self.caught:
            return []
        s, f = self.s, self.focal
        bx, by = from_odom(self.ball, self.pose)
        forward = bx - s.camera_x_m
        if forward <= .01:
            return []
        x_px = s.image_width / 2 - f * by / forward
        dist = math.hypot(forward, by)
        d_px = f * s.ball_diameter_m / dist
        y_px = s.image_height / 2 + f * (s.camera_height_m - s.ball_diameter_m / 2) / forward
        visible = (d_px >= 6 and d_px / 2 < x_px < s.image_width - d_px / 2
                   and y_px + d_px / 2 < s.image_height - 1)
        return [(x_px, y_px, d_px, d_px)] if visible else []


def run(sim, retriever, limit_s=90.):
    t, next_frame = 0., 0.
    retriever.start(t)
    log = []
    while t < limit_s and retriever.state not in (DONE, FAILED):
        if t >= next_frame:
            retriever.on_balls(t, sim.pose, sim.camera())
            next_frame += CAMERA_DT
        state = retriever.state
        sim.move(retriever.step(t, sim.pose))
        if retriever.state != state:
            log.append(f'{t:5.1f}s {state} -> {retriever.state}: {retriever.reason}')
        t += DT
    return log


class TestGeometry(unittest.TestCase):
    def test_ball_straight_ahead(self):
        s = Settings()
        d_px = s.focal_px * s.ball_diameter_m / 1.5
        x, y = to_base((s.image_width / 2, 600, d_px, d_px), s)
        self.assertAlmostEqual(x, s.camera_x_m + 1.5, delta=.01)
        self.assertAlmostEqual(y, 0, delta=1e-6)

    def test_ball_to_the_left_has_positive_y(self):
        s = Settings()
        _, y = to_base((s.image_width / 4, 600, 60, 60), s)
        self.assertGreater(y, 0)


class TestRetrieval(unittest.TestCase):
    def check_caught(self, ball, **sim_args):
        s = Settings()
        sim = Sim(ball, s, **sim_args)
        r = Retriever(s)
        log = run(sim, r)
        self.assertEqual(r.state, DONE, '\n'.join(log))
        self.assertTrue(sim.caught, '\n'.join(log))
        return r, log

    def test_ball_ahead_and_left(self):
        self.check_caught((1.5, .4))

    def test_ball_behind_needs_search(self):
        self.check_caught((-1., .5))

    def test_far_ball(self):
        self.check_caught((4., -1.))

    def test_lens_focal_length_10_percent_off(self):
        # Distance estimates off by 10% either way must still end with the ball caught.
        self.check_caught((1.5, .3), focal_scale=1.1)
        self.check_caught((1.5, .3), focal_scale=.9)

    def test_miss_then_retry(self):
        r, log = self.check_caught((1.5, -.2), catch=False)
        self.assertEqual(r.attempts, 2, '\n'.join(log))

    def test_no_ball_fails_after_search_timeout(self):
        s = Settings(search_timeout_s=5.)
        r = Retriever(s)
        run(Sim((50., 50.), s), r)
        self.assertEqual(r.state, FAILED)
