"""Retrieve one tennis ball: find it, drive to it, close the arm, check it was caught.

Plain Python with no ROS, so it can be tested against a simulated robot.
The node feeds it odometry poses and ball detections and sends out what it returns.

The key idea: every sighting is turned into a fixed point on the floor (odom
frame). The ball does not move, so once the camera loses it close in front of
the robot, the robot keeps driving to the remembered point using odometry.
"""
from dataclasses import dataclass
import math

SEARCH, ALIGN, APPROACH, BLIND, CAPTURE, BACK_OFF, LOOK, REOPEN = (
    'search', 'align', 'approach', 'blind', 'capture', 'back_off', 'look', 'reopen')
IDLE, DONE, FAILED = 'idle', 'done', 'failed'
ACTIVE = (SEARCH, ALIGN, APPROACH, BLIND, CAPTURE, BACK_OFF, LOOK, REOPEN)


@dataclass
class Settings:
    # Camera. focal_px is for the image width used; check it with a ball at a known distance.
    focal_px: float = 1420.
    image_width: int = 1920
    image_height: int = 1080
    camera_x_m: float = .06         # camera ahead of the wheel axle centre
    camera_height_m: float = .10
    mouth_x_m: float = .06          # collector mouth opening ahead of the wheel axle centre
    ball_diameter_m: float = .067

    # When a lost ball counts as "went under the camera" instead of "lost".
    blind_range_m: float = .45      # last seen this close (from the mouth) ...
    blind_bottom_frac: float = .15  # ... or its bottom edge in the lowest 15% of the image
    lost_after_s: float = 1.        # no sighting for this long = ball out of view

    # Speeds.
    search_turn_rad_s: float = .8
    turn_max_rad_s: float = 1.
    turn_min_rad_s: float = .8      # below about 0.5 rad/s (8 wheel RPM) a wheel can stall
    turn_gain: float = 2.           # rad/s per rad of bearing error
    align_tolerance_deg: float = 5.
    realign_deg: float = 25.        # stop and turn on the spot if the ball gets this far off
    approach_speed_m_s: float = .12
    approach_min_m_s: float = .05
    approach_gain: float = .8       # m/s per m of distance left
    blind_speed_m_s: float = .08
    push_past_m: float = .05        # drive the mouth this far past the ball's centre

    # Capture and check.
    arm_wait_s: float = .8
    back_off_m: float = .35
    back_speed_m_s: float = .1
    look_s: float = 1.2
    miss_radius_m: float = .3       # a ball seen this close to the target after capture = missed
    match_radius_m: float = .3      # sightings this close to the target are the same ball
    confirm_sightings: int = 2
    max_attempts: int = 3
    search_timeout_s: float = 30.


@dataclass
class Command:
    v: float = 0.               # m/s, forward positive
    w: float = 0.               # rad/s, left positive; exactly 0 lets base_node hold heading
    arm: str | None = None      # 'open' or 'close' when the arm should move now


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value, low, high):
    return max(low, min(high, value))


def to_base(ball, s):
    """Ball bounding box (x, y, width, height in pixels) -> (x, y) in metres from the axle centre.

    Distance comes from the ball's apparent size, direction from its horizontal position.
    """
    x_px, _, w_px, h_px = ball
    diameter_px = max(w_px, h_px)       # a shadowed side can shrink one dimension, not both
    bearing = math.atan2(s.image_width / 2 - x_px, s.focal_px)
    slant = s.focal_px * s.ball_diameter_m / diameter_px / math.cos(bearing)
    drop = s.camera_height_m - s.ball_diameter_m / 2
    ground = math.sqrt(max(slant ** 2 - drop ** 2, 0.))
    return s.camera_x_m + ground * math.cos(bearing), ground * math.sin(bearing)


def to_odom(point, pose):
    x, y = point
    px, py, yaw = pose
    return px + x * math.cos(yaw) - y * math.sin(yaw), py + x * math.sin(yaw) + y * math.cos(yaw)


def from_odom(point, pose):
    dx, dy = point[0] - pose[0], point[1] - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return c * dx + s * dy, -s * dx + c * dy


class Retriever:
    def __init__(self, settings=None):
        self.s = settings or Settings()
        self.state = IDLE
        self.reason = ''
        self.target = None          # remembered ball position, odom frame
        self.sightings = 0
        self.last_seen = None
        self.last_near = False      # last sighting was close or at the bottom of the image
        self.attempts = 0
        self.since = 0.             # time the current state started
        self.start_pose = None      # pose when the current state started
        self.missed = False

    # ---- inputs -------------------------------------------------------------
    def start(self, now):
        self.attempts = 0
        self.clear_target()
        self.enter(SEARCH, now, None, 'started')

    def cancel(self, now):
        self.enter(IDLE, now, None, 'cancelled')

    def on_balls(self, now, pose, balls):
        """Balls seen in one image: list of (x, y, width, height) in pixels; pose at image time."""
        if self.state not in ACTIVE:
            return
        points = [(to_odom(to_base(b, self.s), pose), b) for b in balls]
        if self.state == LOOK:
            near = [(p, b) for p, b in points
                    if math.dist(p, self.target) <= self.s.miss_radius_m]
            if near:
                # Missed. Aim the retry at where the ball is now; the robot may have nudged it.
                self.missed = True
                point, ball = min(near, key=lambda pb: math.dist(pb[0], self.target))
                self.target = point
                self.seen(now, pose, ball)
            return
        if self.state in (BLIND, CAPTURE, BACK_OFF, REOPEN):
            return      # committed; the camera cannot see the ball now anyway
        if self.target is None:
            if not points:
                return
            # Go for the closest ball.
            point, ball = min(points, key=lambda pb: math.dist(pb[0], pose[:2]))
            self.target, self.sightings = point, 1
        else:
            near = [(p, b) for p, b in points
                    if math.dist(p, self.target) <= self.s.match_radius_m]
            if not near:
                return
            point, ball = min(near, key=lambda pb: math.dist(pb[0], self.target))
            # Close sightings are more accurate, so trust them more.
            a = .5
            self.target = (a * point[0] + (1 - a) * self.target[0],
                           a * point[1] + (1 - a) * self.target[1])
            self.sightings += 1
        self.seen(now, pose, ball)

    def seen(self, now, pose, ball):
        self.last_seen = now
        bottom = ball[1] + ball[3] / 2
        mouth_range = math.dist(self.target, pose[:2]) - self.s.mouth_x_m
        self.last_near = (mouth_range <= self.s.blind_range_m
                          or bottom >= self.s.image_height * (1 - self.s.blind_bottom_frac))

    # ---- decisions ----------------------------------------------------------
    def step(self, now, pose):
        """Return the Command for this moment. pose = (x, y, yaw) in the odom frame."""
        st = self.state
        if st == SEARCH:
            return self.search(now, pose)
        if st == ALIGN:
            return self.align(now, pose)
        if st == APPROACH:
            return self.approach(now, pose)
        if st == BLIND:
            return self.blind(now, pose)
        if st == CAPTURE:
            if now - self.since >= self.s.arm_wait_s:
                self.enter(BACK_OFF, now, pose, 'arm closed')
            return Command()
        if st == BACK_OFF:
            if math.dist(pose[:2], self.start_pose[:2]) >= self.s.back_off_m:
                self.missed = False
                self.enter(LOOK, now, pose, 'backed off; looking for a missed ball')
                return Command()
            return Command(v=-self.s.back_speed_m_s)
        if st == LOOK:
            return self.look(now, pose)
        if st == REOPEN:
            if now - self.since >= self.s.arm_wait_s:
                self.sightings = self.s.confirm_sightings
                self.last_seen = now        # give the camera a moment to see it again
                self.enter(ALIGN, now, pose, 'arm open; trying again')
            return Command()
        return Command()

    def search(self, now, pose):
        if self.target is not None and self.sightings >= self.s.confirm_sightings:
            self.enter(ALIGN, now, pose, f'ball at {self.describe(pose)}')
            return Command()
        if self.target is not None and now - self.last_seen > self.s.lost_after_s:
            self.clear_target()     # one-off sighting; keep looking
        if now - self.since > self.s.search_timeout_s:
            return self.fail(now, 'no ball found')
        # Pause the turn briefly while a first sighting is being confirmed.
        return Command(w=0. if self.target is not None else self.s.search_turn_rad_s)

    def align(self, now, pose):
        if self.lost(now):
            return self.on_lost(now, pose)
        bearing = self.bearing(pose)
        if abs(bearing) <= math.radians(self.s.align_tolerance_deg):
            self.enter(APPROACH, now, pose, f'facing ball, {self.describe(pose)}')
            return Command()
        return Command(w=self.turn(bearing))

    def approach(self, now, pose):
        if self.lost(now):
            return self.on_lost(now, pose)
        bearing = self.bearing(pose)
        if abs(bearing) > math.radians(self.s.realign_deg):
            self.enter(ALIGN, now, pose, 'ball too far off to the side')
            return Command()
        remaining = math.dist(self.target, pose[:2]) - self.s.mouth_x_m
        v = clamp(self.s.approach_gain * remaining, self.s.approach_min_m_s,
                  self.s.approach_speed_m_s)
        w = clamp(self.s.turn_gain * bearing, -self.s.turn_max_rad_s, self.s.turn_max_rad_s)
        return Command(v=v, w=w)

    def blind(self, now, pose):
        x, y = from_odom(self.target, pose)
        remaining = x - self.s.mouth_x_m + self.s.push_past_m
        if remaining <= 0:
            self.attempts += 1
            self.enter(CAPTURE, now, pose, 'ball should be in the chamber; closing arm')
            return Command(arm='close')
        # Steer while the ball is still well ahead; straight (gyro heading hold) at the end.
        w = 0.
        if x - self.s.mouth_x_m > .1:
            w = clamp(self.s.turn_gain * math.atan2(y, x), -self.s.turn_max_rad_s,
                      self.s.turn_max_rad_s)
        return Command(v=self.s.blind_speed_m_s, w=w)

    def look(self, now, pose):
        if now - self.since < self.s.look_s:
            return Command()
        if not self.missed:
            self.enter(DONE, now, pose, 'ball caught')
            return Command()
        if self.attempts >= self.s.max_attempts:
            return self.fail(now, f'missed the ball {self.attempts} times')
        self.enter(REOPEN, now, pose, f'missed (attempt {self.attempts}); opening arm')
        return Command(arm='open')

    def on_lost(self, now, pose):
        if self.last_near:
            self.enter(BLIND, now, pose,
                       f'ball went under the camera; driving blind, {self.describe(pose)}')
        else:
            self.clear_target()
            self.enter(SEARCH, now, pose, 'lost the ball; searching')
        return Command()

    # ---- helpers ------------------------------------------------------------
    def lost(self, now):
        return now - self.last_seen > self.s.lost_after_s

    def bearing(self, pose):
        x, y = from_odom(self.target, pose)
        return math.atan2(y, x)

    def turn(self, bearing):
        speed = clamp(self.s.turn_gain * abs(bearing), self.s.turn_min_rad_s,
                      self.s.turn_max_rad_s)
        return math.copysign(speed, bearing)

    def describe(self, pose):
        x, y = from_odom(self.target, pose)
        return f'{math.hypot(x, y):.2f} m, {math.degrees(math.atan2(y, x)):+.0f} deg'

    def clear_target(self):
        self.target, self.sightings, self.last_seen, self.last_near = None, 0, None, False

    def fail(self, now, reason):
        self.enter(FAILED, now, None, reason)
        return Command()

    def enter(self, state, now, pose, reason):
        self.state, self.since, self.start_pose, self.reason = state, now, pose, reason
