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
    decel_m_s2: float = .25         # plan to slow down at this rate (wheel ramp is about 0.34)
    blind_speed_m_s: float = .08    # final stretch, once the ball is under the camera
    blind_far_m_s: float = .5       # top speed driving blind to a far ball (its spot is rough)
    # Crawl at blind speed over only this last stretch; before it, brake at decel_m_s2. A
    # margin for the ball's spot being a little off: at the 0.45 m default it crawls the
    # whole blind range, as before.
    crawl_m: float = .45
    ghost_check_m: float = 1.5      # a ball from the map not seen again beyond this = not there
    push_past_m: float = .05        # drive the mouth this far past the ball's centre

    # Capture and check.
    arm_wait_s: float = .8
    back_off_m: float = .35
    back_speed_m_s: float = .1
    look_s: float = 1.2
    # A ball seen this close to the target after capture = missed. Wide, so a ball the
    # robot nudged does not pass as caught.
    miss_radius_m: float = .6
    match_radius_m: float = .3      # sightings this close to the target are the same ball ...
    match_frac: float = .15         # ... or within this fraction of the distance to it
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
    Off to the side, a pinhole camera stretches a ball sideways by 1 / cos^2(bearing) (it
    is the wider of the two sizes there), about 1.45x at the edge of the view.
    """
    x_px, _, w_px, h_px = ball
    diameter_px = max(w_px, h_px)       # a shadowed side can shrink one dimension, not both
    bearing = math.atan2(s.image_width / 2 - x_px, s.focal_px)
    slant = s.focal_px * s.ball_diameter_m / diameter_px / math.cos(bearing) ** 2
    drop = s.camera_height_m - s.ball_diameter_m / 2
    ground = math.sqrt(max(slant ** 2 - drop ** 2, 0.))
    return s.camera_x_m + ground * math.cos(bearing), ground * math.sin(bearing)


def ball_box(x, y, s, focal_px=None):
    """The camera model to_base undoes, for tests: a ball at (x, y) metres from the axle
    centre -> its box (x, y, width, height) in pixels, or None if it is behind the lens.
    A pinhole camera: the ball's horizontal edges are projected exactly."""
    f = s.focal_px if focal_px is None else focal_px
    forward = x - s.camera_x_m
    if forward <= .01:
        return None
    r = s.ball_diameter_m / 2
    drop = s.camera_height_m - r
    dist = math.sqrt(forward ** 2 + y ** 2 + drop ** 2)
    bearing = math.atan2(y, forward)
    half = math.asin(min(r / math.hypot(forward, y), 1.))
    if bearing + half >= math.pi / 2 or bearing - half <= -math.pi / 2:
        return None
    width = f * (math.tan(bearing + half) - math.tan(bearing - half))
    height = f * s.ball_diameter_m / (dist * math.cos(bearing))
    return (s.image_width / 2 - f * y / forward, s.image_height / 2 + f * drop / forward,
            width, height)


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
        self.confirmed = True       # False: a target from the map, not yet seen again

    # ---- inputs -------------------------------------------------------------
    def start(self, now, target=None, tol=0.):
        """Search for the nearest ball, or, given a mapped floor point, go straight for it.
        tol: how far off that point may be (a ball mapped from far away is rough)."""
        self.attempts = 0
        self.clear_target()
        if target is None:
            self.enter(SEARCH, now, None, 'started')
        else:
            self.retarget(now, None, target, tol)

    def retarget(self, now, pose, target, tol=0.):
        """Go for this floor point (odom frame) instead, e.g. a mapped ball that is nearer."""
        same = (self.target is not None and self.confirmed
                and math.dist(self.target, target) <= self.s.match_radius_m)
        self.target, self.sightings = tuple(target), self.s.confirm_sightings
        self.last_seen, self.last_near = now, False     # give the camera a moment to find it
        self.confirmed = same                           # else: until the camera sees it again
        # Until then, a ball this far from the mapped point is still taken to be it.
        self.target_tol = 0. if same else tol
        self.enter(ALIGN, now, pose,
                   f'going for the ball at odom ({target[0]:.2f}, {target[1]:.2f})')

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
        if self.state in (CAPTURE, BACK_OFF, REOPEN):
            return      # committed; the camera cannot see the ball now anyway
        if (self.state == BLIND
                and math.dist(self.target, pose[:2]) - self.s.mouth_x_m <= self.s.blind_range_m):
            return      # final stretch: committed, so a nudged ball cannot drag the target
        if self.target is None:
            if not points:
                return
            # Go for the closest ball.
            point, ball = min(points, key=lambda pb: math.dist(pb[0], pose[:2]))
            self.target, self.sightings = point, 1
        else:
            # Size-based ranging is off by about 10% far out, so far targets match loosely.
            radius = max(self.s.match_radius_m, self.target_tol,
                         self.s.match_frac * math.dist(self.target, pose[:2]))
            near = [(p, b) for p, b in points if math.dist(p, self.target) <= radius]
            if not near:
                return
            point, ball = min(near, key=lambda pb: math.dist(pb[0], self.target))
            # A rough mapped point gives way to the first real sighting; after that, close
            # sightings are more accurate, so trust them more.
            a = 1. if self.target_tol else .5
            self.target_tol = 0.
            self.target = (a * point[0] + (1 - a) * self.target[0],
                           a * point[1] + (1 - a) * self.target[1])
            self.sightings += 1
        self.seen(now, pose, ball)

    def seen(self, now, pose, ball):
        self.last_seen = now
        self.confirmed = True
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
        w = clamp(self.s.turn_gain * bearing, -self.s.turn_max_rad_s, self.s.turn_max_rad_s)
        return Command(v=self.speed_for(remaining), w=w)

    def blind(self, now, pose):
        """Drive to the remembered floor point on odometry and gyro, at any range."""
        x, y = from_odom(self.target, pose)
        ahead = x - self.s.mouth_x_m
        bearing = math.atan2(y, x)
        # Far from the mouth (not the final stretch) and well off to the side, or behind
        # (say, a mapped ball behind the robot after a push): turn to it first.
        far = math.hypot(ahead, y) > self.s.blind_range_m
        if far and abs(bearing) > math.radians(self.s.realign_deg):
            return Command(w=self.turn(bearing))
        if ahead + self.s.push_past_m <= 0:
            self.attempts += 1
            self.enter(CAPTURE, now, pose, 'ball should be in the chamber; closing arm')
            return Command(arm='close')
        if not self.lost(now) and not self.last_near:
            # Seen again near the remembered point, and not yet close: back to the camera.
            self.enter(APPROACH, now, pose, f'ball back in view, {self.describe(pose)}')
            return Command()
        # Steer while the ball is still well ahead; straight (gyro heading hold) at the end.
        w = 0.
        if ahead > .1:
            w = clamp(self.s.turn_gain * bearing, -self.s.turn_max_rad_s, self.s.turn_max_rad_s)
        v = self.s.blind_speed_m_s if ahead <= self.s.crawl_m else self.speed_for(ahead)
        if ahead > self.s.blind_range_m:
            v = min(v, self.s.blind_far_m_s)
        return Command(v=v, w=w)

    def speed_for(self, remaining):
        """Fastest speed that can still slow to blind speed before the final crawl
        (crawl_m from the ball), so the ball rolls gently into the chamber."""
        to_slow = max(remaining - self.s.crawl_m, 0.)
        v = math.sqrt(self.s.blind_speed_m_s ** 2 + 2 * self.s.decel_m_s2 * to_slow)
        return clamp(v, self.s.approach_min_m_s, self.s.approach_speed_m_s)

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
        if not self.confirmed:
            # A ball from the map has to be seen again before it is worth driving to blind.
            ahead = math.dist(self.target, pose[:2]) - self.s.mouth_x_m
            if ahead <= self.s.ghost_check_m:
                self.confirmed = True       # close: the net or the camera's angle can hide it
            elif abs(self.bearing(pose)) <= math.radians(self.s.realign_deg):
                return self.fail(now, f'no ball where the map had one, {self.describe(pose)}')
            else:
                self.last_seen = now        # still turning toward it
                return Command()
        # The ball does not move: keep its remembered floor point and drive there blind.
        if self.last_near:
            why = 'ball went under the camera'
        else:
            why = 'lost sight of the ball'
        self.enter(BLIND, now, pose, f'{why}; driving blind, {self.describe(pose)}')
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
        self.target_tol = 0.

    def fail(self, now, reason):
        self.enter(FAILED, now, None, reason)
        return Command()

    def enter(self, state, now, pose, reason):
        self.state, self.since, self.start_pose, self.reason = state, now, pose, reason
