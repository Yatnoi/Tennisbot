"""The ball-boy loop: wait facing the player; on their signal, sweep our half of the court
and count the balls; fetch the nearest, return it, repeat; park at the nearer net post.

    wait (face the player) -> signal -> scan (sweep the court) -> count = balls found
    -> retrieve the nearest -> deliver it (count - 1) -> ... -> count 0
    -> home (nearer net post) -> wait -> ...

The signal is start(); for now a terminal command sends it, later the start cue.

Plain Python with no ROS, like retrieval.py and delivery.py, which it drives.
Every sighting goes into a map of floor points in the odom frame, so the robot
remembers balls that are out of view while it works. Only the balls found in the first
scan are fetched: one seen later (a delivered ball rolling away, say) is the player's.
"""
from dataclasses import dataclass
import math

from . import delivery, retrieval
from .delivery import Deliverer
from .retrieval import clamp, Command, from_odom, Retriever, to_base, to_odom, wrap

SCAN, RETRIEVE, DELIVER, SETTLE, HOME = 'scan', 'retrieve', 'deliver', 'settle', 'home'
WAIT, IDLE, FAILED = 'wait', 'idle', 'failed'
ACTIVE = (SCAN, RETRIEVE, DELIVER, SETTLE, HOME, WAIT)


@dataclass
class MissionSettings:
    scan_turn_rad_s: float = .8
    scan_deg: float = 380.          # a full turn, if it is ever on the court when signalled
    # Our half of the court in the odom frame (metres, from the start spot beside the net
    # post, x into the court, y to the left). The sweep covers only this; in the sim the
    # net is 0.4 m behind the start and the near sideline 0.5 m to its left.
    court_x_min_m: float = -.4      # the net
    court_x_max_m: float = 11.5     # the baseline
    court_y_min_m: float = .5       # the near (doubles) sideline
    court_y_max_m: float = 11.5     # the far sideline
    sweep_trim_deg: float = 20.     # stop the view's centre this far inside each court edge
    merge_m: float = .4             # sightings this close are the same ball ...
    merge_frac: float = .15         # ... or this fraction of their distance (ranging error)
    merge_across_frac: float = .03  # ... but across the line of sight only this (bearing)
    confirm_sightings: int = 2      # sightings before a mapped ball counts
    player_clear_m: float = 3.      # balls this close to the player are theirs: not counted
    settle_s: float = 0.            # pause after a push (none: only swept balls count)
    switch_margin_m: float = .5     # go for a counted ball this much closer than the target
    switch_apart_m: float = 1.      # ... if it is at least this far from the target
    max_balls: int = 0              # stop after this many deliveries (0: all of them)
    max_failures: int = 2           # give up on a ball after this many failed retrievals

    # Home: park beside the nearer net post, facing into the court like at the start. The
    # robot starts beside one post (odom 0, 0); the same spot by the other post is
    # other_post_y_m to its left (in the sim, 12.0).
    other_post_y_m: float = 12.
    home_speed_m_s: float = 1.
    home_tolerance_m: float = .2


class BallMap:
    """Balls seen so far, as floor points in the odom frame."""

    def __init__(self, s):
        self.s = s
        # dicts: xy, hits, failures, counted (found in the first scan), tol (how far off xy
        # may be: wide if only seen from far, since ranging is about 10-15% out there)
        self.balls = []

    def tol_at(self, r):
        return max(self.s.merge_m, self.s.merge_frac * r)

    def same(self, b, p, pose):
        """Could sighting p (seen from pose) be map ball b? Size-based range is rough, but
        the direction is good to a fraction of a degree: seen from where b was last seen
        from, a sighting must line up with it; from elsewhere, b may be off by its tol."""
        x, y = pose[:2]
        r = math.dist(p, (x, y))
        extra = b['tol'] if math.dist(b['from'], (x, y)) > 1. else 0.
        ux, uy = (p[0] - x) / max(r, 1e-6), (p[1] - y) / max(r, 1e-6)
        dx, dy = p[0] - b['xy'][0], p[1] - b['xy'][1]
        along, across = abs(dx * ux + dy * uy), abs(dx * uy - dy * ux)
        return (along <= max(self.tol_at(r), extra)
                and across <= max(self.s.merge_m, self.s.merge_across_frac * r, extra))

    def add(self, pose, points):
        for p in points:
            r = math.dist(p, pose[:2])
            near = [b for b in self.balls if self.same(b, p, pose)]
            if near:
                b = min(near, key=lambda b: math.dist(b['xy'], p))
                a = .5 if r < 3 else .3     # close sightings are more accurate
                b['xy'] = (a * p[0] + (1 - a) * b['xy'][0], a * p[1] + (1 - a) * b['xy'][1])
                b['hits'] += 1
                b['tol'] = min(b['tol'], self.tol_at(r))
                b['from'] = tuple(pose[:2])
            else:
                self.balls.append({'xy': p, 'hits': 1, 'failures': 0, 'counted': False,
                                   'tol': self.tol_at(r), 'from': tuple(pose[:2])})

    def remove(self, ball):
        if ball in self.balls:
            self.balls.remove(ball)

    def nearest_to(self, xy, radius=.5):
        near = [b for b in self.balls if math.dist(b['xy'], xy) <= radius]
        return min(near, key=lambda b: math.dist(b['xy'], xy)) if near else None

    def count(self, player):
        """After the first scan: mark the balls found so far as the ones to fetch."""
        found = [b for b in self.balls if b['hits'] >= self.s.confirm_sightings
                 and (player is None or math.dist(b['xy'], player) > self.s.player_clear_m)]
        for b in found:
            b['counted'] = True
        return len(found)

    def todo(self):
        return [b for b in self.balls if b['counted'] and b['failures'] < self.s.max_failures]


class Mission:
    def __init__(self, settings=None, retriever=None, deliverer=None):
        self.s = settings or MissionSettings()
        self.retriever = retriever or Retriever()
        self.deliverer = deliverer or Deliverer()
        self.map = BallMap(self.s)
        self.state = IDLE
        self.reason = ''
        self.player = None
        self.count = 0              # balls from the first scan still to fetch
        self.found = 0
        self.delivered = 0
        self.since = 0.
        self.scanned = 0.           # degrees turned in the scan
        self.last_yaw = None
        self.home = None            # (x, y) parking spot, odom frame
        self.chasing = None         # the map entry being fetched

    def start(self, now, player, pose, max_balls=None):
        """The player's signal: sweep the court for balls and collect them."""
        self.player = tuple(player)
        if max_balls is not None:
            self.s.max_balls = max_balls
        self.map = BallMap(self.s)
        self.count = self.found = self.delivered = 0
        self.scanned, self.last_yaw = 0., None
        self.sweep = self.sweep_for(pose)
        if self.sweep:
            span = math.degrees(abs(wrap(self.sweep[1] - self.sweep[0])))
            self.enter(SCAN, now, f'sweeping the court, {span:.0f} deg')
        else:
            self.enter(SCAN, now, 'on the court: scanning all round')

    def sweep_for(self, pose):
        """Headings [first, last] that sweep the camera across our half of the court, the
        nearer end first; empty if the robot is on the court (then it turns all round)."""
        s = self.s
        x, y = pose[:2]
        if s.court_x_min_m < x < s.court_x_max_m and s.court_y_min_m < y < s.court_y_max_m:
            return []
        corners = [(cx, cy) for cx in (s.court_x_min_m, s.court_x_max_m)
                   for cy in (s.court_y_min_m, s.court_y_max_m)]
        centre = math.atan2((s.court_y_min_m + s.court_y_max_m) / 2 - y,
                            (s.court_x_min_m + s.court_x_max_m) / 2 - x)
        offsets = [wrap(math.atan2(cy - y, cx - x) - centre) for cx, cy in corners]
        lo, hi = min(offsets), max(offsets)
        # The camera sees about 34 deg either side, so the centre of its view can stop short.
        trim = math.radians(s.sweep_trim_deg)
        if hi - lo > 2 * trim:
            lo, hi = lo + trim, hi - trim
        else:
            lo = hi = (lo + hi) / 2
        ends = [wrap(centre + lo), wrap(centre + hi)]
        ends.sort(key=lambda e: abs(wrap(e - pose[2])))
        return ends

    def cancel(self, now):
        self.retriever.cancel(now)
        self.deliverer.cancel(now)
        self.enter(IDLE, now, 'cancelled')

    def on_balls(self, now, pose, balls):
        """Balls seen in one image: list of (x, y, width, height) in pixels; pose at image time."""
        if self.state not in (SCAN, RETRIEVE):     # a pushed ball rolling away is not news
            return
        points = [to_odom(to_base(b, self.retriever.s), pose) for b in balls]
        self.map.add(pose, points)
        if self.state == RETRIEVE:
            self.retriever.on_balls(now, pose, balls)

    def step(self, now, pose):
        st = self.state
        if st == SCAN:
            return self.scan(now, pose)
        if st == WAIT:
            return self.face(self.bearing_to(self.player, pose))
        if st == RETRIEVE:
            return self.retrieve(now, pose)
        if st == DELIVER:
            cmd = self.deliverer.step(now, pose)
            if self.deliverer.state == delivery.DONE:
                self.delivered += 1
                self.count -= 1
                self.enter(SETTLE, now, f'ball {self.delivered} delivered; {self.count} left')
            elif self.deliverer.state == delivery.FAILED:
                self.enter(FAILED, now, f'delivery failed: {self.deliverer.reason}')
            return cmd
        if st == SETTLE:
            if now - self.since >= self.s.settle_s:
                return self.next_ball(now, pose)
            return Command()
        if st == HOME:
            return self.go_home(now, pose)
        return Command()

    def scan(self, now, pose):
        if self.sweep:
            # Turn to the nearer end of the arc, then sweep slowly to the other end.
            error = wrap(self.sweep[0] - pose[2])
            if abs(error) > math.radians(2):
                if len(self.sweep) == 1:
                    return Command(w=math.copysign(self.s.scan_turn_rad_s, error))
                return self.face(error, tolerance_deg=0)
            self.sweep.pop(0)
            if self.sweep:
                return Command()
        else:
            if self.last_yaw is not None:
                self.scanned += abs(math.degrees(wrap(pose[2] - self.last_yaw)))
            self.last_yaw = pose[2]
            if self.scanned < self.s.scan_deg:
                return Command(w=self.s.scan_turn_rad_s)
        self.count = self.found = self.map.count(self.player)
        return self.next_ball(now, pose, f'found {self.found} ball(s); ')

    def face(self, error, tolerance_deg=None):
        """Turn on the spot to cut the heading error (radians) to within tolerance."""
        rs = self.retriever.s
        tolerance = rs.align_tolerance_deg if tolerance_deg is None else tolerance_deg
        if abs(error) <= math.radians(max(tolerance, 1.)):
            return Command()
        speed = clamp(rs.turn_gain * abs(error), rs.turn_min_rad_s, rs.turn_max_rad_s)
        return Command(w=math.copysign(speed, error))

    @staticmethod
    def bearing_to(point, pose):
        x, y = from_odom(point, pose)
        return math.atan2(y, x)

    def retrieve(self, now, pose):
        r = self.retriever
        cmd = r.step(now, pose)
        if r.state == retrieval.DONE:
            # Forget the entry we went for (its xy may be the rough one from the sweep) and
            # any other at the spot where the ball really was.
            self.map.remove(self.chasing)
            self.map.remove(self.map.nearest_to(r.target))
            self.deliverer.start(now, self.player)
            self.enter(DELIVER, now, 'ball caught; returning it')
        elif r.state == retrieval.FAILED:
            ball = self.chasing if self.chasing in self.map.balls else None
            note = ''
            if ball is not None:
                ball['failures'] += 1
                if ball['counted'] and ball['failures'] >= self.s.max_failures:
                    self.count -= 1
                    note = f'gave up on a ball ({r.reason}); '
            return self.next_ball(now, pose, note)
        elif r.state in (retrieval.ALIGN, retrieval.APPROACH, retrieval.BLIND) and r.target:
            # A counted ball clearly nearer than the target (one in the way, say): take it
            # first. Not one right beside the target: the two spots of a close pair would
            # swap back and forth as the robot sees them better.
            nearest = self.nearest(pose)
            if (nearest is not None and nearest is not self.chasing
                    and math.dist(nearest['xy'], r.target) > self.s.switch_apart_m
                    and math.dist(nearest['xy'], pose[:2])
                    < math.dist(r.target, pose[:2]) - self.s.switch_margin_m):
                self.chasing = nearest
                r.retarget(now, pose, nearest['xy'], tol=nearest['tol'])
        return cmd

    def next_ball(self, now, pose, note=''):
        target = self.nearest(pose)
        if self.s.max_balls and self.delivered >= self.s.max_balls:
            return self.start_home(now, pose, f'{note}delivered {self.delivered}')
        if self.count <= 0 or target is None:
            missing = f', {self.count} not found again' if self.count > 0 else ''
            return self.start_home(now, pose, f'{note}delivered {self.delivered} of '
                                              f'{self.found}{missing}')
        self.chasing = target
        self.retriever.start(now, target=target['xy'], tol=target['tol'])
        self.enter(RETRIEVE, now, f'{note}{self.count} left; going for the nearest, '
                                  f'{math.dist(target["xy"], pose[:2]):.1f} m')
        return Command(arm='open')      # it may still be closed after a failed retrieval

    def nearest(self, pose):
        """The nearest map entry still to fetch (a dict), or None."""
        balls = self.map.todo()
        if not balls:
            return None
        return min(balls, key=lambda b: math.dist(b['xy'], pose[:2]))

    # ---- home ---------------------------------------------------------------
    def start_home(self, now, pose, why):
        posts = [(0., 0.), (0., self.s.other_post_y_m)]
        self.home = min(posts, key=lambda p: math.dist(p, pose[:2]))
        side = 'start' if self.home == posts[0] else 'other'
        self.enter(HOME, now, f'{why}; heading to the {side} net post, '
                              f'{math.dist(self.home, pose[:2]):.1f} m')
        return Command(arm='open')      # park with the arm up, ready for the next round

    def go_home(self, now, pose):
        rs = self.retriever.s
        x, y = from_odom(self.home, pose)
        distance = math.hypot(x, y)
        if distance > self.s.home_tolerance_m:
            bearing = math.atan2(y, x)
            w = clamp(rs.turn_gain * bearing, -rs.turn_max_rad_s, rs.turn_max_rad_s)
            if abs(bearing) > math.radians(rs.realign_deg):
                return Command(w=math.copysign(max(abs(w), rs.turn_min_rad_s), bearing))
            v = min(self.s.home_speed_m_s, math.sqrt(2 * rs.decel_m_s2 * distance) + .05)
            return Command(v=v, w=w)
        # There: face the player and wait for the next signal.
        self.enter(WAIT, now, 'parked at the net post; facing the player, waiting for the '
                              'signal')
        return Command()

    def enter(self, state, now, reason):
        self.state, self.since, self.reason = state, now, reason
