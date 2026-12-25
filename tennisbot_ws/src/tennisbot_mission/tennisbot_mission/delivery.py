"""Deliver the ball in the chamber to a player: push and brake.

Face the player, carry the ball toward them with the arm closed, and open the arm
`release_m` short of them while still driving at `push_speed_m_s`. Then stop. The
robot cannot stop at once (its wheels ramp down at about 0.34 m/s^2), so the ball,
no longer held, rolls on out of the open mouth toward the player.

Plain Python with no ROS, like retrieval.py. The player's position is a point on
the floor in the odom frame; for now it is typed in, later the start cue gives it.
"""
from dataclasses import dataclass
import math

from .retrieval import Command, clamp, from_odom

TURN, BACK, CARRY, RELEASE, STOP = 'turn', 'back', 'carry', 'release', 'stop'
IDLE, DONE, FAILED = 'idle', 'done', 'failed'
ACTIVE = (TURN, BACK, CARRY, RELEASE, STOP)


@dataclass
class DeliverySettings:
    # Shared with retrieval; the node copies these from the retrieval settings.
    mouth_x_m: float = .06
    turn_max_rad_s: float = 1.
    turn_min_rad_s: float = .8
    turn_gain: float = 2.
    align_tolerance_deg: float = 5.
    decel_m_s2: float = .25         # plan to slow down at this rate (wheel ramp is about 0.34)

    # Delivery's own.
    realign_deg: float = 25.        # stop and turn on the spot if the player gets this far off
    carry_speed_m_s: float = .25
    push_speed_m_s: float = .4      # speed when the arm opens: the ball rolls on at about this
    push_run_m: float = .6          # be at push speed for this long before the release point
    release_m: float = 1.5          # open the arm when the mouth is this far from the player ...
    # ... or earlier, so the robot comes to rest by this odom x (math.inf: no limit). The
    # robot starts beside the net post facing into the court, so odom x is the distance
    # into the court from the start (in the sim, 0.4 m from the net: service line at 6.0).
    release_line_x_m: float = math.inf
    min_push_m: float = .5          # always drive at least this far before releasing
    release_s: float = .4           # keep driving while the arm swings up out of the ball's way
    stop_s: float = 2.              # then wait this long for the robot to come to rest
    back_speed_m_s: float = .15     # reverse at this speed if starting too close to the player
    carry_timeout_s: float = 120.


class Deliverer:
    def __init__(self, settings=None):
        self.s = settings or DeliverySettings()
        self.state = IDLE
        self.reason = ''
        self.player = None          # (x, y) in the odom frame
        self.since = 0.
        self.started = 0.
        self.carry_from = (0., 0.)

    def start(self, now, player):
        self.player = tuple(player)
        self.started = now
        self.enter(TURN, now, 'delivering')

    def cancel(self, now):
        self.enter(IDLE, now, 'cancelled')

    def step(self, now, pose):
        """Return the Command for this moment. pose = (x, y, yaw) in the odom frame."""
        st = self.state
        if st in (TURN, BACK, CARRY) and now - self.started > self.s.carry_timeout_s:
            self.enter(FAILED, now, 'took too long to reach the player')
            return Command()
        if st == TURN:
            return self.turn(now, pose)
        if st == BACK:
            if self.to_player_release(pose) >= self.s.push_run_m:
                self.enter(TURN, now, 'far enough back; facing the player')
                return Command()
            return Command(v=-self.s.back_speed_m_s)
        if st == CARRY:
            return self.carry(now, pose)
        if st == RELEASE:
            if now - self.since >= self.s.release_s:
                self.enter(STOP, now, 'braking; the ball rolls on')
                return Command()
            return Command(v=self.s.push_speed_m_s)
        if st == STOP:
            if now - self.since >= self.s.stop_s:
                self.enter(DONE, now, 'ball delivered')
            return Command()
        return Command()

    def turn(self, now, pose):
        bearing = self.bearing(pose)
        if abs(bearing) <= math.radians(self.s.align_tolerance_deg):
            if self.to_player_release(pose) < self.s.push_run_m:
                # Too close to the player to get up to push speed: back away first.
                self.enter(BACK, now, 'too close to the player; backing up')
            else:
                # Near the line, it pushes from where it is (a shorter, gentler push).
                self.carry_from = pose[:2]
                self.enter(CARRY, now, f'carrying the ball, {self.describe(pose)}')
            return Command()
        speed = clamp(self.s.turn_gain * abs(bearing), self.s.turn_min_rad_s,
                      self.s.turn_max_rad_s)
        return Command(w=math.copysign(speed, bearing))

    def carry(self, now, pose):
        bearing = self.bearing(pose)
        if abs(bearing) > math.radians(self.s.realign_deg):
            self.enter(TURN, now, 'player too far off to the side')
            return Command()
        remaining = self.to_release(pose)
        if remaining <= 0 and math.dist(pose[:2], self.carry_from) >= self.s.min_push_m:
            self.enter(RELEASE, now, f'releasing, {self.describe(pose)}')
            return Command(v=self.s.push_speed_m_s, arm='open')
        v = self.s.push_speed_m_s
        if remaining > self.s.push_run_m:
            # Carry fast, but slow down in time to be at push speed for the push run.
            slow_to_push = math.sqrt(self.s.push_speed_m_s ** 2
                                     + 2 * self.s.decel_m_s2 * (remaining - self.s.push_run_m))
            v = min(self.s.carry_speed_m_s, slow_to_push)
        # Steer while the release point is ahead; straight (gyro heading hold) for the push.
        w = 0.
        if remaining > self.s.push_run_m / 2:
            w = clamp(self.s.turn_gain * bearing, -self.s.turn_max_rad_s, self.s.turn_max_rad_s)
        return Command(v=v, w=w)

    # ---- helpers ------------------------------------------------------------
    def to_player_release(self, pose):
        """Distance left to drive before the arm opens, counting only the player."""
        x, y = from_odom(self.player, pose)
        return math.hypot(x, y) - self.s.mouth_x_m - self.s.release_m

    def to_release(self, pose):
        """Distance left to drive before the arm opens: release_m short of the player, or
        sooner if the robot would otherwise come to rest past release_line_x_m."""
        to_player = self.to_player_release(pose)
        heading_x = math.cos(pose[2])       # how much of each metre driven goes along odom x
        if math.isinf(self.s.release_line_x_m) or heading_x < .1:
            return to_player
        push = self.s.push_speed_m_s
        stopping = push * self.s.release_s + push ** 2 / (2 * self.s.decel_m_s2)
        to_line = (self.s.release_line_x_m - pose[0]) / heading_x - stopping
        return min(to_player, to_line)

    def bearing(self, pose):
        x, y = from_odom(self.player, pose)
        return math.atan2(y, x)

    def describe(self, pose):
        x, y = from_odom(self.player, pose)
        return f'player {math.hypot(x, y):.2f} m, {math.degrees(math.atan2(y, x)):+.0f} deg'

    def enter(self, state, now, reason):
        self.state, self.since, self.reason = state, now, reason
