"""Short-lived image-space tracks; missed frames never become measurements."""
from dataclasses import dataclass
import math

from .detector import Candidate


@dataclass
class Track:
    id: str
    ball: Candidate
    last: float
    hits: int = 1


class Tracker:
    def __init__(self, retention=.25, alpha=.65):
        self.retention = retention
        self.alpha = alpha
        self.tracks = []
        self.next_id = 0
        self.previous = None

    def update(self, balls, stamp):
        """Match detections to tracks.

        Returns (fresh, retained): fresh is a list of (track, detection) for
        this frame; retained is confirmed tracks that were not seen this frame.
        """
        if self.previous is not None and stamp <= self.previous:
            self.tracks.clear()     # time went backwards; start over
        self.previous = stamp
        self.tracks = [t for t in self.tracks if stamp - t.last <= self.retention]

        # Every track/detection pair that is close enough and similar in size.
        pairs = []
        for i, track in enumerate(self.tracks):
            old = track.ball
            gate = max(20., 1.5 * max(old.width, old.height))
            for j, ball in enumerate(balls):
                distance = math.hypot(ball.x - old.x, ball.y - old.y)
                ratio = max(ball.width / old.width, old.width / ball.width,
                            ball.height / old.height, old.height / ball.height)
                if distance <= gate and ratio <= 2.:
                    pairs.append((distance / gate, i, j))

        # Greedy: closest pairs first.
        used_tracks, used_balls = set(), set()
        fresh = []
        for _, i, j in sorted(pairs):
            if i in used_tracks or j in used_balls:
                continue
            used_tracks.add(i)
            used_balls.add(j)
            track, ball = self.tracks[i], balls[j]
            a = self.alpha
            smoothed = (a * getattr(ball, k) + (1 - a) * getattr(track.ball, k)
                        for k in ('x', 'y', 'width', 'height'))
            track.ball = Candidate(*smoothed, ball.score)
            track.last = stamp
            track.hits += 1
            fresh.append((track, ball))

        # Unmatched detections start new tracks.
        for j, ball in enumerate(balls):
            if j in used_balls:
                continue
            self.next_id += 1
            track = Track(str(self.next_id), ball, stamp)
            self.tracks.append(track)
            fresh.append((track, ball))

        retained = [t for t in self.tracks if t.last != stamp and t.hits >= 2]
        return fresh, retained
