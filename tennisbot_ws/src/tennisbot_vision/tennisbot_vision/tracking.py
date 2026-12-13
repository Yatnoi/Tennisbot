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
        self.retention, self.alpha = retention, alpha
        self.tracks = []
        self.next_id = 0
        self.previous = None

    def update(self, balls, stamp):
        if self.previous is not None and stamp <= self.previous:
            self.tracks.clear()
        self.previous = stamp
        self.tracks = [t for t in self.tracks if stamp-t.last <= self.retention]
        pairs = []
        for i,t in enumerate(self.tracks):
            for j,b in enumerate(balls):
                old=t.ball
                distance=math.hypot(b.x-old.x,b.y-old.y)
                ratio=max(b.width/old.width,old.width/b.width,b.height/old.height,old.height/b.height)
                gate=max(20.,1.5*max(old.width,old.height))
                if distance <= gate and ratio <= 2.:
                    pairs.append((distance/gate,i,j))
        used_i,used_j=set(),set()
        fresh=[]
        for _,i,j in sorted(pairs):
            if i in used_i or j in used_j: continue
            used_i.add(i); used_j.add(j)
            t,b=self.tracks[i],balls[j]
            a=self.alpha
            t.ball=Candidate(*(a*getattr(b,k)+(1-a)*getattr(t.ball,k) for k in ('x','y','width','height')),b.score)
            t.last=stamp; t.hits+=1
            fresh.append((t,b))
        for j,b in enumerate(balls):
            if j in used_j: continue
            self.next_id+=1
            t=Track(str(self.next_id),b,stamp)
            self.tracks.append(t); fresh.append((t,b))
        return fresh, [t for t in self.tracks if t.last != stamp and t.hits>=2]
