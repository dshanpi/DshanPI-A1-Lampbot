"""Repeatable walking-target input for the explicit hardware follow check."""
import math
from scenes import AXIS
from trajectory4 import LOOK


class WalkingTarget:
    def __init__(self):
        self.start=None
        self.stamp=None
        self.last={}

    def frame(self,t,pan):
        if self.start is None:
            self.start=t
        if self.stamp is not None and t-self.stamp<.055:
            return self.last
        self.stamp=t
        elapsed=t-self.start
        # Sweep both directions, disappear once, then settle at centre so
        # the normal greeting and powered return can also be measured.
        if 17.<=elapsed<18.6:
            self.last=dict(stamp=t,valid=False)
        else:
            fade=max(0.,min(1.,(55.-elapsed)/4.))
            world=LOOK[0]+145.*fade*math.sin(.75*max(0.,elapsed-.5))
            dx=1.28*(pan-world)
            norm=sum(v*v for v in AXIS)
            point=[.5+dx*v/(norm*w) for v,w in zip(AXIS,(640,360))]
            self.last=dict(stamp=t,valid=True,count=5,rotation=270,kind='shoulders',
                           point=point,confidence=.92)
        return self.last
