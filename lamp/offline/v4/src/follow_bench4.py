"""Repeatable walking-target input for the explicit hardware follow check."""
import math
from scenes import AXIS
from trajectory4 import LOOK


class WalkingTarget:
    source='generated_bench'

    def __init__(self):
        self.start=None
        self.stamp=None
        self.last={}

    def world_position(self,elapsed,pan):
        if 17.<=elapsed<18.6:
            return None
        fade=max(0.,min(1.,(55.-elapsed)/4.))
        return LOOK[0]+145.*fade*math.sin(.75*max(0.,elapsed-.5))

    def frame(self,t,pan):
        if self.start is None:
            self.start=t
        if self.stamp is not None and t-self.stamp<.055:
            return self.last
        self.stamp=t
        world=self.world_position(t-self.start,pan)
        if world is None:
            self.last=dict(stamp=t,valid=False)
        else:
            dx=1.28*(pan-world)
            norm=sum(v*v for v in AXIS)
            point=[.5+dx*v/(norm*w) for v,w in zip(AXIS,(640,360))]
            self.last=dict(stamp=t,valid=True,count=5,rotation=270,kind='shoulders',
                           point=point,confidence=.92)
        return self.last


class ExpressionTarget(WalkingTarget):
    source='generated_expressions'

    def __init__(self):
        super().__init__()
        self.return_pan=None

    def world_position(self,elapsed,pan):
        if elapsed<13.:
            return LOOK[0]
        if elapsed<27.:
            return LOOK[0]+110.*math.sin(.72*(elapsed-13.))
        if elapsed<36.:
            return None
        if self.return_pan is None:
            self.return_pan=pan
        return self.return_pan
