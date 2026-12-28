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

    def frame(self,t,pan,pitch=None):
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


class MovingFace:
    """Synthetic face at a known world bearing, projected from both encoders."""
    source='generated_moving_face'
    pitch_amplitude=70.

    def __init__(self):
        self.start=None
        self.frame_number=-1
        self.last={}

    def frame(self,t,pan,pitch):
        if self.start is None:
            self.start=t
        frame=int((t-self.start)*15)
        if frame==self.frame_number:
            return self.last
        self.frame_number=frame
        elapsed=frame/15
        moving=max(0.,elapsed-3.)
        fade=max(0.,min(1.,(55.-elapsed)/4.))
        radians=math.tau/4096
        yaw=(LOOK[0]-pan+125*fade*math.sin(.68*moving))*radians
        self.pitch_signal=self.pitch_amplitude*fade*math.sin(.67*moving)
        elevation=self.pitch_signal*radians
        tilt=(pitch-LOOK[3])*radians
        forward=math.cos(elevation)*math.cos(yaw)
        down=math.sin(elevation)
        depth=forward*math.cos(tilt)+down*math.sin(tilt)
        scale=1.28/(radians*depth)
        x=-math.cos(elevation)*math.sin(yaw)*scale
        y=(down*math.cos(tilt)-forward*math.sin(tilt))*scale
        nose=[.5+(x*AXIS[0]+y*AXIS[1])/640,.5+(x*AXIS[1]-y*AXIS[0])/360]
        self.last=dict(stamp=t,valid=True,count=5,rotation=270,kind='nose',point=nose,
                       confidence=.95,nose=nose,nose_score=.95)
        return self.last


class ShortPitchFace(MovingFace):
    source='generated_short_pitch'
    pitch_amplitude=8.
