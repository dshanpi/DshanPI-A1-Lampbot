"""Pan-only velocity damping in encoder ticks, at the 50 Hz control rate."""
from lamp_arm import clamp,LOW,HIGH
class PanDamping:
    def __init__(self,gain=.034):
        self.gain=gain
        self.reset()
    def reset(self):
        self.stamp=self.pos=self.path=None
        self.speed=self.demand=self.offset=0.
    def step(self,a,t,path):
        dt=t-self.stamp if self.stamp is not None else 0
        pos=a.pos[0]
        old=a.goal[0]
        if .012<=dt<=.035 and abs(pos-self.pos)<=6 and abs(path-self.path)<=3.1:
            # Measured, directional rate. Reject quantization at rest.
            self.speed+=.75*((pos-self.pos)/dt-self.speed)
            self.demand+=.44*((path-self.path)/dt-self.demand)
            fade=clamp((abs(self.demand)-4.)/14.,0.,1.)
            correction=clamp(self.gain*(self.demand-self.speed),-3.,3.)*fade
            self.offset+=clamp(correction-self.offset,-1.9,1.9)
        else:
            self.speed=self.demand=self.offset=0.
        self.stamp,self.pos,self.path=t,pos,path
        q=clamp(round(path+self.offset),old-3,old+3)
        if abs(q-pos)>17:q=clamp(round(path),old-3,old+3)
        return clamp(q,LOW,HIGH)

class PanCompliance:
    """Soften the horizontal position loop only during planned travel.
    The low-pass lag estimate removes static error. Never integrate offsets
    into the trajectory or advance through a hold.
    """
    def __init__(self,gain=.98,tau=.016):
        self.gain=gain
        self.tau=tau
        self.reset()
    def reset(self):
        self.stamp=self.path=self.lag=None
        self.demand=self.offset=0.
    def step(self,a,t,path):
        dt=t-self.stamp if self.stamp is not None else 0.
        old=a.goal[0]
        pos=a.pos[0]
        gap=pos-path
        if (.012<=dt<=.035 and abs(path-self.path)<=3.1 and abs(pos-old)<15
            and abs(a.feedback[0][0]-old)<8 and not a.hold):
            self.demand+=.42*((path-self.path)/dt-self.demand)
            self.lag+=dt/(dt+.18)*(gap-self.lag)
            fade=clamp((abs(self.demand)-5.)/20.,0.,1.)
            target=clamp(self.gain*(gap-self.lag),-2.,2.)*fade
            self.offset+=dt/(dt+self.tau)*(target-self.offset)
        else:
            self.lag=gap
            self.demand=self.offset=0.
        self.stamp,self.path=t,path
        q=clamp(round(path+self.offset),old-3,old+3)
        if abs(q-pos)>17:q=clamp(round(path),old-3,old+3)
        return clamp(q,LOW,HIGH)
