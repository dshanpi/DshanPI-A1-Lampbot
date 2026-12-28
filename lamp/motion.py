"""SO101 scene trajectories. Pure planning, no I/O. Units are encoder ticks and seconds."""
from math import cos,sin,pi,sqrt
PERIOD=.04
MAX_RATE=66.0
MAX_SERVO_RATE=74
def envelope(dt,distance,rate=MAX_RATE):
    # Integral of a raised cosine velocity ramp with a constant cruise section.
    if distance<=0:return 1.
    ramp=min(.72,sqrt(distance/110))
    rate=min(rate,distance/ramp)
    end=distance/rate+ramp
    if dt>=end:return 1.
    if dt<=0:return 0.
    if dt> end-ramp:return 1.-envelope(end-dt,distance,rate)
    if dt>=ramp:return rate*(dt-.5*ramp)/distance
    return rate*.5*(dt-ramp*sin(pi*dt/ramp)/pi)/distance

class PathSegment:
    def __init__(self,source,dest,t):
        self.source=tuple(source)
        self.dest=tuple(dest)
        self.span=max(abs(b-a) for a,b in zip(source,dest))
        self.time=t
        self.elapsed=0.
        self.scale=1.
        self.rate=MAX_RATE if self.span>30 else 30.
        # The embedded servo ramp follows the same joint ratios as the arm.
        self.caps={i:min(MAX_SERVO_RATE,max(16,round(1.10*self.rate*abs(x-y)/max(self.span,1))))
                   for i,(x,y) in enumerate(zip(source,dest),1) if x!=y}
    def sample(self,t):
        # Never catch up after a missed cycle by issuing a large move.
        elapsed=self.elapsed+self.scale*max(0.,min(t-self.time,.045))
        u=envelope(elapsed,self.span,self.rate)
        return elapsed,[round(a+(b-a)*u) for a,b in zip(self.source,self.dest)]
    def advance(self,arm,t):
        # Reduce the shared rate before the hardware lag guard trips.
        # A late joint must not leave the others running ahead.
        lag=max(abs(x-y) for x,y in zip(arm.goal,arm.pos))
        desired=max(.30,min(1.,(26-lag)/5.))
        if arm.goal[2]>2650:
            # Slow down progressively before 24 ticks / 215 duty becomes a stop.
            duty=max(getattr(arm,'current_load',[0]))
            desired=min(desired,max(.30,(24-lag)/9.),max(.30,(215-duty)/85.))
        self.scale+=max(-.15,min(.035,desired-self.scale))
        elapsed,cmd=self.sample(t)
        self.time=t
        if max(abs(x-y) for x,y in zip(cmd,arm.goal))>3:
            raise RuntimeError('轨迹偏差，停止追加目标')
        if cmd!=arm.goal:arm.step(cmd,3,self.caps)
        if cmd==arm.goal:self.elapsed=elapsed

class PanFilter:
    """Image observations set a rate, the servo loop integrates it at 25 Hz."""
    def __init__(self):
        self.time=None
        self.residual=0.
        self.speed=0.
    def tick(self,t,err,goal):
        dt=0 if self.time is None else min(.045,max(0.,t-self.time))
        self.time=t
        if err is None:
            self.speed=self.residual=0.
            return goal
        desired=-max(-MAX_RATE,min(MAX_RATE,err*.62))
        self.speed+=max(-dt*135,min(dt*135,desired-self.speed))
        if desired*self.speed<0:
            self.residual=0.
            return goal
        self.residual+=self.speed*dt
        delta=round(self.residual)
        self.residual-=delta
        return goal+delta
