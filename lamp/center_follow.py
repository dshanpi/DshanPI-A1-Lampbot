"""50 Hz horizontal visual servo. Camera timestamps use the board's monotonic clock."""
import math
from collections import deque
from lamp_arm import RANGE,clamp
from servo import SceneSpeeds
from pan_damping import PanCompliance

RIGHT=RANGE['ticks']['right']
LEFT=RANGE['ticks']['left']
CENTER_BAND=16.0
# Approx. 1.35 from the last real shoulder trace, with some margin for distance.
GAIN=1.28
# Output is pan speed (encoder ticks/s). Screen position and rate are in
# pixels and pixels/s on the calibrated horizontal axis.
KP,KD=1.28,.30
MAX_V,MAX_A,MAX_J=68.,112.,650.

def s_curve(v,a,want,dt,vmax=MAX_V,amax=MAX_A,jmax=MAX_J):
    # Online jerk-limited velocity ramp. Leave enough speed difference to
    # taper acceleration back to zero even if the target changes every frame.
    if dt<=0:return v,a
    gap=clamp(want,-vmax,vmax)-v
    dj=jmax*dt
    braking=math.sqrt(2*jmax*abs(gap)+dj*dj)-dj
    limit=min(amax,braking)
    next_a=a+clamp(clamp(9.*gap,-limit,limit)-a,-dj,dj)
    next_v=v+.5*(a+next_a)*dt
    return clamp(next_v,-vmax,vmax),next_a


class CenterFollow:
    max_speed=MAX_V
    def __init__(self):
        self.history=deque(maxlen=48)
        self.reset()
    def reset(self):
        self.key=None
        self.request=0.
        self.stamp=self.received=self.last=None
        self.err=None
        self.raw=None
        self.goal_at_frame=None
        self.velocity=self.acceleration=self.fraction=0.
        self.hit_count=self.center_count=0
        self.locked=False
        self.error_rate=0.
        self.p_term=self.d_term=0.
        self.previous_pos=None
        self.anchor=None
        self.samples=[]
        self.travel=0
        self.servo_filter=PanCompliance()
        self.recentering=False
        self.return_travel=0
        self.drift=0.
    def record(self,t,pan):
        self.history.append((t,pan))
    def pan_at(self,t):
        if not self.history:return None
        prev=self.history[0]
        for pt in self.history:
            if pt[0]>t:
                if prev==pt:return prev[1]
                alpha=clamp((t-prev[0])/(pt[0]-prev[0]),0.,1.)
                return prev[1]+(pt[1]-prev[1])*alpha
            prev=pt
        return prev[1]
    def see(self,t,stamp,pair):
        if pair is None or self.stamp==stamp or t-stamp>.4 or stamp>t:return
        if self.stamp is not None and stamp<self.stamp:return
        key,raw=pair
        pan=self.pan_at(stamp)
        if pan is None:return
        if self.key!=key or self.stamp is None or stamp-self.stamp>.48:
            self.err=None
            self.hit_count=0
            self.anchor=None
            self.drift=0.
        if self.err is None:
            self.err=raw
        else:
            # Presence.pt uses 0.7 old + 0.3 new. Compare the detection to
            # the same weighted history of encoder positions at capture time.
            # A nose reported directly by the detector is unsmoothed.
            if key[0]=='shoulders':
                pan=.7*self.goal_at_frame+.3*pan
            predicted=self.err+GAIN*(pan-self.goal_at_frame)
            if abs(raw-predicted)>78:
                self.hit_count=0
                self.anchor=None
                self.err=raw
                self.drift=0.
            else:
                # Reject one-pixel noise and estimate motion in the room, not
                # motion of the subject in the image caused by our own pan.
                delta=raw-self.raw-GAIN*(pan-self.goal_at_frame)
                sample=clamp(delta/max(.07,stamp-self.stamp),-92.,92.)
                blend=1.-math.exp(-(stamp-self.stamp)/.30)
                self.drift+=blend*(sample-self.drift)
                self.err=predicted+.60*(raw-predicted)
        self.goal_at_frame=pan
        self.raw=raw
        self.stamp=stamp
        self.received=t
        self.key=key
        self.hit_count+=1
        self.samples.append((round(t,3),round(raw,2),round(pan,1)))
        if abs(raw)<=CENTER_BAND:self.center_count+=1
        if self.anchor is None or abs(raw)<self.anchor[1]:self.anchor=(pan,abs(raw))
        # Stop chasing a mismatched target if the signed correction diverges.
        if abs(pan-self.anchor[0])>78 and abs(raw)>self.anchor[1]+60:
            self.hit_count=0
            self.anchor=None
    def stop_motion(self):
        self.servo_filter.reset()
        self.velocity=self.acceleration=self.fraction=0.
        self.last=None
        self.request=0.
        self.drift=self.error_rate=self.p_term=self.d_term=0.
        self.previous_pos=None

    def drive(self,a,t):
        if self.last is not None and t-self.last>.080:self.stop_motion()
        dt=0 if self.last is None else clamp(t-self.last,0.,.026)
        self.last=t
        pos,goal=a.pos[0],a.goal[0]
        age=1 if self.stamp is None else t-self.stamp
        fresh=age<=.39 and self.received is not None and t-self.received<.24 and self.hit_count>=2
        desired=0.
        self.p_term=self.d_term=0.
        if fresh:
            # Differentiate in the current camera frame. Drift estimates
            # target motion with the old camera motion subtracted. Add the
            # measured pan rate once to get d(error)/dt. No setpoint kick.
            if dt>0 and self.previous_pos is not None:
                pan_rate=clamp((pos-self.previous_pos)/dt,-150.,150.)
                slope=self.drift+GAIN*pan_rate
                self.error_rate+=(1.-math.exp(-dt/.125))*(slope-self.error_rate)
            projected=self.err+GAIN*(goal-self.goal_at_frame)
            lead=math.copysign(max(0.,abs(self.drift)-8),self.drift)
            if self.hit_count>=3:projected+=clamp(lead*(age+.78),-34.,34.)
            self.p_term=-KP*projected
            self.d_term=clamp(-KD*self.error_rate,-17.,17.)
            self.locked=abs(projected)<(11 if self.locked else 5)
            if not self.locked:
                desired=clamp(self.p_term+self.d_term,-self.max_speed,self.max_speed)
        else:
            self.error_rate=0.
        self.previous_pos=pos
        if age>=.42:
            self.stop_motion()
            return goal
        return self._ramp(a,dt,desired,fresh and not self.locked)

    def recenter_goal(self,a,t,remaining):
        # Independent, inward-only search. No predicted person position.
        if self.last is not None and t-self.last>.080:self.stop_motion()
        dt=0. if self.last is None else clamp(t-self.last,0.,.026)
        self.last=t
        center=RANGE['ticks']['center']
        delta=center-a.goal[0]
        self.recentering=True
        self.previous_pos=a.pos[0]
        self.locked=False
        self.p_term=self.d_term=0.
        desired=clamp(1.45*delta,-46.,46.) if remaining>1.15 and abs(delta)>2 else 0.
        q=self._ramp(a,dt,desired,desired!=0)
        return clamp(q,min(a.goal[0],center),max(a.goal[0],center))

    def recenter(self,c,t,remaining):
        a=c.a
        q=self.recenter_goal(a,t,remaining)
        before=a.goal[0]
        self._send(c,t,q)
        self.return_travel+=abs(a.goal[0]-before)

    def _ramp(self,a,dt,desired,apply):
        pos,goal=a.pos[0],a.goal[0]
        # Smooth change of speed and direction, slowing down before either edge.
        distance=(LEFT-goal if desired>0 else goal-RIGHT)
        vmax=min(math.sqrt(2*115*max(0,distance)),distance*4.)
        desired=clamp(desired,-vmax,vmax)
        lag=abs(pos-goal)
        ref=getattr(a,'feedback',None)
        internal=abs(ref[0][0]-goal) if ref else 0
        # Apply a speed ceiling instead of multiplying the requested speed
        # by noisy encoder lag. Soft braking precedes the hard lag guard.
        allowed=68.*clamp(min((22-lag)/6,(13-internal)/4),0.,1.)
        desired=clamp(desired,-allowed,allowed)
        # A frame can move the measured target in one jump. Interpolate
        # the demand on the servo clock and brake promptly on missing data.
        # Settle velocity changes over several servo frames. Rate changes
        # near centre are damped more strongly than a deliberate large move.
        tau=.080 if abs(desired)<34 and self.velocity*desired>0 else .045
        if not apply:
            self.request=0.
        else:
            self.request+=(1.-math.exp(-dt/tau))*(desired-self.request)
        bound=min(allowed,vmax)
        demand=clamp(self.request,-bound,bound)
        self.velocity,self.acceleration=s_curve(self.velocity,self.acceleration,demand,dt)
        self.fraction+=self.velocity*dt
        step=clamp(round(self.fraction),-3,3)
        self.fraction-=step
        if getattr(a,'pan_acc',None)==20 and not a.hold and lag<15 and internal<8:
            path=self.servo_filter.path
            if path is None or abs(path-goal)>3:path=goal
            path=clamp(path+self.velocity*dt,RIGHT,LEFT)
            v=self.servo_filter.step(a,self.last,path)
            self.fraction=0.
        else:
            self.servo_filter.reset()
            v=clamp(goal+step,RIGHT,LEFT)
        if v in (LEFT,RIGHT) or abs(v-pos)>23 or internal>=13:
            self.velocity=self.acceleration=self.fraction=0.
            if abs(v-pos)>23 or internal>=13:return goal
        return v
    def act(self,c,d,t,measure):
        a=c.a
        self.recentering=False
        self.see(t,d.get('stamp',0),measure(d,t,True))
        v=self.drive(a,t)
        c.tracker.err=self.err
        if self.raw is not None:
            c.best_error=min(c.best_error,abs(self.raw))
        self._send(c,t,v)
    def _send(self,c,t,v):
        a=c.a
        if v!=a.goal[0] and not a.hold:
            prev=a.goal[0]
            a.step([v,*a.goal[1:]],3,SceneSpeeds({1:110}))
            if a.goal[0]!=prev:
                self.travel+=abs(a.goal[0]-prev)
                c.pan_steps+=1
                c.last_pan=t
    def report(self):
        return dict(control='PD-S3.3',recentering=self.recentering,return_travel=self.return_travel,p=round(self.p_term,2),d=round(self.d_term,2),
                    acceleration=round(self.acceleration,2),raw_error=self.raw,velocity=round(self.velocity,2),frames=len(self.samples),
                    center_frames=self.center_count,travel=self.travel,limits=[RIGHT,LEFT])
