"""One taught cycle on an energized lamp. Read position, not target, for arrival."""
from lamp_arm import guard, within, clamp, pack
from pan_damping import PanCompliance
from taught_flow import Routine, at_look, at_desk, transition
from motion import envelope
from servo import SceneSpeeds
from center_follow import CenterFollow, CENTER_BAND

def segment_caps(source,dest,rate):
    # Match each servo's embedded ramp to its share of the path. Fixed high
    # speeds on the short axes cause repeated catch-up and stop.
    span=max(1,max(abs(v-u) for u,v in zip(source,dest)))
    return SceneSpeeds({i:min(top,max(22,round(1.86*rate*abs(v-u)/span)))
        for i,(u,v,top) in enumerate(zip(source,dest,(125,74,74,110,35)),1)})

def pan_progress(u,delta,span,phase):
    # Group just the very small return yaw into one eased movement near
    # mid-arc. Keep lift, search and the other four axes on the taught line.
    if phase!='read' or not 0<delta<=80 or span<300:return u
    width=clamp(1.875*delta/float(span)*1.65,.21,.90)
    x=clamp((u-.5)/width+.5,0.,1.)
    return x*x*x*(10.+x*(-15.+6.*x))

def desk_hold(a):
    ref=[2080,1744,2044,3171,2592]
    return (within(a.pos) and within(a.goal) and max(abs(x-y) for x,y in zip(a.pos,ref))<=22
            and -12<=a.pos[2]-a.goal[2]<=60 and a.current_load[2]<490
            and a.torque==[1]*5+[0] and not a.hold
            and max(abs(a.pos[i]-a.goal[i]) for i in (0,1,3,4))<=18)

def held_transition(a):
    return (transition(a.goal) and within(a.pos) and all(abs(x-y)<=m for x,y,m in zip(
        a.pos,a.goal,(16,32,60,28,14))) and all(x<=m for x,m in zip(
        a.current_load,(140,260,490,240,130))) and a.torque==[1]*5+[0] and not a.hold)

def supported(a):
    return (a.torque==[1]*5+[0] and a.runtime_caps==dict.fromkeys(range(1,7),900)
            and within(a.pos) and within(a.goal) and not a.hold
            and 0<min(a.temp)<=max(a.temp)<42)

def tracking_hold(a):
    from center_follow import LEFT,RIGHT
    return (within(a.pos) and within(a.goal)
        and all(RIGHT<=p[0]<=LEFT and all(abs(x-y)<=d for x,y,d in zip(
            p[1:],(1499,2180,2668,2592),(35,52,35,12))) for p in (a.pos,a.goal))
        and a.torque==[1]*5+[0] and not a.hold
        and all(abs(x-y)<=m for x,y,m in zip(a.pos,a.goal,(12,27,55,27,10)))
        and all(v<=m for v,m in zip(a.current_load,(130,205,425,200,100))))

def return_hold(a):
    # After the short yaw has already settled, the wrist can still be
    # descending. Check that segment separately from the straight lift line.
    g=a.goal
    u=(3171-g[3])/503.
    return (supported(a) and 0<=u<=.46 and min(a.volts)>=4.9 and max(a.temp)<38
        and abs(g[0]-2080)<=9 and abs(a.pos[0]-2080)<=12
        and abs(g[1]-(1744-245*u))<=12 and abs(g[2]-(2006+134*u))<=15
        and abs(g[4]-2592)<=5 and 15<=a.pos[2]-g[2]<=55
        and all(abs(a.pos[k]-g[k])<=14 for k in (0,1,3,4))
        and all(x<=m for x,m in zip(a.current_load,(100,150,390,140,80)))
        and len(a.feedback)==5 and all(r[0]==q and r[4:]==[0,0] for r,q in zip(a.feedback,g)))

class LoadedCycle(Routine):
    finishing=False
    resuming=False
    def __init__(self,c,t,tracker,measure):
        super().__init__(c,t,tracker,measure)
        a=self.a
        guard(supported(a) and min(a.volts)>=4.9 and (max(a.temp)<40 or (max(a.temp)==40 and t-getattr(a,'desk_verified',-1000)<90 and desk_hold(a))),'承重状态需复核')
        guard(self.finishing and return_hold(a) or self.resuming and tracking_hold(a) or at_look(a.pos) or at_desk(a.pos) or held_transition(a),'需从示教看人或照明位开始')
        a.coordinated=True
        a.elbow_window=80
        # Keep the two recorded *search* endpoints. Tracking uses the distinct
        # left and right limits recorded during manual range calibration.
        self.follow=CenterFollow()
        self.pan_filter=PanCompliance()
        self.center_since=None
        self.end=t+190
        self.follow_seconds=12
        self.first_lock=None
        self.initial=True
        self.reached=False
        self.desk_cmd=self.desk[:]
        self.look_cmd=self.look[:]
        # Previous loaded look feedback ended at [2212,1503,2177,2668]
        # with commands [2217,1483,2164,2651]. Move most of the observed
        # steady trim into the smooth arc. Keep the taught pose unchanged.
        if getattr(a,'feedback',None) and not self.resuming and not self.finishing:
            self.look_cmd[1:4]=[1485,2160,2655]
        else:
            self.look_cmd[2]-=40
        self.desk_cmd[2]-=38
        if self.finishing:
            self.initial=False
            self.go(t,'read',self.desk_cmd)
            return
        if self.resuming:
            guard(tracking_hold(a),'跟随姿势已改变')
            c.queue=[]
            c.wake_at=t
            self.set_pan_ramp(True)
            c.phase='waiting_person'
            c.arrived=c.search_at=t
            self.search_leg=1
            return
        if held_transition(a) and at_look(a.pos) and not desk_hold(a) and abs(a.pos[3]-self.look[3])>40:
            # Continue the remaining lift from its measured, stationary endpoint.
            self.initial=False
            self.go(t,'look',self.look_cmd)
        elif at_look(a.pos) or (held_transition(a) and not desk_hold(a) and abs(a.pos[3]-self.desk[3])>65):
            self.go(t,'prepare',self.desk_cmd)
            c.wake_at=None
        else:self.begin(t)

    def set_pan_ramp(self,enabled):
        # STS RAM only. Keep target position, time, caps and torque intact.
        # Change only while the internal reference has settled.
        a=self.a
        if not hasattr(a,'pan_acc') or a.pan_acc not in (3,20):return
        target=20 if enabled else 3
        if a.pan_acc==target:return
        if (a.expected or a.hold or a.feedback[0][0]!=a.goal[0] or a.feedback[0][4:]
                !=[0,0] or abs(a.pos[0]-a.goal[0])>9):return
        from lamp_arm import read
        current=read(a.fd,1,41,7)
        guard(current and current[0]==a.pan_acc and current[1:3]==pack(a.goal[0])
              and current[3:5]==pack(0),'底座目标变化')
        a.put(1,41,bytes([target])+current[1:])
        a.pan_acc=target

    def begin(self,t):
        self.initial=False
        self.c.phase='waking'
        self.c.wake_at=t
        self.c.arrived=t
        self.c.queue=[]
        self.c.reason=''

    def go(self,t,name,p):
        if name=='peek_left':self.set_pan_ramp(True)
        if name=='look':p=self.look_cmd
        if name=='read':p=self.desk_cmd
        super().go(t,name,p)
        self.pan_filter.reset()
        self.source=self.a.goal[:]
        self.span=max(abs(x-y) for x,y in zip(self.source,p))
        self.rate=69. if name.startswith('peek') or name=='front' else 60.
        self.speeds=segment_caps(self.source,p,self.rate)
        if name.startswith('peek') or name=='front':self.speeds[1]=110
        if name=='read' and 0<abs(p[0]-self.source[0])<=80 and self.span>=300:
            self.speeds[1]=70
        self.started=self.last=t
        self.clock=0.
        self.scale=1.
        self.lag_filter=0.
        self.quiet_until=None
        self.trim_direction=[0]*5
        self.rest=None
        self.anchors=self.a.pos[:]
        self.progress=[t]*5
        self.trim=t
        self.bound=t+self.span/38+6
        self.trimmed=False

    def step_motion(self,t):
        c,a=self.c,self.a
        dest=c.queue[0]
        phase=c.phase[3:]
        guard(t<self.bound,'轨迹进度超时 '+phase)
        dt=clamp(t-self.last,0,.029)
        self.last=t
        limits=[24,42,76,40,23]
        delta=[abs(x-y) for x,y in zip(a.goal,a.pos)]
        for k in range(5):
            if abs(a.pos[k]-self.anchors[k])>=3:
                self.anchors[k]=a.pos[k]
                self.progress[k]=t
            if abs(self.source[k]-dest[k])>=28 and delta[k]>[18,34,62,32,20][k]:
                guard(t-self.progress[k]<.95,('关节未持续前进',k+1,a.pos,a.goal))
            else:
                # Time only actual lag, not the rest and acceleration before it.
                self.progress[k]=t
        if a.goal!=dest:
            want=clamp(min((hi-d)/7 for hi,d in zip(limits,delta)),0,1)
            if getattr(a,'feedback',None):
                lag=max(abs(row[0]-g) for row,g in zip(a.feedback,a.goal))
                # Suppress one-tick quantisation ripple in normal cruise;
                # preserve the immediate stop at the existing lag ceiling.
                self.lag_filter+=min(1.,dt/.11)*(lag-self.lag_filter)
                if lag>=9:want=min(want,clamp((10-lag)/5,0.,1.))
                else:want=min(want,clamp((10-self.lag_filter)/5,0.,1.))
            # Throttle sustained lag, without feeding every one-tick fluctuation
            # in the internal reference straight into the path speed.
            self.scale+=clamp((want-self.scale)*min(1.,dt*9),-dt*7,dt*1.65)
            elapsed=self.clock+dt*self.scale
            u=envelope(elapsed,self.span,self.rate)
            q=[round(x+(y-x)*u) for x,y in zip(self.source,dest)]
            yaw=dest[0]-self.source[0]
            pan=self.source[0]+yaw*pan_progress(u,abs(yaw),self.span,phase)
            q[0]=round(pan)
            if (getattr(a,'pan_acc',None)==20 and (phase.startswith('peek') or phase=='front')
                and self.source[1:]==dest[1:]):
                q[0]=clamp(self.pan_filter.step(a,t,pan),min(self.source[0],dest[0]),max(self.source[0],dest[0]))
                if yaw>0 and pan<dest[0]-.5:q[0]=min(q[0],dest[0]-1)
                if yaw<0 and pan>dest[0]+.5:q[0]=max(q[0],dest[0]+1)
            if q!=a.goal:
                a.step(q,3,self.speeds)
            if q==a.goal:self.clock=elapsed
            return
        if self.rest is None:self.rest=t
        if t-self.rest<.20:return
        if phase in ('prepare','look','read'):
            ref=self.look if phase=='look' else self.desk
            # Trim the steady tracking offset slowly. Never copy the motor
            # command back over the taught encoder coordinates.
            residual=[x-y for x,y in zip(ref,a.pos)]
            if t-self.rest<2.35 and t>=self.trim and max(map(abs,residual))>7:
                # Wait for the arm to settle and reject alternating trim
                # signs caused by backlash or encoder noise.
                if self.quiet_until is None:
                    self.quiet_until=t+.12
                    return
                if t<self.quiet_until:return
                q=a.goal[:]
                for k,e in enumerate(residual):
                    direction=1 if e>0 else -1
                    if abs(e)>7 and self.trim_direction[k] in (0,direction):
                        val=q[k]+direction
                        if abs(val-ref[k])<=[12,27,62,27,10][k] and abs(val-a.pos[k])<limits[k]:
                            q[k]=val
                            self.trim_direction[k]=direction
                if q!=a.goal and within(q):
                    a.step(q,1,{1:40,2:40,3:40,4:40,5:32})
                    dest[:]=a.goal
                    self.trim=t+.045
                    self.trimmed=True
                    return
            if t-self.trim<.16:return
            guard(max(map(abs,residual))<=22,('示教位置未到达',phase,residual))
            if phase=='prepare':self.desk_cmd=a.goal[:]
        else:
            guard(abs(a.pos[0]-dest[0])<=22 and abs(a.pos[3]-dest[3])<=24,'转向或点头未到位')
        c.queue=[]
        c.segment=c.rest=None
        c.phase=phase
        c.arrived=t
        if phase=='prepare':self.begin(t)
        if phase=='read':
            self.set_pan_ramp(False)
            self.reached=True
            c.reason='已回示教桌面照明位，五轴保持扭矩'

    def return_home(self,t):
        if abs(self.a.goal[0]-self.desk[0])>160:self.pan(t,'front',self.look[0])
        else:self.go(t,'read',self.desk_cmd)

    def acquire(self,t):
        # Carry the scan speed through acquisition, then brake into the
        # measured target. Do not carry motion across a sensor pause.
        scan=0.
        if self.c.queue and self.c.phase.startswith('to_peek') and t-self.last<.06:
            lo=max(0.,self.clock-.04)
            du=envelope(self.clock,self.span,self.rate)-envelope(lo,self.span,self.rate)
            scan=(self.c.queue[0][0]-self.source[0])*du*self.scale/.04
        if not super().acquire(t):return False
        if self.first_lock is None:self.first_lock=t
        self.follow.reset()
        self.follow.request=self.follow.velocity=clamp(scan,-68.,68.)
        self.center_since=None
        for stamp,key,raw in self.recent[-3:]:
            self.follow.see(t,stamp,(key,raw))
        return True

    def pause_clock(self,t):
        self.last=t
        self.scale=0.
        self.follow.stop_motion()
        self.pan_filter.reset()

    def tick(self,t,d):
        if self.c.phase=='read':return
        guard(supported(self.a),'承重或位置反馈异常')
        self.follow.record(t,self.a.pos[0])
        c=self.c
        if c.phase=='waiting_person':
            self.observe(t,d)
            if not self.acquire(t) and t-c.arrived>12:self.return_home(t)
            return
        if c.phase in ('look','to_peek_left','to_peek_right','to_peek_back'):
            # If a person is already visible, brake early instead of forcing a
            # sweep before responding. Only lock on fresh, repeated detections.
            self.observe(t,d)
            if c.phase!='look' and self.acquire(t):return
        if c.phase=='notice':
            self.observe(t,d)
            # Wait out occlusions. With live video and no usable pose,
            # search once towards the taught center, never past it.
            if self.follow_seconds>12 and self.first_lock is not None and t-self.last_hit>1.35:
                self.center_since=None
                remaining=min(self.first_lock+self.follow_seconds,self.end-45)-t
                if remaining<=0:
                    self.follow.stop_motion()
                    self.return_home(t)
                elif (t-self.last_hit>=2.4 and 0<=t-d.get('stamp',-1)<.30
                      and not self.a.hold and (remaining>2. or self.follow.recentering)):
                    self.follow.recenter(c,t,remaining)
                else:
                    self.follow.stop_motion()
                    self.follow.recentering=False
                return
            if 1.35<t-self.last_hit<(4. if self.resuming else 2.4):
                self.follow.stop_motion()
                self.center_since=None
                return
            if t-self.last_hit>1.35:
                # Reuse the taught loss/reacquisition path without consuming a
                # second frame or treating a stale detection as a greeting.
                super().tick(t,d)
                return
            self.follow.act(c,d,t,self.measure)
            age=t-self.last_hit
            if age<.35 and self.follow.raw is not None and abs(self.follow.raw)<=CENTER_BAND:
                if self.center_since is None:self.center_since=t
            else:self.center_since=None
            elapsed=t-(self.first_lock if self.first_lock is not None and self.follow_seconds>12 else c.arrived)
            centered=self.center_since is not None and t-self.center_since>=1.1
            if elapsed>=self.follow_seconds and (centered or elapsed>=self.follow_seconds+9) and age<.35 and len(self.recent)>=3:
                c.greet_at=t
                self.top=self.a.goal[:]
                self.nod(t)
            elif elapsed>=self.follow_seconds+11 or t>=self.end-45:self.return_home(t)
            return
        super().tick(t,d)


class ContinueFollow(LoadedCycle):
    # Only selected by a new command in a stationary, reviewed session.
    resuming=True
    def valid_start(self,p):
        return p==self.a.goal and tracking_hold(self.a)

class FinishDesk(LoadedCycle):
    finishing=True
    def valid_start(self,p):
        return p==self.a.goal and return_hold(self.a)
