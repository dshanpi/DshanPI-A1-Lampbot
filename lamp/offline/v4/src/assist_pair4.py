"""Use shoulder and pitch wrist to unload the elbow at its unchanged setpoint."""
import time
from collections import deque
from statistics import median

from arrival4 import ArrivalSpeeds
from lamp_arm import guard
from scene4 import Show, elbow_relief_confirmed, health
from trajectory4 import Curve, DESK
from witness4 import WitnessSession


class ShoulderWristAssist(Show):
    # Start by raising the shoulder while tucking the wrist. Gravity and horn
    # mounting determine the actual gradient; test the opposite and crossed
    # directions only after coming back to the original supported setpoints.
    directions = ((1, -1), (-1, 1), (1, 1), (-1, -1))
    excursions = ((28, 40), (48, 68), (72, 96))

    def __init__(self, c, t, source):
        a = c.a
        self.origin = list(source['goals'])
        self.initial_ticks = list(source['ticks'])
        self.initial_load = list(a.current_load)
        self.initial_load[2] = source.get('stall_load', self.initial_load[2])
        guard(a.goal == self.origin and a.witness_verified, 'unverified offload start')
        self.probe = 0
        self.level = 0
        self.returning_home = False
        self.settled = deque(maxlen=12)
        self.recovered = None
        self.entry_observation = True
        self.last_score = (0, 0)
        self.bad_frames = 0
        self.next_probes = deque((i, 0) for i in range(1, len(self.directions)))
        self.neutral_directions = set()
        self.medium_pass = False
        self.support_start = a.pos[:]
        super().__init__(c, t, 'lift-return', 12, False)

    def accepts_extra_start(self, arm):
        return arm.witness_verified and arm.goal == self.origin

    def lift(self, t):
        self.phase('offload_pair', t)
        self.elapsed = 0.
        self.arrival_speeds = None
        self.end_since = t
        self.limit = t + 90.

    def begin(self, t, target):
        self.settled.clear()
        self.bad_frames = 0
        self.end_since = None
        self.entry_observation = False
        self.plan('offload_pair', [(target, 32)], t)
        self.arrival_speeds = ArrivalSpeeds(self.a.goal, t)

    def target(self):
        q = self.origin[:]
        ds, dw = self.excursions[self.level]
        ss, sw = self.directions[self.probe]
        # The original rise calls for shoulder >1440 while the elbow is
        # extended. Leave room for encoder compliance on the lower side.
        q[1] = max(1452, q[1] + ss*ds)
        q[3] += sw*dw
        return q

    def start_probe(self, t):
        self.support_start = self.a.pos[:]
        self.begin(t, self.target())

    def supports_travelled(self):
        # A reported goal alone cannot distinguish a neutral gravity gradient
        # from a shoulder or wrist that failed to move against static friction.
        a = self.a
        for k in (1, 3):
            delta = a.goal[k]-self.origin[k]
            actual = a.pos[k]-self.support_start[k]
            if not delta or actual/delta < .70:
                return False
        return True

    def recovered_sample(self):
        a = self.a
        return elbow_relief_confirmed(self.initial_ticks[2]-a.pos[2],a.pos[2]-self.origin[2],
                                      self.initial_load[2]-a.current_load[2],a.current_load[2])

    def inspect_endpoint(self, t):
        if not self.endpoint_ready(t):
            return
        moved = self.initial_ticks[2]-median(r[1][2] for r in self.settled)
        unloaded = self.initial_load[2]-median(r[2][2] for r in self.settled)
        self.choose_probe(t,moved,unloaded)

    def endpoint_ready(self, t):
        a = self.a
        if self.end_since is None:
            self.end_since = t
        guard(t-self.end_since <= 2.5, 'shoulder/wrist offload did not settle')
        if any(f[0] != g or f[1] or any(f[4:]) for f,g in zip(a.feedback, a.goal)):
            self.settled.clear()
            return
        self.settled.append((t, tuple(a.pos), tuple(a.current_load), self.recovered_sample()))
        if len(self.settled) < 12 or self.settled[-1][0]-self.settled[0][0] < .18:
            return
        stable = all(max(r[1][k] for r in self.settled)-min(r[1][k] for r in self.settled) <= 2
                     for k in range(5))
        if not stable:
            return
        if all(r[3] for r in self.settled):
            self.recovered = dict(origin=self.origin[:], initial_ticks=self.initial_ticks[:],
                                  initial_load=self.initial_load[:], goals=a.goal[:],
                                  ticks=a.pos[:], load=a.current_load[:])
            self.finished = True
            return
        return t-self.end_since >= .60

    def choose_probe(self,t,moved,unloaded):
        if self.entry_observation:
            self.start_probe(t)
        elif self.returning_home:
            if (not self.next_probes and not self.medium_pass and
                    len(self.neutral_directions)==len(self.directions)):
                self.medium_pass = True
                # All four small excursions moved both support axes without
                # adding elbow effort. Try a wider sweep once per direction,
                # first in the two directions which raise the shoulder.
                self.next_probes.extend((i, 1) for i in (0, 2, 1, 3))
            guard(self.next_probes, 'shoulder/wrist motion did not unload elbow')
            self.probe, self.level = self.next_probes.popleft()
            self.last_score = (0, 0)
            self.returning_home = False
            self.start_probe(t)
        else:
            prev_moved, prev_unloaded = self.last_score
            beneficial = (moved >= prev_moved+2 or unloaded >= prev_unloaded+16) and moved >= -1 and unloaded >= -8
            if beneficial and self.level+1 < len(self.excursions):
                self.level += 1
                self.last_score = (moved, unloaded)
                self.begin(t, self.target())
            else:
                if self.level==0 and self.supports_travelled() and -1<=moved<=1 and unloaded>=0:
                    self.neutral_directions.add(self.probe)
                self.returning_home = True
                self.begin(t, self.origin)

    def safety(self, t):
        super().safety(t)
        a = self.a
        guard(all(a.goal[k] == self.origin[k] for k in (0,2,4)), 'passive target changed during offload')

    def advance(self, t, dt, ceiling):
        a = self.a
        guard(t < self.deadline, 'shoulder/wrist path timeout')
        self.arrival_speeds.observe(t, a.goal, a.feedback)
        if not self.returning_home:
            worse = a.current_load[2] >= self.initial_load[2]+24 or a.pos[2] >= self.initial_ticks[2]+3
            self.bad_frames = self.bad_frames+1 if worse else 0
            if self.bad_frames >= 3 and a.goal != self.origin:
                self.returning_home = True
                self.begin(t, self.origin)
                return
        self.advance_curve(t,dt,ceiling)

    def advance_curve(self,t,dt,ceiling):
        if self.elapsed >= self.path.duration:
            self.inspect_endpoint(t)
            return
        # A supply review freezes the path and Show's recovery clock brings
        # the same path back to speed. A delayed cycle never skips setpoints.
        nxt = min(self.path.duration, self.elapsed + dt*ceiling)
        q = self.path.sample(nxt)
        guard(all(q[k] == self.origin[k] for k in (0,2,4)), 'offload packet moves an excluded joint')
        _, velocity = self.path.evaluate(nxt)
        caps = self.arrival_speeds.caps(q, velocity, ceiling, t)
        if self.send(q, caps):
            self.elapsed = nxt

    def run(self, t, frame):
        # Before the first probe there is no curve. Collect a quiet baseline
        # using the same serial scans and independent wrist review as motion.
        super().run(t, frame)
        if self.entry_observation and not self.confirm:
            self.inspect_endpoint(t)


class ForwardAssist(ShoulderWristAssist):
    """Relieve a verified failed shoulder reversal; never command it again."""
    def __init__(self,c,t,source):
        self.support=source.get('assist_support')
        self.next_relief=bool(source.get('assist_next'))
        resumed=source.get('assist_forward')
        self.stage='new_sweep' if self.next_relief else 'resume' if resumed else 'entry'
        self.catch_frames=0
        self.catching_since=None
        self.lag_since_forward=None
        self.high_support=None
        self.gain_window=None
        super().__init__(c,t,source)
        self.path_start=self.origin[:]
        if self.next_relief:
            guard(self.origin[1]<=DESK[1] and self.origin[3]<=DESK[3],
                  'no further taught forward support travel')
            return
        g,p,L=self.support['goals'],self.support['ticks'],self.support['load']
        self.path_start[1]=g[1]
        if resumed:
            earlier=resumed['origin']
            self.path_start=earlier[:]
            self.path_start[1]=g[1]
            guard(self.path_start==resumed['path_start'] and
                  all(self.origin[k]==earlier[k]==g[k] for k in (0,2,4)) and
                  resumed['stage']=='forward', 'missing continuous forward origin')
            self.original_forward=Curve(self.path_start,self.forward_points(),.84)
            self.saved_time=forward_time(self.original_forward,self.origin)
            self.initial_ticks=resumed['initial_ticks'][:]
            self.initial_load=resumed['initial_load'][:]
        else:
            guard(self.origin[1]<g[1]<=c.a.pos[1]+2 and abs(g[1]-p[1])<=12 and
                  all(self.origin[k]==g[k] for k in (0,2,4)) and L[1]<c.a.current_load[1],
                  'shoulder hold does not match previously unloaded support')

    def forward_points(self):
        s,w=self.path_start[1],self.path_start[3]
        points=[]
        for ds,dw in ((50,56),(94,106),(133,176),(173,238),(DESK[1]-s,278)):
            q=self.path_start[:]
            q[1],q[3]=min(DESK[1],s+ds),w+dw
            points.append((q,32))
        return points

    def safety(self,t):
        # The shoulder starts stationary under the verified reverse error.
        # On its way back toward the encoder, this error should decrease.
        health(self.a)
        guard(all(self.a.goal[k]==self.origin[k] for k in (0,2,4)), 'support target drift')

    def recovered_sample(self):
        return self.stage not in ('entry','restore','new_sweep') and super().recovered_sample()

    def waypoints(self,t,stage,pairs):
        self.stage=stage
        self.entry_observation=False
        self.end_since=None
        self.settled.clear()
        self.bad_frames=0
        self.lag_since_forward=None
        points=[]
        for shoulder,wrist in pairs:
            q=self.origin[:]
            q[1],q[3]=shoulder,wrist
            if q!=(points[-1][0] if points else self.a.goal):
                points.append((q,32))
        guard(points,'no further supported shoulder/wrist travel')
        self.plan('offload_pair',points,t)
        self.arrival_speeds=ArrivalSpeeds(self.a.goal,t)

    def choose_probe(self,t,moved,unloaded):
        a=self.a
        s,w=a.goal[1],a.goal[3]
        if self.stage=='new_sweep':
            # Start at THIS stalled setpoint: yaw, elbow and roll may have
            # advanced since the last shoulder/wrist offload. Bring up the
            # shoulder first, then continue with pitch to the taught values.
            ds,dw=DESK[1]-s,DESK[3]-w
            points=[(s+round(ds*u),w+round(dw*v)) for u,v in
                    ((.45,.20),(.84,.48),(1.,.78),(1.,1.))]
            self.waypoints(t,'forward',points)
            return
        if self.stage=='resume':
            self.stage='forward'
            self.entry_observation=False
            self.end_since=None
            self.settled.clear()
            self.phase('offload_pair',t)
            self.path,self.elapsed=self.original_forward,self.saved_time
            self.recovery.pause(False,a.goal,a.pos)
            self.arrival_speeds=ArrivalSpeeds(a.goal,t)
            budget=1.6*(self.path.duration-self.elapsed)+2.2
            self.limit+=budget
            self.deadline=t+budget
            return
        if self.stage=='entry':
            self.waypoints(t,'restore',[(self.support['goals'][1],w)])
            return
        if self.stage=='restore':
            guard(abs(s-a.pos[1])<=12 and a.current_load[1]<=self.support['load'][1]+40,
                  'previous shoulder support did not unload shoulder')
            # Go through these intermediate angles on one jerk-limited curve.
            # The final shoulder coordinate is the taught desk shoulder.
            points=[(q[1],q[3]) for q,rate in self.forward_points()]
            self.waypoints(t,'forward',points)
            return
        if self.stage=='forward':
            # With the shoulder supported at this height, compare wrist
            # moment arms in the other direction without lowering shoulder.
            self.high_support=(s,w,a.pos[2],a.current_load[:])
            self.waypoints(t,'tuck',[(s,max(self.path_start[3]-36,w-178))])
            return
        if self.stage=='tuck':
            ref_s,ref_w,ref_p,ref_load=self.high_support
            # Both endpoints were measured at the same shoulder target.
            # Prefer the endpoint with less elastic elbow deflection or
            # demand; break a tie with the shoulder and wrist efforts.
            same_elbow=abs(ref_p-a.pos[2])<=2 and abs(ref_load[2]-a.current_load[2])<16
            if (ref_p+2<a.pos[2] or ref_load[2]+16<a.current_load[2] or
                same_elbow and ref_load[1]+ref_load[3]+12<a.current_load[1]+a.current_load[3]):
                self.waypoints(t,'best_hold',[(ref_s,ref_w)])
                return
        raise RuntimeError('supported shoulder/wrist travel exhausted without elbow catch-up')

    def capture_support(self,t):
        if not self.recovered_sample():
            self.gain_window=None
            return False
        if not self.next_relief or self.stage!='forward':
            return True
        a=self.a
        p,effort,wrist=a.pos[2],a.current_load[2],a.pos[3]
        if self.gain_window is None:
            self.gain_window=[t,t,p,effort,wrist]
        started,last,p_best,load_best,w_start=self.gain_window
        if p<=p_best-2 or effort<=load_best-16:
            self.gain_window[1:4]=[t,min(p,p_best),min(effort,load_best)]
            last=t
        # The earlier handoff left 44 counts of elastic deflection and ran
        # out of support within the next few seconds. Keep the same elbow
        # target while the two support joints are still improving its margin.
        strong=(p-a.goal[2]<=34 and self.initial_load[2]-effort>=100 and effort<340)
        plateau=(t-started>=1.4 and t-last>=1.0 and wrist-w_start>=30)
        losing_gain=(p>=p_best+3 and effort>=load_best+16)
        return strong or plateau or losing_gain or self.elapsed>=self.path.duration

    def advance(self,t,dt,ceiling):
        a=self.a
        guard(t<self.deadline,'shoulder/wrist path timeout')
        self.arrival_speeds.observe(t,a.goal,a.feedback)
        if self.stage!='restore':
            if self.capture_support(t):
                self.catch_frames+=1
            else:
                self.catch_frames=0
            if self.catch_frames>=3 or self.catching_since is not None:
                if self.catching_since is None:
                    self.catching_since=t
                    self.end_since=None
                    self.settled.clear()
                # Hold a support that is actually freeing the elbow, then
                # confirm all five encoders at this same command.
                self.endpoint_ready(t)
                if self.finished or t-self.catching_since<.65:return
                self.catching_since=None
                self.end_since=None
                self.settled.clear()
                self.recovery.ramp=t
            worse=(a.current_load[2]>=self.initial_load[2]+24 or a.pos[2]>=self.initial_ticks[2]+3)
            self.bad_frames=self.bad_frames+1 if worse else 0
            if self.bad_frames>=3:
                if self.stage=='tuck':
                    s,w,_,_=self.high_support
                    self.waypoints(t,'best_hold',[(s,w)])
                    return
                # Do not add to a worsening elbow load or retract the
                # shoulder through its previously stuck reverse direction.
                if self.stage!='best_hold':
                    raise RuntimeError('elbow effort increased during supported shoulder/wrist travel')
        if self.elapsed<self.path.duration:
            proposed=self.path.sample(min(self.path.duration,self.elapsed+dt*ceiling))
            lagging=any(abs(proposed[k]-a.pos[k])>limit and
                        abs(proposed[k]-a.pos[k])>abs(a.goal[k]-a.pos[k])
                        for k,limit in ((1,21),(3,25)))
            if lagging:
                if self.lag_since_forward is None:self.lag_since_forward=t
                guard(t-self.lag_since_forward<1.5,'support joint did not follow; holding current support')
                return
            if proposed!=a.goal:self.lag_since_forward=None
        self.advance_curve(t,dt,ceiling)


class KnownSupport(ForwardAssist):
    """Revisit a verified nearby shoulder/wrist packet once; the elbow stays held."""
    def __init__(self,c,t,source):
        super().__init__(c,t,source)
        self.support_packet=source['assist_known_support']['goals'][:]
        q=self.support_packet
        guard(self.next_relief and not source.get('assist_cooling_sweep') and
              len(q)==5 and all(q[k]==self.origin[k] for k in (0,2,4)) and
              0<=q[1]-self.origin[1]<=12 and 0<=q[3]-self.origin[3]<=24 and
              DESK[1]-8<=q[1]<=DESK[1] and DESK[3]-16<=q[3]<=DESK[3],
              'verified support packet exceeds the short return')
        self.stage='known_entry'
        self.hold_at=None

    def recovered_sample(self):
        a=self.a
        return (self.stage=='known_hold' and a.goal==self.support_packet and
                abs(a.pos[1]-a.goal[1])<=14 and abs(a.pos[3]-a.goal[3])<=18 and
                super().recovered_sample())

    def begin_hold(self,t):
        self.stage='known_hold'
        self.hold_at=t
        self.end_since=None
        self.settled.clear()
        self.limit=max(self.limit,t+76.)

    def choose_probe(self,t,moved,unloaded):
        guard(self.stage=='known_entry','verified support already attempted')
        q=self.support_packet
        if self.a.goal==q:
            self.entry_observation=False
            self.begin_hold(t)
        else:
            self.waypoints(t,'known_restore',[(q[1],q[3])])

    def observe_hold(self,t):
        a=self.a
        guard(t-self.hold_at<75.,'elbow did not catch up at the verified shoulder/wrist support')
        if t-self.hold_at>2.:
            guard(abs(a.pos[1]-a.goal[1])<=14 and abs(a.pos[3]-a.goal[3])<=18,
                  'shoulder/wrist did not reach the verified support')
        if self.recovered_sample():
            # The 75 s allowance is for passive settling at this packet.
            # Arrival still needs the usual twelve stationary feedback frames.
            self.end_since=t
            self.endpoint_ready(t)
        else:
            self.settled.clear()

    def advance(self,t,dt,ceiling):
        a=self.a
        worse=a.pos[2]>self.initial_ticks[2]+2 or a.current_load[2]>=self.initial_load[2]+24
        self.bad_frames=self.bad_frames+1 if worse else 0
        guard(self.bad_frames<3,'elbow effort or position worsened at short support return')
        if self.stage=='known_hold':
            self.observe_hold(t)
            return
        guard(t<self.deadline,'short support return timeout')
        if self.elapsed>=self.path.duration:
            guard(a.goal==self.support_packet,'verified support target not reached')
            self.begin_hold(t)
            return
        self.arrival_speeds.observe(t,a.goal,a.feedback)
        self.advance_curve(t,dt,ceiling)

    def run(self,t,frame):
        super().run(t,frame)
        # A handover already on the exact packet has no path to advance.
        if self.stage=='known_hold' and self.path is None and not self.confirm:
            self.observe_hold(t)


class InwardShoulderAssist(ForwardAssist):
    """One shoulder-only probe at the outer support limit, with elbow goal held."""
    def __init__(self,c,t,source):
        super().__init__(c,t,source)
        a=self.a
        guard(self.next_relief and source.get('assist_shoulder_inward') is True and
              not source.get('assist_cooling_sweep') and
              0<=DESK[1]-a.goal[1]<=4 and 0<=DESK[3]-a.goal[3]<=8 and
              4<=a.pos[1]-a.goal[1]<=12 and a.current_load[1]<=112 and
              2140<a.goal[2]<2300 and 0<=a.pos[2]-a.goal[2]<=60,
              'shoulder probe requires a verified supported outer wrist')
        self.stage='inward_baseline'
        self.best=None
        self.better_frames=0
        self.pressure_since=None
        self.confirming=False

    def safety(self,t):
        super().safety(t)
        guard(self.a.goal[3]==self.origin[3],'wrist changed during shoulder probe')

    def recovered_sample(self):
        return self.stage!='inward_baseline' and super().recovered_sample()

    def set_shoulder(self,t,stage,s):
        self.pressure_since=None
        self.confirming=False
        self.waypoints(t,stage,[(s,self.origin[3])])
        self.deadline+=3.

    def choose_probe(self,t,moved,unloaded):
        a=self.a
        if self.stage=='inward_baseline':
            self.best=dict(goals=a.goal[:],ticks=a.pos[:],load=a.current_load[:])
            self.set_shoulder(t,'inward_probe',self.origin[1]-52)
        elif self.stage=='inward_probe':
            self.restore(t)
        else:
            raise RuntimeError('fixed elbow shoulder probe exhausted; holding measured support')

    def restore(self,t):
        target=self.best['goals'][1]
        if target!=self.a.goal[1]:
            self.set_shoulder(t,'inward_restore',target)
        else:
            self.stage='inward_restore'
            self.elapsed=self.path.duration
            self.confirming=False
            self.settled.clear()
            self.end_since=None

    def advance(self,t,dt,ceiling):
        a=self.a
        guard(t<self.deadline,'shoulder probe timeout')
        self.arrival_speeds.observe(t,a.goal,a.feedback)
        if self.stage=='inward_probe':
            best=self.best
            # Keep a return packet only when the shoulder really moved and
            # both the elbow's position and its effort improved together.
            improved=(self.initial_ticks[1]-a.pos[1]>=3 and best['ticks'][2]-a.pos[2]>=2 and
                best['load'][2]-a.current_load[2]>=16 and a.current_load[1]<248 and
                abs(a.feedback[1][0]-a.goal[1])<=3)
            self.better_frames=self.better_frames+1 if improved else 0
            if self.better_frames>=3:
                self.best=dict(goals=a.goal[:],ticks=a.pos[:],load=a.current_load[:])
                self.better_frames=0
            worse=a.pos[2]>self.best['ticks'][2]+2 or a.current_load[2]>=self.best['load'][2]+24
            self.bad_frames=self.bad_frames+1 if worse else 0
            if self.bad_frames>=3:
                self.restore(t)
                return
            if self.recovered_sample():
                # Spontaneous elbow catch-up without actual shoulder travel
                # is still useful. Remove the shoulder's untracked pull first.
                if self.initial_ticks[1]-a.pos[1]<3:
                    self.restore(t)
                    return
                self.confirming=True
            if self.confirming:
                if self.recovered_sample():
                    self.endpoint_ready(t)
                    return
                self.confirming=False
                self.end_since=None
                self.settled.clear()
            # The successful taught return broke shoulder stiction at 29
            # counts and load 240. Give this same bounded packet time to
            # move; never increase an already loaded, stationary deviation.
            proposal=self.path.sample(min(self.path.duration,self.elapsed+dt*ceiling))
            at_limit=(a.pos[1]-a.goal[1]>=30 or a.current_load[1]>=248 or
                      a.pos[1]-proposal[1]>30)
            if at_limit:
                if self.pressure_since is None:self.pressure_since=t
                if t-self.pressure_since>=1.8:self.restore(t)
                return
            self.pressure_since=None
        elif self.elapsed<self.path.duration:
            proposed=self.path.sample(min(self.path.duration,self.elapsed+dt*ceiling))
            before,after=abs(a.pos[1]-a.goal[1]),abs(a.pos[1]-proposed[1])
            if after>before and (after>30 or a.current_load[1]>=248):
                if self.pressure_since is None:self.pressure_since=t
                guard(t-self.pressure_since<1.8,'shoulder could not return to verified support; holding current goal')
                return
            self.pressure_since=None
        self.advance_curve(t,dt,ceiling)


def forward_time(path,goal):
    # Both driven coordinates increase monotonically. Their rounded sum
    # locates the exact joint packet without matching a single-axis hold.
    lower,upper=0.,path.duration
    wanted=goal[1]+goal[3]
    for _ in range(42):
        mid=(lower+upper)/2
        q=path.sample(mid)
        if q[1]+q[3]<wanted:lower=mid
        else:upper=mid
    t=min(path.duration,upper+1e-9)
    guard(path.sample(t)==goal and 0<t<path.duration,'held packet missing from supported forward curve')
    return t


class CoolingAssist(ForwardAssist):
    """One bounded sweep toward the taught support limits while the elbow holds."""
    def __init__(self,c,t,source):
        guard(source.get('assist_next') and source.get('assist_support_temperature_verified') and
              getattr(c.a,'elbow_support_only',False),'cooling sweep requires a fixed elbow owner')
        self.best=None
        self.sweep_points=deque()
        self.finish_here=False
        super().__init__(c,t,source)
        baseline=source['assist_cooling_origin']
        self.initial_ticks=baseline['initial_ticks'][:]
        self.initial_load=baseline['initial_load'][:]
        s,w=self.origin[1],self.origin[3]
        ds,dw=DESK[1]-s,DESK[3]-w
        guard(ds>=0 and dw>=0 and (ds>=8 or dw>=16),'no remaining taught cooling sweep')
        # Bring the remaining shoulder support in early. The later samples
        # then compare wrist moment arms at exactly the same shoulder target.
        for u in (.24,.52,.78,1.):
            pair=(DESK[1],w+round(dw*u))
            if pair!=(self.sweep_points[-1] if self.sweep_points else (s,w)):
                self.sweep_points.append(pair)
        self.stage='cool_baseline'
        self.before_restore=None

    def recovered_sample(self):
        # Endpoint settling and electrical confirmation always run first;
        # the ordinary 44-count recovery criterion alone cannot end this sweep.
        return self.finish_here and ShoulderWristAssist.recovered_sample(self)

    def capture_support(self,t):
        return False

    def stable_result(self):
        a=self.a
        return dict(goals=a.goal[:],ticks=a.pos[:],load=a.current_load[:])

    def finish(self):
        self.finish_here=True
        guard(self.recovered_sample(),'elbow lost its supported position while cooling')
        self.recovered=dict(self.stable_result(),origin=self.origin[:],initial_ticks=self.initial_ticks[:],
                            initial_load=self.initial_load[:],cooling_sweep_done=True,
                            cooling_best=self.best)
        self.finished=True

    def return_to_best(self,t):
        a=self.a
        s,w=self.best['goals'][1],self.best['goals'][3]
        if (s,w)==(a.goal[1],a.goal[3]):
            self.finish()
            return
        self.before_restore=a.current_load[1]
        self.waypoints(t,'cool_restore',[(s,w)])

    def choose_probe(self,t,moved,unloaded):
        a=self.a
        current=self.stable_result()
        if self.stage in ('cool_restore','cool_wrist_restore'):
            self.finish()
            return
        if self.best is None:
            guard(ShoulderWristAssist.recovered_sample(self),'cooling sweep lost original supported hold')
            self.best=current
        else:
            b=self.best
            lost=a.pos[2]>b['ticks'][2]+2 or a.current_load[2]>=b['load'][2]+16
            if lost:
                self.return_to_best(t)
                return
            if (a.current_load[2]<=b['load'][2]-8 or
                a.pos[2]<b['ticks'][2] and a.current_load[2]<=b['load'][2]):
                self.best=current
            elif (a.current_load[2]==b['load'][2] and abs(a.pos[2]-b['ticks'][2])<=1 and
                  a.current_load[1]+a.current_load[3]<=b['load'][1]+b['load'][3]):
                self.best=current
        if a.current_load[2]<=300 and a.pos[2]-a.goal[2]<=36:
            self.finish()
        elif self.sweep_points:
            self.waypoints(t,'cool_forward',[self.sweep_points.popleft()])
        else:
            self.return_to_best(t)

    def advance(self,t,dt,ceiling):
        a=self.a
        guard(t<self.deadline,'cooling support path timeout')
        self.arrival_speeds.observe(t,a.goal,a.feedback)
        if self.stage=='cool_forward':
            p=self.best['ticks'][2]
            l=self.best['load'][2]
            worse=a.pos[2]>p+2 or a.current_load[2]>=l+20
            self.bad_frames=self.bad_frames+1 if worse else 0
            if self.bad_frames>=3:
                self.return_to_best(t)
                return
        if self.elapsed<self.path.duration:
            proposed=self.path.sample(min(self.path.duration,self.elapsed+dt*ceiling))
            if (self.stage=='cool_restore' and proposed[1]<a.goal[1] and
                (a.pos[1]-proposed[1]>10 or a.current_load[1]>max(115,self.before_restore+48))):
                # Avoid recreating the observed held reverse shoulder load.
                # Keep this shoulder support while restoring the verified wrist.
                w=self.best['goals'][3]
                if w!=a.goal[3]:
                    self.waypoints(t,'cool_wrist_restore',[(a.goal[1],w)])
                else:
                    self.stage='cool_wrist_restore'
                    self.elapsed=self.path.duration
                    self.end_since=None
                    self.settled.clear()
                return
            lagging=any(abs(proposed[k]-a.pos[k])>limit and
                        abs(proposed[k]-a.pos[k])>abs(a.goal[k]-a.pos[k])
                        for k,limit in ((1,21),(3,25)))
            if lagging:
                if self.lag_since_forward is None:self.lag_since_forward=t
                guard(t-self.lag_since_forward<1.5,'cooling support joint did not follow')
                return
            if proposed!=a.goal:self.lag_since_forward=None
        self.advance_curve(t,dt,ceiling)


def can_deepen_cooling(arm,source,relieved):
    return bool(getattr(arm,'elbow_support_only',False) and source.get('assist_support_temperature_verified')
                and not relieved.get('cooling_sweep_done') and not getattr(arm,'cooling_sweep_done',False)
                and arm.goal==relieved['goals'] and 47<=arm.temp[2]<50 and arm.current_load[2]>300
                and arm.goal[1]<=DESK[1] and arm.goal[3]<=DESK[3]
                and (DESK[1]-arm.goal[1]>=8 or DESK[3]-arm.goal[3]>=16))


def deepen_cooling_support(arm,check,publish,source,relieved):
    check()
    guard(can_deepen_cooling(arm,source,relieved),'insufficient remaining cooling support travel')
    s=dict(source,goals=arm.goal[:],ticks=arm.pos[:],assist_next=True,assist_cooling_sweep=True,
           assist_cooling_origin=dict(initial_ticks=relieved['initial_ticks'],initial_load=relieved['initial_load']))
    result=offload_pair(arm,check,publish,s)
    result['origin']=relieved['origin'][:]
    return result


def offload_pair(arm, check, publish, source):
    """Exclusive existing bus owner. Return only on physical elbow recovery."""
    check()
    claim = dict(seq=source['seq'], session='shoulder-wrist-assist')
    show_type=ForwardAssist if source.get('assist_next') or source.get('assist_support') else ShoulderWristAssist
    if source.get('assist_cooling_sweep'):
        guard(not getattr(arm,'cooling_sweep_done',False),'cooling sweep already attempted')
        arm.cooling_sweep_done=True
        show_type=CoolingAssist
    if source.get('assist_shoulder_inward'):
        attempted=getattr(arm,'inward_support_attempts',set())
        guard(arm.goal[2] not in attempted,'shoulder probe already attempted at this elbow goal')
        arm.inward_support_attempts=attempted|{arm.goal[2]}
        show_type=InwardShoulderAssist
    if source.get('assist_known_support'):
        attempted=getattr(arm,'known_support_attempts',set())
        guard(arm.goal[2] not in attempted and not source.get('assist_shoulder_inward'),
              'verified support already attempted at this elbow goal')
        arm.known_support_attempts=attempted|{arm.goal[2]}
        show_type=KnownSupport
    if source.get('assist_curve_pair'):
        from coupled_support4 import CoupledSupport
        attempted=getattr(arm,'paired_support_attempts',set())
        guard(arm.goal[2] not in attempted and not source.get('assist_shoulder_inward') and
              not source.get('assist_known_support'),'coupled support already attempted')
        arm.paired_support_attempts=attempted|{arm.goal[2]}
        show_type=CoupledSupport
    if source.get('assist_pair_return'):
        from coupled_support4 import ResumeCoupledSupport
        guard(show_type is ForwardAssist and source.get('assist_next') and
              not getattr(arm,'paired_return_attempted',False),'paired return already attempted')
        arm.paired_return_attempted=True
        show_type=ResumeCoupledSupport
    if source.get('assist_neutral_shoulder'):
        from neutral_support4 import NeutralShoulder
        guard(show_type is ForwardAssist and source.get('assist_next') and
              not getattr(arm,'neutral_support_attempted',False),'neutral shoulder sequence already attempted')
        arm.neutral_support_attempted=True
        show_type=NeutralShoulder
    if source.get('assist_fixed_wrist_reverse'):
        from fixed_wrist_reverse4 import FixedWristReverse
        guard(show_type is ForwardAssist and source.get('assist_next') and
              not getattr(arm,'fixed_wrist_reverse_attempted',False),'fixed wrist reverse already attempted')
        arm.fixed_wrist_reverse_attempted=True
        show_type=FixedWristReverse
    session = WitnessSession(arm, claim, lambda c,t: show_type(c,t,source))
    def current():
        check()
        return claim
    while not session.finished:
        start = time.monotonic()
        try:
            session.tick(current, dict)
        except Exception as exc:
            # Session.stop already inhibited writes. Publish the decoded
            # diagnostic and last read, separately from a valid arrival.
            row = session.c.report(time.monotonic())
            row.update(motion_io=session.motion_io, feedback_valid=False, last_anomaly=arm.last_anomaly)
            if source.get('assist_shoulder_inward'):
                row.update(support_stage=session.show.stage,shoulder_probe_goal=arm.goal[2],
                           measured_support=session.show.best)
            if source.get('assist_known_support'):
                row.update(support_stage=session.show.stage,known_support_goal=session.show.support_packet)
            if source.get('assist_curve_pair') or source.get('assist_pair_return'):
                row.update(support_stage=session.show.stage,paired_support_goal=arm.goal[2])
            if source.get('assist_neutral_shoulder'):
                row.update(session.show.report_support())
                if session.show.stage=='neutral_review_only' and not arm.steps and not arm.expected:
                    row['feedback_valid']=True
            if source.get('assist_fixed_wrist_reverse'):
                row.update(session.show.report_support())
            publish(row, 'offload_hold', str(exc))
            raise
        s = session.show
        row = session.c.report(time.monotonic())
        row.update(motion_io=session.motion_io, probe=s.probe+1, level=s.level+1,
                   returning_to_origin=s.returning_home, medium_pass=s.medium_pass,
                   support_stage=getattr(s,'stage','probe'),
                   support_curve_time=s.elapsed if getattr(s,'stage','')=='forward' else None,
                   elbow_caught_up=bool(s.recovered),
                   origin=s.origin, initial_ticks=s.initial_ticks, initial_load=s.initial_load,
                   torque_on=arm.torque[:5], last_anomaly=arm.last_anomaly)
        if source.get('assist_shoulder_inward'):
            row.update(shoulder_probe_goal=arm.goal[2],measured_support=s.best)
        if source.get('assist_known_support'):
            row.update(known_support_goal=s.support_packet)
        if source.get('assist_curve_pair') or source.get('assist_pair_return'):
            row.update(paired_support_goal=arm.goal[2])
        if source.get('assist_neutral_shoulder'):
            row.update(s.report_support())
        if source.get('assist_fixed_wrist_reverse'):
            row.update(s.report_support())
        publish(row, 'recheck' if s.confirm else 'offload_pair')
        if not session.finished:
            time.sleep(max(.001, start+.020-time.monotonic()))
    check()
    health(arm)
    guard(s.recovered and not arm.expected, 'offload completion not verified')
    return s.recovered
