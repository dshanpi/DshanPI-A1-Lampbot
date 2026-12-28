"""Project one bounded shoulder/wrist transfer from the recorded rising curve."""
from math import ceil
from bisect import bisect_right

from assist_pair4 import ForwardAssist
from assist_splice4 import replay_path
from lamp_arm import guard
from trajectory4 import Curve


def projected_supports(descriptor,held):
    path=replay_path(descriptor,held)
    start=descriptor['start_time']
    near=[]
    far=[]
    previous=held
    for i in range(1,ceil((path.duration-start)/.04)+1):
        q=path.sample(start+i*.04)
        shoulder,wrist=held[1]-q[1],held[3]-q[3]
        if (q[0]!=held[0] or q[4]!=held[4] or q[2]>held[2] or q[2]<held[2]-36 or
            not 0<=shoulder<=48 or not 0<=wrist<=96 or q[1]>previous[1] or q[3]>previous[3]):
            break
        previous=q
        pairs=near if shoulder<=32 and wrist<=64 else far
        # A few actual points preserve the turn into the shoulder/wrist line.
        reference=pairs[-1] if pairs else near[-1] if pairs is far and near else (held[1],held[3])
        if reference[1]-q[3]>=14:
            pairs.append((q[1],q[3]))
        elif pairs and (wrist>=95 or pairs is near and wrist>=63):
            pairs[-1]=(q[1],q[3])
    guard(near and far and held[1]-near[-1][0]>=18 and held[3]-near[-1][1]>=38 and
          near[-1][0]-far[-1][0]>=8 and near[-1][1]-far[-1][1]>=16,
          'recorded curve has insufficient inward support travel')
    return near,far


class CoupledSupport(ForwardAssist):
    def __init__(self,c,t,source):
        super().__init__(c,t,source)
        a=self.a
        guard(self.next_relief and source.get('assist_curve_pair') is True and
              not source.get('assist_cooling_sweep') and 2140<self.origin[2]<=2220 and
              1720<=self.origin[1]<=1744 and 3100<=self.origin[3]<=3171 and
              -2<=a.pos[1]-self.origin[1]<=18 and -2<=a.pos[3]-self.origin[3]<=18 and
              a.current_load[1]<=152 and a.current_load[3]<=160,
              'inward transfer requires the verified outer support')
        self.near,self.far=projected_supports(source['assist_path'],self.origin)
        self.stage='paired_entry'
        self.pressure_at=None
        self.confirmed_here=False

    def pair_moved(self):
        return self.support_start[1]-self.a.pos[1]>=3 and self.support_start[3]-self.a.pos[3]>=6

    def recovered_sample(self):
        return self.stage!='paired_entry' and (self.stage=='paired_return' or self.pair_moved()) and super().recovered_sample()

    def go(self,t,stage,points):
        self.waypoints(t,stage,points)
        self.deadline+=3.
        self.pressure_at=None
        self.confirmed_here=False

    def restore(self,t):
        s,w=self.origin[1],self.origin[3]
        if self.a.goal[1]==s and self.a.goal[3]==w:
            self.stage='paired_return'
            self.elapsed=self.path.duration
            self.end_since=None
            self.settled.clear()
            return
        self.go(t,'paired_return',[(s,w)])

    def choose_probe(self,t,moved,unloaded):
        if self.stage=='paired_entry':
            self.go(t,'paired_near',self.near)
        elif self.stage=='paired_near' and self.pair_moved() and moved>=2 and unloaded>=16:
            self.go(t,'paired_far',self.far)
        elif self.stage in ('paired_near','paired_far'):
            self.restore(t)
        else:
            raise RuntimeError('inward shoulder/wrist transfer exhausted at original support')

    def advance(self,t,dt,ceiling):
        a=self.a
        guard(t<self.deadline,'inward shoulder/wrist transfer timed out')
        self.arrival_speeds.observe(t,a.goal,a.feedback)
        if self.stage!='paired_return':
            worse=a.pos[2]>self.initial_ticks[2]+2 or a.current_load[2]>=self.initial_load[2]+24
            self.bad_frames=self.bad_frames+1 if worse else 0
            if self.bad_frames>=3 or (super().recovered_sample() and not self.pair_moved()):
                self.restore(t)
                return
            if self.recovered_sample():
                self.confirmed_here=True
                self.endpoint_ready(t)
                return
            if self.confirmed_here:
                self.confirmed_here=False
                self.settled.clear()
                self.end_since=None
        if self.elapsed<self.path.duration:
            proposal=self.path.sample(min(self.path.duration,self.elapsed+dt*ceiling))
            # Hold both axes together near measured breakaway. A packet
            # returning towards its encoder is allowed to unload that axis.
            pressure=any(
                (abs(a.pos[k]-proposal[k])>=limit or a.current_load[k]>=effort) and
                (abs(a.pos[k]-proposal[k])>=abs(a.pos[k]-a.goal[k]) if self.stage!='paired_return'
                 else abs(a.pos[k]-proposal[k])>abs(a.pos[k]-a.goal[k]))
                for k,limit,effort in ((1,30,248),(3,29,224)))
            if pressure:
                if self.pressure_at is None:self.pressure_at=t
                if t-self.pressure_at>=1.8:
                    guard(self.stage!='paired_return','original support could not be restored; holding')
                    self.restore(t)
                return
            self.pressure_at=None
        self.advance_curve(t,dt,ceiling)


class RecordedPackets:
    """Smooth timing on the finite set of previously acknowledged positions."""
    def __init__(self,packets):
        self.packets=packets
        self.timing=Curve(packets[0],[(packets[-1],28)],.84)
        self.duration=self.timing.duration
        self.axis=max((1,3),key=lambda k:abs(packets[-1][k]-packets[0][k]))
        self.span=packets[-1][self.axis]-packets[0][self.axis]
        self.distance=[0]
        for a,b in zip(packets,packets[1:]):
            self.distance.append(self.distance[-1]+max(abs(a[1]-b[1]),abs(a[3]-b[3])))

    def evaluate(self,t):
        return self.timing.evaluate(t)

    def sample(self,t):
        if t>=self.duration:return self.packets[-1][:]
        pos,_=self.evaluate(t)
        u=(pos[self.axis]-self.packets[0][self.axis])/self.span
        i=max(0,bisect_right(self.distance,u*self.distance[-1])-1)
        return self.packets[i][:]


class ResumeCoupledSupport(ForwardAssist):
    """Return a prior attempt or use one independently witnessed breakaway window."""
    def __init__(self,c,t,source):
        super().__init__(c,t,source)
        self.receipt=source['assist_pair_return']
        a=self.a
        handoff=getattr(a,'snapshot',{})
        self.warm_support=(source.get('assist_support_temperature_verified') is True and
                           getattr(a,'elbow_support_only',False) and handoff.get('pair_handoff_passed') is True and
                           handoff.get('fresh_wrist4_source')==source['seq'] and
                           handoff.get('fresh_wrist4_rounds',0)>=12 and handoff.get('fresh_wrist4_seconds',0)>=4.
                           and handoff.get('support_retrace_only') is False and handoff['temps'][2]==47)
        self.restore_only=(self.receipt.get('restore_only') is True or handoff.get('support_retrace_only') is True or
                           a.temp[2]>=47 and not (self.warm_support and a.temp[2]==47))
        self.packets=[q[:] for q in self.receipt['packets']]
        p=self.packets
        guard(2<=len(p)<=150 and p[-1]==self.origin and
              all(len(q)==5 and q[::2]==self.origin[::2] for q in p) and
              all(0<=a[1]-b[1]<=3 and 0<=a[3]-b[3]<=3 and a!=b for a,b in zip(p,p[1:])) and
              0<p[0][1]-p[-1][1]<=48 and 0<p[0][3]-p[-1][3]<=96,
              'invalid acknowledged shoulder/wrist return packets')
        self.initial_ticks=self.receipt['initial_ticks'][:]
        self.initial_load=self.receipt['initial_load'][:]
        guard(self.initial_ticks[2]==source['ticks'][2] and self.initial_load[2]==source['stall_load'],
              'elbow baseline changed since the coupled probe')
        self.descriptor=source['assist_path']
        self.stage='paired_resume_entry'
        self.gate_since=None
        self.gate_origin=None
        self.gate_samples=0
        self.lag_since=None

    def moved(self):
        return self.initial_ticks[1]-self.a.pos[1]>=3 and self.initial_ticks[3]-self.a.pos[3]>=6

    def safety(self,t):
        super().safety(t)
        if self.a.temp[2]>=47 and not (self.warm_support and self.a.temp[2]==47):
            self.restore_only=True

    def recovered_sample(self):
        return (not self.restore_only and (self.stage=='paired_restored' or self.stage!='paired_retrace' and self.moved())
                and super().recovered_sample())

    def start_return(self,t):
        a=self.a
        p=self.packets
        guard(p[-1]==a.goal,'unconfirmed start of shoulder/wrist retreat')
        self.waypoints(t,'paired_retrace',[(p[0][1],p[0][3])])
        self.path=RecordedPackets(list(reversed(p)))
        self.deadline=t+2.*self.path.duration+4.
        self.lag_since=None

    def may_try_gate(self):
        if self.restore_only or self.receipt.get('allow_breakaway') is not True:return False
        w=self.receipt.get('shoulder_witness') or {}
        pair=w.get('samples') or []
        a=self.a
        return (w.get('source')=='live-1798184817172507041.jsonl' and
                w.get('sha256')=='11f64d37e5b3a3c591fa0735157fc3551ff9bb5987e8ee2b4c90ca1e50291ea6' and
                len(pair)==2 and 0<pair[1]['at']-pair[0]['at']<=.15 and
                [(r['position'],r['goal'],r['load']) for r in pair]==[(1752,1723,240),(1749,1720,240)] and
                28<=a.pos[1]-a.goal[1]<=30 and 232<=a.current_load[1]<=248 and
                abs(a.pos[1]-pair[0]['position'])<=2 and abs(a.goal[1]-pair[0]['goal'])<=2 and
                self.initial_ticks[3]-a.pos[3]>=6 and a.pos[2]<=self.initial_ticks[2]+1 and
                a.current_load[2]<=self.initial_load[2]+8 and min(a.volts)>=5 and
                all(0<t<38 for i,t in enumerate(a.temp) if i!=2) and
                (a.temp[2]<47 or a.temp[2]==47 and self.warm_support))

    def choose_probe(self,t,moved,unloaded):
        a=self.a
        if self.stage=='paired_resume_entry' and self.may_try_gate():
            start=self.packets[0]
            near,_=projected_supports(self.descriptor,start)
            points=[([start[0],s,start[2],w,start[4]],32) for s,w in near]
            path=Curve(start,points,.84)
            lo,hi=0.,path.duration
            for _ in range(40):
                mid=(lo+hi)/2
                q=path.sample(mid)
                if q[1]+q[3]>a.goal[1]+a.goal[3]:lo=mid
                else:hi=mid
            guard(path.sample(hi)==a.goal,'held packet is not on archived near trajectory')
            self.waypoints(t,'paired_gate',[(near[-1][0],near[-1][1])])
            self.path,self.elapsed=path,hi
            self.deadline=t+2.*(path.duration-hi)+3.
            self.gate_origin=a.pos[1]
            self.gate_since=t
        elif self.stage=='paired_restored':
            q=self.packets[0]
            guard(a.goal==q and abs(a.pos[1]-q[1])<=18 and abs(a.pos[3]-q[3])<=18 and
                  a.current_load[1]<=self.initial_load[1]+48,'original shoulder/wrist support not verified')
            raise RuntimeError('paired support restored; holding original targets')
        else:self.start_return(t)

    def advance(self,t,dt,ceiling):
        a=self.a
        guard(t<self.deadline,'shoulder/wrist return timeout')
        self.arrival_speeds.observe(t,a.goal,a.feedback)
        if self.stage in ('paired_gate','paired_near_finish'):
            if a.goal!=self.packets[-1]:
                guard(not a.expected and a.goal[::2]==self.origin[::2] and
                      all(0<=self.packets[-1][k]-a.goal[k]<=3 for k in (1,3)),'unconfirmed shoulder packet')
                self.packets.append(a.goal[:])
            if self.restore_only:
                self.start_return(t)
                return
            if self.recovered_sample():
                self.endpoint_ready(t)
                return
            if (a.pos[2]>self.initial_ticks[2]+2 or a.current_load[2]>=self.initial_load[2]+24 or
                a.pos[1]-a.goal[1]>32 or a.current_load[1]>256):
                self.start_return(t)
                return
            q=self.path.sample(min(self.path.duration,self.elapsed+dt*ceiling))
            if self.stage=='paired_gate':
                self.gate_samples=self.gate_samples+1 if self.gate_origin-a.pos[1]>=3 else 0
                if self.gate_samples>=3:self.stage='paired_near_finish'
                elif t-self.gate_since>.47:
                    self.start_return(t)
                    return
                elif q[1]<self.origin[1]-3:return
            if (a.pos[1]-q[1]>32 or a.current_load[1]+8*max(0,a.goal[1]-q[1])>256 or
                a.pos[3]-q[3]>29 or a.current_load[3]>=224):
                if self.lag_since is None:self.lag_since=t
                if t-self.lag_since>.47:self.start_return(t)
                return
            self.lag_since=None
        elif self.stage=='paired_retrace':
            if self.elapsed>=self.path.duration:
                guard(a.goal==self.packets[0],'archived return endpoint missing')
                self.stage='paired_restored'
            else:
                q=self.path.sample(min(self.path.duration,self.elapsed+dt*ceiling))
                strained=any(abs(a.pos[k]-q[k])>abs(a.pos[k]-a.goal[k]) and
                             (abs(a.pos[k]-q[k])>limit or a.current_load[k]>=cap)
                             for k,limit,cap in ((1,30,248),(3,29,224)))
                if strained:
                    if self.lag_since is None:self.lag_since=t
                    guard(t-self.lag_since<1.8,'archived return not following; holding position')
                    return
                self.lag_since=None
        self.advance_curve(t,dt,ceiling)
