"""One absolute shoulder take-up and a measured return to the original packet."""
from collections import deque

from assist_pair4 import ForwardAssist,ShoulderWristAssist
from coupled_support4 import RecordedPackets
from lamp_arm import guard
from scene4 import elbow_relief_confirmed


class NeutralShoulder(ForwardAssist):
    def __init__(self,c,t,source):
        ShoulderWristAssist.__init__(self,c,t,source)
        a=self.a
        proof=source['assist_neutral_shoulder']
        self.home=proof['origin'][:]
        self.before=proof['ticks'][:]
        self.effort=proof['load'][:]
        self.target=proof['target'][:]
        self.wrist=min(proof['wrist_support'],self.home[3]+18)
        guard(source.get('assist_next') is True and all(len(v)==5 for v in
              (self.home,self.before,self.effort,self.target)) and
              self.home[::2]==self.origin[::2] and self.home[::2]==self.target[::2] and
              2140<self.home[2]<=2220 and 1720<=self.home[1]<=1744 and
              5<=self.target[1]-self.home[1]<=12 and self.target[1]==min(self.before[1]-2,self.home[1]+12)
              and self.target[3]==self.home[3] and 3100<=self.home[3]<=self.wrist<=3171,
              'unverified low-load shoulder setpoint')
        self.resume=bool(proof.get('return_packets'))
        h=getattr(a,'snapshot',{})
        self.qualified=(h.get('pair_handoff_passed') is True and h.get('fresh_wrist4_source')==source['seq']
                        and h.get('fresh_wrist4_seconds',0)>=4. and h.get('fresh_wrist4_rounds',0)>=12)
        self.review_only=(not self.qualified or h.get('support_retrace_only') is not False or a.temp[2]>=48)
        self.initial_temperature=a.temp[2]
        self.packets=[p[:] for p in proof['return_packets']] if self.resume else [self.home[:]]
        guard(self.packets[0]==self.home and self.packets[-1]==a.goal and len(self.packets)<=80 and
              all(len(p)==5 and p[::2]==self.home[::2] and self.home[1]<=p[1]<=self.target[1] and
                  self.home[3]<=p[3]<=self.wrist for p in self.packets) and
              all(a!=b and all(0<=b[k]-a[k]<=3 for k in (1,3)) for a,b in zip(self.packets,self.packets[1:])),
              'invalid low-load shoulder return history')
        if not self.resume:
            guard(max(abs(p-q) for p,q in zip(a.pos,self.before))<=2 and
                  abs(a.current_load[1]-self.effort[1])<=12 and a.current_load[1]<=156 and
                  self.initial_ticks[2]==self.before[2] and self.initial_load[2]==self.effort[2],
                  'neutral shoulder reference changed')
        self.stage='neutral_entry'
        self.high=self.before[1]
        self.shoulder_samples=deque(maxlen=3)
        self.return_start=None
        self.reversed=0
        self.wrist_travel=0
        self.fast_frames=0
        self.pressure_at=None

    def report_support(self):
        return dict(neutral_shoulder_goal=self.home[2],support_stage=self.stage,
                    neutral_start=self.home,neutral_target=self.target,neutral_wrist=self.wrist,
                    shoulder_outward=self.high-self.before[1],shoulder_return=self.reversed,
                    wrist_travel=self.wrist_travel,elbow_gain=self.before[2]-self.a.pos[2],
                    elbow_unloaded=self.effort[2]-self.a.current_load[2])

    def recovered_sample(self):
        a=self.a
        return (not self.resume and self.stage=='neutral_restored' and a.goal==self.home and
                self.high-self.before[1]>=3 and self.reversed>=3 and
                elbow_relief_confirmed(self.before[2]-a.pos[2],a.pos[2]-self.home[2],
                                       self.effort[2]-a.current_load[2],a.current_load[2]))

    def capture_packet(self):
        a=self.a
        if a.goal!=self.packets[-1]:
            guard(not a.expected and a.goal[::2]==self.home[::2] and
                  all(0<=a.goal[k]-self.packets[-1][k]<=3 for k in (1,3)),'unconfirmed take-up packet')
            self.packets.append(a.goal[:])

    def return_home(self,t):
        a=self.a
        self.return_start=min(a.pos[1],self.high)
        if a.goal==self.home:
            raise RuntimeError('neutral shoulder test already at original support')
        self.waypoints(t,'neutral_retrace',[(self.home[1],self.home[3])])
        self.path=RecordedPackets(list(reversed(self.packets)))
        self.deadline=t+2*self.path.duration+4.
        self.pressure_at=None

    def choose_probe(self,t,moved,unloaded):
        a=self.a
        if self.stage=='neutral_entry':
            if self.resume:self.return_home(t)
            elif self.review_only:
                self.stage='neutral_review_only'
                raise RuntimeError('neutral shoulder review held; no movement issued')
            else:self.waypoints(t,'neutral_shoulder',[(self.target[1],self.target[3])])
        elif self.stage=='neutral_shoulder':
            released=(self.high-self.before[1]>=3 or self.effort[1]-a.current_load[1]>=32)
            if released and self.wrist>a.goal[3]:
                self.waypoints(t,'neutral_wrist',[(self.target[1],self.wrist)])
            else:self.return_home(t)
        elif self.stage=='neutral_wrist':
            if t-self.end_since>=2.:self.return_home(t)
        else:
            guard(a.goal==self.home and abs(a.pos[1]-self.before[1])<=16 and
                  abs(a.pos[3]-self.home[3])<=18,'original support feedback not restored')
            if t-self.end_since>=2.:
                raise RuntimeError('neutral shoulder test restored; holding original targets')

    def safety(self,t):
        super().safety(t)
        a=self.a
        if a.temp[2]>=48 or (a.temp[2]>=47 and
            (not getattr(a,'elbow_support_only',False) or a.temp[2]>self.initial_temperature)):
            self.review_only=True

    def advance(self,t,dt,ceiling):
        a=self.a
        guard(t<self.deadline,'neutral shoulder path timed out')
        self.arrival_speeds.observe(t,a.goal,a.feedback)
        if self.stage in ('neutral_shoulder','neutral_wrist'):
            self.capture_packet()
            if self.review_only:
                if a.goal==self.home:
                    self.stage='neutral_review_only'
                    raise RuntimeError('neutral shoulder review held; no movement issued')
                self.return_home(t)
                return
            self.shoulder_samples.append(a.pos[1])
            if len(self.shoulder_samples)==3:self.high=max(self.high,min(self.shoulder_samples))
            self.wrist_travel=max(self.wrist_travel,a.pos[3]-self.before[3])
            speed=a.feedback[1][1]
            self.fast_frames=self.fast_frames+1 if (speed&32767)>150 else 0
            guard(self.fast_frames<2 and (speed&32767)<=250 and
                  self.before[1]-2<=a.pos[1]<=self.before[1]+16,'unexpected shoulder motion during take-up')
            # This trial only reduces the initial pulling error. Never
            # chase a moving encoder or drive it through a growing effort.
            worse=(a.pos[2]>self.before[2]+2 or a.current_load[2]>=self.effort[2]+24 or
                   a.current_load[1]>=self.effort[1]+32)
            self.bad_frames=self.bad_frames+1 if worse else 0
            if self.bad_frames>=3:
                self.return_home(t)
                return
        elif self.stage=='neutral_retrace' or self.stage=='neutral_restored':
            self.reversed=max(0,self.return_start-a.pos[1])
            if self.elapsed>=self.path.duration:
                guard(a.goal==self.home,'neutral shoulder return failed')
                self.stage='neutral_restored'
        if self.elapsed<self.path.duration:
            q=self.path.sample(min(self.path.duration,self.elapsed+dt*ceiling))
            strained=any(abs(q[k]-a.pos[k])>abs(a.goal[k]-a.pos[k]) and
                         (abs(q[k]-a.pos[k])>limit or a.current_load[k]>=cap)
                         for k,limit,cap in ((1,30,248),(3,29,224)))
            if strained:
                if self.pressure_at is None:self.pressure_at=t
                guard(t-self.pressure_at<1.2,'neutral support reference did not follow')
                return
            self.pressure_at=None
        self.advance_curve(t,dt,ceiling)
