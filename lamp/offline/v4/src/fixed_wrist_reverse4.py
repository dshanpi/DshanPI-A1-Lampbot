"""One measured shoulder reversal with pitch support applied throughout its return."""
from collections import deque

from assist_pair4 import ForwardAssist,ShoulderWristAssist
from coupled_support4 import RecordedPackets
from lamp_arm import guard
from scene4 import elbow_relief_confirmed


class FixedWristReverse(ForwardAssist):
    def __init__(self,c,t,source):
        ShoulderWristAssist.__init__(self,c,t,source)
        a=self.a
        proof=source['assist_fixed_wrist_reverse']
        self.home=proof['origin'][:]
        self.before=proof['initial_ticks'][:]
        self.effort=proof['initial_load'][:]
        self.support=proof['wrist_target'][:]
        w=proof['witness']
        guard(source.get('assist_next') is True and all(len(row)==5 for row in
              (self.home,self.before,self.effort,self.support)) and
              w['seq']==1798359748757400243 and w['wrist']==self.support[3]==3164 and
              w['neutral_seq']==1798363680458528824 and w['neutral_shoulder']==1759 and w['neutral_wrist']==3163 and
              self.home[:3]+self.home[4:]==self.support[:3]+self.support[4:] and
              2167<=self.home[2]<=2183 and 1736<=self.home[1]<=1739 and 3140<=self.home[3]<=3146 and
              3150<=self.before[3]<=3157 and abs(self.before[1]-w['neutral_shoulder'])<=2 and
              16<=self.before[1]-self.home[1]<=24 and 0<=self.effort[1]<=200,
              'unsupported fixed-wrist shoulder reference')
        self.resume=proof.get('return_only') is True
        self.packets=[p[:] for p in proof['packets']] if self.resume else [self.home[:]]
        guard(self.packets[0]==self.home and self.packets[-1]==a.goal and len(self.packets)<=120 and
              all(len(p)==5 and p[::2]==self.home[::2] and self.before[1]-38<=p[1]<=self.home[1]
                  and self.home[3]<=p[3]<=self.support[3] and
                  (p[1]==self.home[1] or p[3]==self.support[3]) for p in self.packets) and
              all(sum(abs(a[k]-b[k]) for k in (1,3)) in (1,2,3) for a,b in zip(self.packets,self.packets[1:])),
              'fixed-wrist return packet history changed')
        if not self.resume:
            guard(max(abs(p-q) for p,q in zip(self.before,a.pos))<=2 and
                  abs(self.effort[1]-a.current_load[1])<=16 and abs(self.effort[2]-a.current_load[2])<=12,
                  'fixed-wrist starting feedback changed')
        h=getattr(a,'snapshot',{})
        self.review_only=(h.get('pair_handoff_passed') is not True or h.get('support_retrace_only') is not False
                          or h.get('fresh_wrist4_source')!=source['seq'] or h.get('fresh_wrist4_rounds',0)<12
                          or h.get('fresh_wrist4_seconds',0)<4 or a.temp[2]>=47)
        self.stage='fixed_wrist_entry'
        self.samples=deque(maxlen=3)
        self.inward=0
        self.shoulder_start=self.before[1]
        self.pressure_at=None
        self.confirming_shoulder=False

    def report_support(self):
        return dict(support_stage=self.stage,fixed_wrist_reverse_goal=self.home[2],
                    fixed_wrist_home=self.home,fixed_wrist_support=self.support,
                    shoulder_inward=self.inward,elbow_gain=self.before[2]-self.a.pos[2],
                    elbow_unloaded=self.effort[2]-self.a.current_load[2])

    def recovered_sample(self):
        a=self.a
        return (not self.resume and not self.review_only and self.inward>=3 and
                self.stage in ('fixed_wrist_shoulder','fixed_wrist_shoulder_restored','fixed_wrist_reverse_restored')
                and elbow_relief_confirmed(self.before[2]-a.pos[2],a.pos[2]-self.home[2],
                                           self.effort[2]-a.current_load[2],a.current_load[2]))

    def reverse_segment(self,t,stage,packets):
        q=packets[-1]
        self.waypoints(t,stage,[(q[1],q[3])])
        self.path=RecordedPackets(packets)
        self.deadline=t+2*self.path.duration+4.
        self.pressure_at=None

    def retrace(self,t):
        a=self.a
        if a.goal==self.home:
            self.stage='fixed_wrist_reverse_restored'
            raise RuntimeError('fixed wrist reverse restored; holding original targets')
        if not self.resume and a.goal[1]!=self.home[1]:
            i=self.packets.index(self.support)
            self.reverse_segment(t,'fixed_wrist_shoulder_restore',self.packets[i:][::-1])
        else:
            i=self.packets.index(a.goal)
            self.reverse_segment(t,'fixed_wrist_retrace',self.packets[:i+1][::-1])

    def choose_probe(self,t,moved,unloaded):
        a=self.a
        if self.stage=='fixed_wrist_entry':
            if self.resume:self.retrace(t)
            elif self.review_only:
                self.stage='fixed_wrist_review_only'
                raise RuntimeError('fixed wrist review held; no movement issued')
            else:self.waypoints(t,'fixed_wrist_support',[(self.home[1],self.support[3])])
        elif self.stage=='fixed_wrist_support':
            if self.review_only or not (abs(a.pos[3]-self.support[3])<=5 and a.pos[3]>=self.before[3]+4
                    and abs(a.pos[1]-self.before[1])<=2 and a.current_load[3]<=120):
                self.retrace(t)
            else:
                self.shoulder_start=a.pos[1]
                # Full range includes the eight encoder counts actually
                # observed under this wrist support. Feedback gates each step.
                end=max(self.shoulder_start-38,self.before[1]-38)
                self.waypoints(t,'fixed_wrist_shoulder',[(end,self.support[3])])
        elif self.stage=='fixed_wrist_shoulder':
            self.retrace(t)
        elif self.stage=='fixed_wrist_shoulder_restored':
            if t-self.end_since>=1.2:self.retrace(t)
        elif self.stage=='fixed_wrist_reverse_restored':
            if t-self.end_since>=1.2:
                guard(a.goal==self.home and abs(a.pos[3]-a.goal[3])<=18 and
                      abs(a.pos[1]-self.before[1])<=12,'original fixed-wrist support not verified')
                raise RuntimeError('fixed wrist reverse restored; holding original targets')

    def advance(self,t,dt,ceiling):
        a=self.a
        guard(t<self.deadline,'fixed-wrist support path timed out')
        self.arrival_speeds.observe(t,a.goal,a.feedback)
        outgoing=self.stage in ('fixed_wrist_support','fixed_wrist_shoulder')
        if outgoing and a.goal!=self.packets[-1]:
            old=self.packets[-1]
            guard(not a.expected and a.goal[::2]==self.home[::2] and
                  0<=old[1]-a.goal[1]<=3 and 0<=a.goal[3]-old[3]<=3 and
                  (a.goal[1]==self.home[1] or a.goal[3]==self.support[3]),
                  'unconfirmed fixed-wrist shoulder packet')
            self.packets.append(a.goal[:])
        if a.temp[2]>=47:self.review_only=True
        if outgoing:
            worse=a.pos[2]>=self.before[2]+3 or a.current_load[2]>=self.effort[2]+24
            self.bad_frames=self.bad_frames+1 if worse else 0
            wrist_reversed=(self.stage=='fixed_wrist_support' and
                            (a.pos[3]<self.before[3]-2 or a.current_load[3]>=224 or
                             abs(a.pos[1]-self.before[1])>3))
            if self.review_only or self.bad_frames>=3 or wrist_reversed:
                self.retrace(t)
                return
        if self.stage=='fixed_wrist_shoulder':
            self.samples.append(self.shoulder_start-a.pos[1])
            actual=min(self.samples) if len(self.samples)==3 else 0
            self.inward=max(self.inward,actual)
            q=self.path.sample(min(self.path.duration,self.elapsed+dt*ceiling))
            if (a.pos[1]>self.shoulder_start+2 or self.inward-actual>3 and len(self.samples)==3 or
                abs(a.pos[3]-self.support[3])>6 or a.current_load[3]>160 or
                a.current_load[1]>252 or a.pos[1]-a.goal[1]>30):
                self.retrace(t)
                return
            if self.recovered_sample():
                self.confirming_shoulder=True
                self.endpoint_ready(t)
                return
            if self.confirming_shoulder:
                self.confirming_shoulder=False
                self.end_since=None
                self.settled.clear()
            # Before measured breakaway allow only the historical stationary
            # error. Additional shoulder travel must be earned on its encoder.
            allowed=self.shoulder_start-30-(min(8,actual) if actual>=3 else 0)
            if (q[1]<allowed or a.pos[1]-q[1]>30 or
                    a.current_load[1]+8*max(0,a.goal[1]-q[1])>252):
                if self.pressure_at is None:self.pressure_at=t
                if t-self.pressure_at>=.48:self.retrace(t)
                return
            if q!=a.goal:self.pressure_at=None
        if self.stage in ('fixed_wrist_retrace','fixed_wrist_shoulder_restore'):
            if self.elapsed>=self.path.duration:
                self.stage=('fixed_wrist_shoulder_restored' if self.stage=='fixed_wrist_shoulder_restore'
                            else 'fixed_wrist_reverse_restored')
            else:
                q=self.path.sample(min(self.path.duration,self.elapsed+dt*ceiling))
                strained=any(abs(q[k]-a.pos[k])>abs(a.goal[k]-a.pos[k]) and
                             (abs(q[k]-a.pos[k])>lim or a.current_load[k]>=cap)
                             for k,lim,cap in ((1,30,252),(3,29,224)))
                if strained:
                    if self.pressure_at is None:self.pressure_at=t
                    guard(t-self.pressure_at<1.2,'fixed-wrist original support not following; holding')
                    return
                self.pressure_at=None
        self.advance_curve(t,dt,ceiling)
