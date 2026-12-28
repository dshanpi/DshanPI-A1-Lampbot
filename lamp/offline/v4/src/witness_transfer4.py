"""Attended load transfer from the verified held lamp, then the taught LOOK/READ path."""
import time

from arrival4 import ArrivalSpeeds
from lamp_arm import guard
from trajectory4 import CAPS,diff,rise
from witness_path4 import WitnessShow

Q=[2021,1558,2898,2418,2636]
P=[2025,1562,2913,2420,2635]
SOURCE=1798350995423081141
LEAD='shoulder_wrist_transfer'
BACK='transfer_shoulder_restore'
WRIST='transfer_wrist_lead'
JOIN='transfer_join'
UNPULL='transfer_elbow_restore'
STAGES=(LEAD,BACK,WRIST,JOIN,UNPULL)


class TransferShow(WitnessShow):
    def carrying_pose(self,p):
        return diff(p[1:4],P[1:4])<=1

    def accepts_extra_start(self,a):
        return (getattr(a,'group_transfer_verified',False) is True and getattr(a,'group_clear',False) is True
                and getattr(a,'witness_verified',False) is True and a.stock_verified and a.coordinated
                and tuple(a.ids)==(1,2,3,4,5) and a.torque[:5]==[1]*5 and a.active_caps==[1000]*5
                and a.goal==Q and self.carrying_pose(a.pos)
                and abs(a.pos[0]-Q[0])<=8 and abs(a.pos[4]-Q[4])<=10
                and diff(a.pos,a.snapshot['ticks'])<=1
                and min(a.volts)>=5 and max(a.volts)<=5.9 and max(a.temp)<38
                and all(0<=v<=m for v,m in zip(a.current_load,(88,120,180,100,112)))
                and all(r[0]==g and not r[1] and not any(r[4:]) for r,g in zip(a.feedback,Q)))

    def lift(self,t):
        a=self.a
        a.group_transfer_verified=False
        self.origin=a.pos[:]
        self.initial_duty=a.current_load[2]
        self.unloaded_at=None
        self.settled_targets=None
        self.retry_used=False
        self.start_lead(t)

    def start_lead(self,t):
        a=self.a
        self.shoulder_q,self.shoulder_p=a.goal[1],a.pos[1]
        # Reverse the actual shoulder/wrist pairs recorded on gaze. Ease from
        # the offset entry into the measured path; keep elbow reference fixed.
        pairs=((1545,2455),(1520,2490),(1506,2542),(1488,2613))
        points=[([Q[0],min(a.goal[1],s),Q[2],w,Q[4]],32) for s,w in pairs if w>a.goal[3]]
        guard(points,'no remaining transfer')
        self.plan(LEAD,points,t)

    def hold_transfer(self,t,reason):
        a=self.a
        guard(all(f[0]==g and not f[1] and not f[4] and not f[5] for f,g in zip(a.feedback,a.goal)),
              'transfer supported readback')
        self.settled_targets=a.goal[:]
        self.c.reason=reason
        self.phase('group_relieved',t)
        self.c.mode='pause'
        self.finished=True

    def restore_axis(self,phase,k,start_q,start_p,t):
        a=self.a
        self.before_p=a.pos[k]
        self.before_gap=a.pos[k]-a.goal[k]
        self.before_load=a.current_load[k]
        dest=a.goal[:]
        progress=max(0,start_p-a.pos[k])
        dest[k]=max(dest[k],min(a.pos[k],start_q-progress))
        self.restoring=dest[k]>a.goal[k]
        self.restore_goal=dest[:]
        self.plan(phase,[(dest,18)],t) if self.restoring else self.phase(phase,t)
        if not self.restoring:self.arrived(t)

    def safety(self,t):
        super().safety(t)
        a=self.a
        if self.c.phase not in STAGES:return
        guard(a.group_clear and a.goal[0]==Q[0] and a.goal[4]==Q[4]
              and abs(a.pos[0]-Q[0])<=8 and abs(a.pos[4]-Q[4])<=10,
              'load transfer unrelated axis')
        guard(abs(a.pos[3]-a.goal[3])<=20 and a.current_load[3]<=175
              and abs(a.pos[1]-a.goal[1])<=24 and a.current_load[1]<=225
              and -3<=a.pos[2]-a.goal[2]<=38 and a.current_load[2]<=300,'load transfer feedback')
        if self.c.phase in (LEAD,BACK,WRIST):
            guard(a.goal[2]==Q[2] and Q[2]-3<=a.pos[2]<=self.origin[2]+3,'elbow moved away during transfer')
            # A recovered/shifting single feedback sample cannot start a pull.
            lower=(a.pos[2]<=self.origin[2]-3 or a.current_load[2]<=self.initial_duty-24)
            if not lower or self.confirm:self.unloaded_at=None
            elif self.unloaded_at is None:self.unloaded_at=t
        if self.c.phase==JOIN and a.pos[2]<self.lowest_elbow and a.goal[2]<self.join_q[2]:
            self.elbow_advances+=1
            self.lowest_elbow=a.pos[2]

    def geometry(self):
        p=self.a.pos
        return 1480<=p[1]<=1500 and 2604<=p[3]<=2628 and abs(p[3]-self.a.goal[3])<=9

    def send(self,q,caps=CAPS):
        a=self.a
        ph=self.c.phase
        if ph==LEAD:
            ds=a.goal[1]-q[1]
            guard(q[2]==Q[2] and ds>=0 and q[3]>=a.goal[3],'transfer direction')
            # Withdraw the incremental shoulder demand if the shaft stays
            # still. The wrist can continue taking weight inside its corridor.
            if ds and (a.pos[1]-q[1]>18 or a.current_load[1]+8*ds>168
                       or min(abs(q[1]-self.anchor_goal[1]),abs(q[1]-self.anchor[1]))>=12):
                self.restore_axis(BACK,1,self.shoulder_q,self.shoulder_p,self.last)
                return False
        elif ph in (BACK,UNPULL):
            k=1 if ph==BACK else 2
            guard(all(q[i]==a.goal[i] for i in range(5) if i!=k) and a.goal[k]<=q[k]<=self.restore_goal[k]
                  and (q[k]==a.goal[k] or q[k]<=a.pos[k]),'load transfer restore direction')
        elif ph==WRIST:
            guard(q[:3]==a.goal[:3] and q[4]==a.goal[4] and a.goal[3]<=q[3]<=self.wrist_limit,
                  'isolated wrist corridor')
        elif ph==JOIN:
            moved=(self.elbow_advances>=2 and self.join_p[2]-a.pos[2]>=4)
            guard(self.geometry(),'transfer geometry lost')
            de=a.goal[2]-q[2]
            if q[2]<self.join_q[2]-12:
                if moved and a.pos[2]-a.goal[2]<=32 and a.current_load[2]<=270:
                    self.broke_away=True
                    self.c.phase='rise'
                    self.c.arrived=self.last
                    self.events.append((round(self.last-self.t0,3),'rise'))
                    self.arrival_speeds=ArrivalSpeeds(a.goal,self.last)
                else:
                    self.restore_axis(UNPULL,2,self.join_q[2],self.join_p[2],self.last)
                    return False
            elif de and (a.current_load[2]+8*de>260 or a.pos[2]-q[2]>32):
                self.restore_axis(UNPULL,2,self.join_q[2],self.join_p[2],self.last)
                return False
        return super().send(q,caps)

    def arrived(self,t):
        a=self.a
        ph=self.c.phase
        if ph in (BACK,UNPULL):
            k=1 if ph==BACK else 2
            guard(a.goal==self.restore_goal and (not self.restoring or
                  (a.pos[k]-a.goal[k]<self.before_gap and a.current_load[k]<self.before_load)),
                  'load transfer withdrawal unconfirmed')
            if ph==UNPULL:
                self.hold_transfer(t,'elbow did not follow after unloading; incremental demand withdrawn')
                return
            # The first 35 counts bridge to the adjacent real gaze sample.
            # Additional travel needs actual shoulder advancement along the
            # recorded geometry, never only wrist encoder advancement.
            self.wrist_limit=max(a.goal[3],min(2613,2455+int(2.0*max(0,self.origin[1]-a.pos[1]))))
            if self.wrist_limit==a.goal[3]:
                self.hold_transfer(t,'shoulder stopped before the measured load-transfer arc')
                return
            dest=a.goal[:]
            dest[3]=self.wrist_limit
            self.plan(WRIST,[(dest,24)],t)
        elif ph==WRIST:
            if (not self.retry_used and a.pos[1]<=self.before_p-4 and a.goal[3]<2613
                    and self.unloaded_at is not None and t-self.unloaded_at>=.20):
                self.retry_used=True
                self.start_lead(t)
            else:self.hold_transfer(t,'wrist supported; shoulder did not track into the measured lifting arc')
        elif ph==LEAD:
            if not self.geometry() or self.unloaded_at is None or t-self.unloaded_at<.20:
                self.hold_transfer(t,'shoulder and wrist travel ended without confirmed elbow unloading')
                return
            self.join_q,self.join_p=a.goal[:],a.pos[:]
            self.lowest_elbow=a.pos[2]
            self.elbow_advances=0
            points=[([Q[0],1490,Q[2]-12,2619,Q[4]],18),
                    ([Q[0],1492,2860,2624,Q[4]],23)]+rise()[8:]
            self.plan(JOIN,points,t)
        else:super().arrived(t)


class DirectTransferShow(TransferShow):
    # Same held reference and motion. Only the exclusive long direct capture
    # can attest that this slightly different loaded pose has already settled.
    def carrying_pose(self,p):
        return diff(p[1:3],P[1:3])<=2 and abs(p[3]-Q[3])<=10


def run_transfer(fd,claim,check,h):
    from witness4 import run_trial
    from witness_review4 import supply_review
    check()
    guard(claim.get('cmd')=='witness_transfer4' and claim.get('mode')=='transfer-lift'
          and claim.get('witness_seq')==SOURCE,'transfer motion source')
    supply_review(h,time.monotonic())
    review=h['resume_review']
    show_type=TransferShow
    if 'diagnostic_seq' in review:
        diag=review['diagnostic_seq']
        retry=claim.get('retry_of')
        direct=review['passive']
        guard(type(diag) is int and type(retry) is int and SOURCE<retry<diag<claim['seq']
              and direct.get('seq')==SOURCE and direct.get('pid')==claim['prior_pid']
              and direct['seconds']>=120 and len(direct.get('last_ticks',[]))==len(h['ticks'])==5
              and diff(direct['last_ticks'],h['ticks'])<=1,'unbound direct capture for settled transfer')
        show_type=DirectTransferShow
    return run_trial(fd,claim,check,h,show_type)
