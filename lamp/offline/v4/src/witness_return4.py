"""One attended shoulder recovery following the recorded approach stop."""
import math
from lamp_arm import guard
from trajectory4 import CAPS,diff
from witness_path4 import WitnessShow,waypoints

Q=[2021,1555,2898,2325,2636]
P=[2025,1580,2924,2325,2633]
SETTLE='witness_shoulder_settle'
UNLOAD='witness_shoulder_unload'
LEAD='witness_wrist_lead'
CATCH='witness_shoulder_catch'
TAKE='witness_shoulder_reload'
WAIT='witness_shoulder_feedback'
REVIEW='witness_shoulder_duty_recheck'
RESTORE='witness_shoulder_restore'
STAGES=(SETTLE,UNLOAD,LEAD,CATCH,TAKE,WAIT,REVIEW,RESTORE)


class ReturnShow(WitnessShow):
    def accepts_extra_start(self,a):
        return (getattr(a,'witness_verified',False) is True and getattr(a,'stock_verified',False)
                and getattr(a,'coordinated',False) and tuple(a.ids)==(1,2,3,4,5)
                and a.torque[:5]==[1]*5 and a.active_caps==[1000]*5
                and a.goal==Q and diff(a.pos,P)<=1 and 24<=a.pos[1]-Q[1]<=26
                and all(r[0]==g and not r[1] and not any(r[4:]) for r,g in zip(a.feedback,Q))
                and min(a.volts)>=5 and max(a.temp)<38
                and all(0<=v<=cap for v,cap in zip(a.current_load,(52,220,240,28,48))))

    def lift(self,t):
        self.arrival_speeds=None
        self.elapsed=0.
        self.start_encoder=self.a.pos[1]
        self.capture_since=None
        self.take_used=False
        self.pending_shoulder=None
        self.pending_wrist=None
        self.review_ceiling=None
        self.phase(SETTLE,t)

    def axis_plan(self,phase,k,target,t):
        q=self.a.goal[:]
        q[k]=target
        if q==self.a.goal:self.phase(phase,t);self.arrived(t)
        else:self.plan(phase,[(q,16 if k==1 else 20)],t)

    def wrist(self,t):
        self.pre_wrist_load=self.a.current_load[1]
        self.wrist_encoder=self.a.pos[3]
        # 2357 is a measured pitch at shoulder 1544. This lead tests it at
        # the current shoulder, granting further travel only on wrist feedback.
        self.axis_plan(LEAD,3,2357,t)

    def safety(self,t):
        super().safety(t)
        phase=self.c.phase
        if phase not in STAGES:return
        a=self.a
        guard(a.goal[0]==Q[0] and a.goal[2]==Q[2] and a.goal[4]==Q[4]
              and a.feedback[2][0]==Q[2] and abs(a.pos[2]-P[2])<=2
              and a.current_load[2]<=255,'shoulder recovery elbow changed')
        guard(abs(a.pos[0]-Q[0])<=8 and abs(a.pos[4]-Q[4])<=10
              and a.current_load[3]<225
              and abs(a.pos[3]-a.goal[3])<=25,'shoulder recovery feedback')
        duty=a.current_load[1]
        if phase in (TAKE,WAIT) and duty>=225:
            # Only the terminal five-count take-up has a measured high-duty
            # sample. Discard its path immediately, including any future demand.
            guard(self.take_used and self.pre_take_goal==1558 and a.goal[1]==1553
                  and a.pos[1]==1580 and 225<=duty<=232,'shoulder recovery feedback')
            self.review_ceiling=duty
            self.review_count=0
            self.review_last=t
            self.review_position=a.pos[1]
            self.phase(REVIEW,t)
            phase=REVIEW
        if phase==REVIEW or phase==RESTORE and self.review_ceiling is not None:
            guard(duty<=self.review_ceiling and min(a.volts)>=5 and max(a.temp)<38
                  and a.goal[3]==2357 and all(abs(a.pos[k]-v)<=2 for k,v in ((0,2025),(2,2924),(3,2359),(4,2631)))
                  and all(a.feedback[k][0]==a.goal[k] and not a.feedback[k][1] and not a.feedback[k][5]
                          for k in (0,2,3,4))
                  and a.feedback[1][2]==duty,'shoulder take-up recheck changed')
            if phase==REVIEW:
                dt=t-self.review_last
                span=1+math.ceil(2*dt/.02) if 0<dt<=.08 else 2
                guard(a.goal[1]==1553 and a.feedback[1][0]==1553 and 1553<=a.pos[1]<=1580
                      and -1<=self.review_position-a.pos[1]<=span
                      and (duty<225 or a.pos[1]>=1579 and not a.feedback[1][1]),
                      'shoulder take-up recheck changed')
                self.review_position=a.pos[1]
                self.review_ceiling=min(self.review_ceiling,max(224,duty))
                settled=not a.feedback[1][1] and not a.feedback[1][5]
                if self.confirm or not settled or t-self.review_last>.08:
                    self.review_count=0
                if t>self.review_last and settled and not self.confirm:self.review_count+=1
                self.review_last=t
            else:
                guard(1553<=a.goal[1]<=1558 and 1579<=a.pos[1]<=1581
                      and not a.feedback[1][1] and a.goal[1]-1<=a.feedback[1][0]<=a.goal[1]
                      and (a.goal[1]<=1554 or duty<225),'shoulder withdrawal changed')
        else:guard(duty<225,'shoulder recovery feedback')
        margin=24 if phase in (LEAD,CATCH) else 27
        guard(-2<=a.pos[1]-a.goal[1]<=margin,'shoulder recovery following error')
        if phase in (CATCH,TAKE,WAIT,REVIEW):
            # Confirm both encoders across multiple frames under the same goal.
            tracked=(self.start_encoder-a.pos[1]>=3 and a.pos[1]-a.goal[1]<=23
                     and a.current_load[1]<=200 and a.pos[3]-self.wrist_encoder>=3
                     and abs(a.goal[3]-a.pos[3])<=8)
            if tracked:
                if self.capture_since is None:self.capture_since=t
            else:self.capture_since=None

    def send(self,q,caps=CAPS):
        a=self.a
        phase=self.c.phase
        if phase in STAGES:
            guard(all(q[k]==a.goal[k] for k in (0,2,4)),'unrelated shoulder recovery write')
            if phase==LEAD:
                guard(q[1]==a.goal[1] and a.goal[3]<=q[3]<=2357 and a.pos[1]-a.goal[1]<=24,
                      'wrist lead range')
                if q[3]-a.pos[3]>18 or q[3]>a.goal[3] and a.current_load[3]+8*(q[3]-a.goal[3])>160:
                    self.pending_wrist=(q[3],self.last)
                    self.scale=0.
                    return False
            elif phase in (UNLOAD,RESTORE):
                guard(q[3]==a.goal[3] and a.goal[1]<=q[1]<=min(self.relax_to,a.pos[1]),
                      'shoulder relief direction')
            elif phase==TAKE:
                guard(q[3]==a.goal[3] and Q[1]-2<=q[1]<=a.goal[1] and a.pos[1]-q[1]<=27,
                      'shoulder take-up range')
                # Last loaded trial increased about eight load units per count.
                # Stop issuing lower targets before the measured drive ceiling.
                if q[1]<a.goal[1] and a.current_load[1]+8*(a.goal[1]-q[1])>=225:
                    self.phase(WAIT,self.last)
                    return False
            else:guard(q==a.goal,'shoulder recovery idle write')
        if phase=='rise' and q[1]<a.goal[1] and a.goal[1]>1490:
            if a.pos[1]-q[1]>24 or a.current_load[1]>=225:
                self.pending_shoulder=(q[1],self.last)
                self.scale=0.
                return False
        return super().send(q,caps)

    def advance(self,t,dt,ceiling):
        if self.pending_wrist is not None:
            next_goal,since=self.pending_wrist
            if (next_goal-self.a.pos[3]>18
                    or self.a.current_load[3]+8*(next_goal-self.a.goal[3])>160):
                guard(t-since<.50,'wrist did not follow during shoulder lead')
                return
            self.pending_wrist=None
        if self.pending_shoulder is not None:
            next_goal,since=self.pending_shoulder
            if self.a.pos[1]-next_goal>24 or self.a.current_load[1]>=225:
                guard(t-since<.50,'shoulder did not follow on rejoin')
                return
            self.pending_shoulder=None
        super().advance(t,dt,ceiling)

    def arrived(self,t):
        phase=self.c.phase
        if phase==UNLOAD:
            self.wrist(t)
        elif phase==LEAD:
            self.phase(CATCH,t)
        elif phase==TAKE:
            self.phase(WAIT,t)
        elif phase==RESTORE:
            guard(self.a.goal[1]==self.relax_to and self.a.pos[1]-self.a.goal[1]<self.restore_gap
                  and self.a.current_load[1]<self.restore_load,'shoulder relief unconfirmed')
            self.stop('shoulder did not follow; new shoulder demand withdrawn')
            raise RuntimeError(self.c.reason)
        else:super().arrived(t)

    def restore_shoulder(self,t):
        a=self.a
        self.relax_to=self.pre_take_goal
        self.restore_gap=a.pos[1]-a.goal[1]
        self.restore_load=a.current_load[1]
        self.axis_plan(RESTORE,1,self.relax_to,t)

    def run(self,t,d):
        super().run(t,d)
        if self.confirm:return
        a=self.a
        phase=self.c.phase
        age=t-self.c.arrived
        if phase==SETTLE and age>=.45:
            if a.pos[1]-a.goal[1]<=24:self.wrist(t)
            else:
                self.relax_to=min(Q[1]+3,a.pos[1]-22)
                self.axis_plan(UNLOAD,1,self.relax_to,t)
        elif phase in (CATCH,WAIT,REVIEW):
            if phase==REVIEW:
                guard(age<.55,'shoulder take-up did not settle')
                if self.review_count<3:return
                if a.pos[1]>=1579 and (a.current_load[1]>=225 or age>=.30):
                    self.review_ceiling=max(224,a.current_load[1])
                    self.restore_shoulder(t)
                    return
            if self.capture_since is not None and t-self.capture_since>=.08:
                points=waypoints()
                points[0][0][3]=max(points[0][0][3],a.goal[3])
                self.plan('rise',points,t)
                return
            if phase==REVIEW or age<.55:return
            if (phase==CATCH and a.pos[3]-self.wrist_encoder>=3 and abs(a.goal[3]-a.pos[3])<=8
                    and a.current_load[1]<=min(216,self.pre_wrist_load+4)):
                self.take_used=True
                self.pre_take_goal=a.goal[1]
                target=max(Q[1]-2,a.pos[1]-27)
                self.axis_plan(TAKE,1,min(a.goal[1],target),t)
            elif phase==WAIT and a.goal[1]<self.pre_take_goal:
                self.restore_shoulder(t)
            else:
                raise RuntimeError('shoulder did not follow after wrist lead')
