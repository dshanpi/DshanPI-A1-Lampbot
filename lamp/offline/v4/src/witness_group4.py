"""Measured shoulder withdrawal, then an optional attended three-joint pull."""
from lamp_arm import guard
from trajectory4 import CAPS,diff,rise
from witness_path4 import WitnessShow
from witness_free4 import FreeTrial

Q=[2021,1553,2898,2357,2636]
P=[2025,1580,2924,2359,2631]
RELIEVED=[2021,1558,2898,2357,2636]
PULL=[2021,1555,2882,2385,2636]
WITHDRAW='group_withdraw'
PULLING='group_pull'
CATCH='group_catch'
RESTORE='group_restore'
DONE='group_relieved'


class GroupShow(WitnessShow):
    def accepts_extra_start(self,a):
        if getattr(a,'group_free_verified',False) is True:return FreeTrial.accepts(a)
        recent=a.goal==Q and 212<=a.current_load[1]<=232
        restored=(a.goal==RELIEVED and getattr(a,'group_relief_verified',False) is True
                  and a.current_load[1]<=200)
        return ((recent or restored) and getattr(a,'witness_verified',False) is True
                and getattr(a,'stock_verified',False) and getattr(a,'coordinated',False)
                and tuple(a.ids)==(1,2,3,4,5) and a.torque[:5]==[1]*5 and a.active_caps==[1000]*5
                and diff(a.pos,P)<=1 and min(a.volts)>=5 and max(a.temp)<38
                and all(0<=a.current_load[k]<=m for k,m in ((0,56),(2,240),(3,48),(4,60)))
                and all(r[0]==g and not r[1] and not any(r[4:]) for r,g in zip(a.feedback,a.goal)))

    def lift(self,t):
        a=self.a
        self.free_trial=None
        if getattr(a,'group_free_verified',False) is True:
            self.free_trial=FreeTrial(self,t)
            a.group_free_verified=False
            return
        self.initial_shoulder=(a.pos[1]-a.goal[1],a.current_load[1])
        self.clear_at_start=getattr(a,'group_clear',False) is True
        self.group_result=''
        if a.goal==RELIEVED:
            a.group_relief_verified=False
            self.elapsed=0.
            self.arrival_speeds=None
            self.phase(WITHDRAW,t)
        else:self.plan(WITHDRAW,[(RELIEVED,16)],t)

    def held(self,t,reason):
        self.group_result=self.c.reason=reason
        self.phase(DONE,t)
        self.c.mode='pause'
        self.finished=True

    def begin_pull(self,t):
        a=self.a
        guard(a.goal==RELIEVED and all(r[0]==g and not r[1] and not r[5] for r,g in zip(a.feedback,a.goal))
              and a.pos[1]-a.goal[1]<=24 and a.current_load[1]<=200,'group shoulder relief unconfirmed')
        if self.initial_shoulder[0]>24:
            guard(a.pos[1]-a.goal[1]<=self.initial_shoulder[0]-2
                  and a.current_load[1]<=self.initial_shoulder[1]-16,'group shoulder relief unconfirmed')
        if not self.clear_at_start or getattr(a,'group_clear',False) is not True:
            self.held(t,'shoulder withdrawal verified')
            return
        self.origin=a.pos[:]
        self.effort=min(336,a.current_load[2]+112)
        self.lowest=a.pos[:]
        self.advances=[0]*5
        self.tracked_since=None
        self.inhibit=''
        self.plan(PULLING,[(PULL,20)],t)

    def safety(self,t):
        super().safety(t)
        if self.free_trial:
            self.free_trial.safety(t)
            return
        a=self.a
        ph=self.c.phase
        if ph not in (WITHDRAW,PULLING,CATCH,RESTORE):return
        guard(a.goal[0]==Q[0] and a.goal[4]==Q[4] and abs(a.pos[0]-Q[0])<=8 and abs(a.pos[4]-Q[4])<=10
              and abs(a.pos[3]-a.goal[3])<=25 and a.current_load[3]<225,'group other joints')
        if ph==WITHDRAW:
            guard(a.goal[2:]==Q[2:] and abs(a.pos[2]-P[2])<=2 and a.current_load[2]<=255
                  and a.current_load[1]<=232 and -2<=a.pos[1]-a.goal[1]<=28,'group withdrawal feedback')
            return
        guard(getattr(a,'group_clear',False) is True,'group clearance withdrawn')
        guard(-2<=a.pos[1]-a.goal[1]<=27 and a.pos[2]-a.goal[2]<=50
              and a.current_load[1]<=232 and a.current_load[2]<=348,'group response outside measured envelope')
        if ph in (PULLING,CATCH):
            for k in (1,2):
                if a.goal[k]<RELIEVED[k] and a.pos[k]<self.lowest[k]:
                    self.lowest[k]=a.pos[k]
                    self.advances[k]+=1
            tracking=(all(self.advances[k]>=2 and self.origin[k]-a.pos[k]>=3 for k in (1,2))
                      and a.pos[1]-a.goal[1]<=24 and a.current_load[1]<=216
                      and 0<=a.pos[2]-a.goal[2]<=42 and a.current_load[2]<self.effort
                      and a.pos[3]>=self.origin[3]+3 and abs(a.pos[3]-a.goal[3])<=18)
            if tracking:
                if self.tracked_since is None:self.tracked_since=t
            else:self.tracked_since=None

    def send(self,q,caps=CAPS):
        if self.free_trial:return self.free_trial.send(q,caps)
        a=self.a
        ph=self.c.phase
        if ph==WITHDRAW:
            guard(q[1]>=a.goal[1] and q[1]<=min(RELIEVED[1],a.pos[1])
                  and q[0]==Q[0] and q[2:]==Q[2:],'withdrawal direction')
        elif ph==PULLING:
            guard(q[0]==Q[0] and q[4]==Q[4] and PULL[1]<=q[1]<=a.goal[1]
                  and PULL[2]<=q[2]<=a.goal[2] and a.goal[3]<=q[3]<=PULL[3],'group path bounds')
            ds,de=a.goal[1]-q[1],a.goal[2]-q[2]
            if (a.pos[1]-q[1]>25 or a.current_load[1]+8*ds>216
                    or a.current_load[2]+8*de>self.effort or a.pos[2]-q[2]>42
                    or q[3]-a.pos[3]>18 or a.current_load[3]+8*(q[3]-a.goal[3])>160):
                self.inhibit='group feedback limit'
                self.phase(CATCH,self.last)
                return False
        elif ph==RESTORE:
            guard(all(q[k]==self.restore_from[k] for k in (0,3,4))
                  and all(a.goal[k]<=q[k]<=min(RELIEVED[k],a.pos[k]) for k in (1,2)),
                  'group restoration direction')
        return super().send(q,caps)

    def restore(self,t):
        a=self.a
        self.restore_from=a.goal[:]
        self.restore_errors=[a.pos[k]-a.goal[k] for k in (1,2)]
        self.restore_load=a.current_load[:]
        q=a.goal[:]
        q[1:3]=RELIEVED[1:3]
        if q==a.goal:
            self.held(t,'group trial held; no new shoulder or elbow demand')
            return
        guard(all(a.pos[k]>=RELIEVED[k] for k in (1,2) if q[k]!=a.goal[k]),'restoration would reverse encoder')
        self.plan(RESTORE,[(q,18)],t)

    def arrived(self,t):
        if self.free_trial:
            if not self.free_trial.arrived(t):super().arrived(t)
            return
        a=self.a
        if self.c.phase==WITHDRAW:self.begin_pull(t)
        elif self.c.phase==PULLING:self.phase(CATCH,t)
        elif self.c.phase==RESTORE:
            for k in (1,2):
                amount=RELIEVED[k]-self.restore_from[k]
                if amount:
                    guard(a.goal[k]==RELIEVED[k] and a.feedback[k][0]==RELIEVED[k]
                          and a.pos[k]-a.goal[k]<self.restore_errors[k-1]
                          and a.current_load[k]<self.restore_load[k],'group restored effort unconfirmed')
            self.held(t,'group did not track; new shoulder and elbow demand withdrawn')
        else:super().arrived(t)

    def run(self,t,d):
        super().run(t,d)
        if self.confirm or self.finished:return
        if self.free_trial:
            self.free_trial.run(t)
            return
        a=self.a
        if self.c.phase==WITHDRAW and not self.path and t-self.c.arrived>=.24:
            self.begin_pull(t)
        elif self.c.phase==CATCH:
            if (not self.inhibit and self.tracked_since is not None and t-self.tracked_since>=.10
                    and a.goal==PULL):
                self.broke_away=True
                # Maintain the achieved elbow deflection during the first
                # shoulder/pitch transfer. Resume the original upper arc once
                # the path has brought the wrist to its measured corridor.
                self.plan('rise',[([2018,1540,2882,2400,2640],28),
                                 ([2018,1520,2882,2443,2640],36),
                                 ([2018,1490,2882,2620,2640],36)]+rise()[8:],t)
            elif t-self.c.arrived>=.50:self.restore(t)
