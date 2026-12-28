"""Single free-space trial from the directly observed, unloaded group hold."""
from arrival4 import ArrivalSpeeds
from lamp_arm import guard
from scene4 import Show
from trajectory4 import diff,rise

START=[2021,1558,2898,2381,2636]
FEEDBACK=[2025,1580,2924,2380,2631]
PULSE=[2021,1550,2876,2407,2636]


def transfer():
    return [([2021,1540,2866,2420,2636],24),([2018,1520,2848,2443,2640],32),
            ([2019,1495,2828,2600,2638],36)]+rise()[8:]


class FreeTrial:
    @staticmethod
    def accepts(a):
        return (getattr(a,'witness_verified',False) is True and getattr(a,'group_free_verified',False) is True
                and getattr(a,'group_clear',False) is True and getattr(a,'stock_verified',False)
                and getattr(a,'coordinated',False) and tuple(a.ids)==(1,2,3,4,5)
                and a.torque[:5]==[1]*5 and a.active_caps==[1000]*5 and a.goal==START
                and diff(a.pos,FEEDBACK)<=1 and min(a.volts)>=5 and max(a.temp)<38
                and all(lo<=v<=hi for v,(lo,hi) in zip(a.current_load,((28,56),(172,200),(200,232),(0,32),(36,60))))
                and all(r[0]==g and not r[1] and not any(r[4:]) for r,g in zip(a.feedback,START)))

    def __init__(self,show,t,*,start=None,pulse=None,next_points=None):
        self.start=START[:] if start is None else start[:]
        self.pulse=PULSE[:] if pulse is None else pulse[:]
        self.next_points=transfer() if next_points is None else next_points
        self.s=show
        self.a=a=show.a
        self.origin=a.pos[:]
        self.lowest=a.pos[:]
        self.advances=[0]*5
        self.last_progress=[t]*5
        self.since=None
        self.clipped=set()
        self.started=t
        self.restore_to=None
        show.settled_targets=None
        show.group_result=''
        show.plan('group_pull',[(self.pulse,17)]+self.next_points,t)

    def safety(self,t):
        a,s=self.a,self.s
        guard(getattr(a,'group_clear',False) is True,'group clearance withdrawn')
        if s.c.phase not in ('group_pull','group_catch','group_restore'):return
        guard(a.goal[0]==self.start[0] and a.goal[4]==self.start[4] and abs(a.pos[0]-self.start[0])<=8
              and abs(a.pos[4]-self.start[4])<=10 and abs(a.pos[3]-a.goal[3])<=25
              and a.current_load[3]<225,'group other joints')
        guard(-2<=a.pos[1]-a.goal[1]<=32 and -2<=a.pos[2]-a.goal[2]<=50
              and a.current_load[1]<265 and a.current_load[2]<=408,'free trial response outside envelope')
        if s.c.phase=='group_restore':return
        for k in (1,2):
            if a.goal[k]<self.start[k] and a.pos[k]<self.lowest[k]:
                self.advances[k]+=1
                self.lowest[k]=a.pos[k]
                self.last_progress[k]=t
        tracked=(all(self.advances[k]>=2 and self.origin[k]-a.pos[k]>=3
                     and t-self.last_progress[k]<=.65 for k in (1,2))
                 and a.pos[1]-a.goal[1]<=29 and a.pos[2]-a.goal[2]<=48
                 and a.current_load[1]<=252 and a.current_load[2]<=396
                 and a.pos[3]-self.origin[3]>=3 and abs(a.pos[3]-a.goal[3])<=18)
        if tracked:
            if self.since is None:self.since=t
        else:self.since=None

    def joint_targets(self,q):
        a=self.a
        step=q[:]
        step[0],step[4]=self.start[0],self.start[4]
        for k,lag,ceiling in ((1,31,256),(2,49,400),(3,18,160)):
            direction=1 if k==3 else -1
            target=min(q[k],self.pulse[k]) if k==3 else max(q[k],self.pulse[k])
            distance=direction*(target-a.goal[k])
            guard(distance>=0,'free trial direction')
            if k in self.clipped or (distance and (direction*(target-a.pos[k])>lag
                    or a.current_load[k]+8*distance>ceiling)):
                self.clipped.add(k)
                target=a.goal[k]
            step[k]=target
        return step

    def follow(self,t,continuous):
        s=self.s
        s.broke_away=True
        if continuous:
            # Preserve the very same curve, clock, scale and velocity through
            # the pulse waypoint. Only the feedback gate changes here.
            s.c.phase='rise'
            s.c.arrived=t
            s.events.append((round(t-s.t0,3),'rise'))
            s.arrival_speeds=ArrivalSpeeds(self.a.goal,t)
        else:s.plan('rise',self.next_points,t)

    def send(self,q,caps):
        s,a=self.s,self.a
        phase=s.c.phase
        if phase=='group_pull':
            crosses=q[1]<self.pulse[1] or q[2]<self.pulse[2] or q[3]>self.pulse[3]
            if crosses and not self.clipped and self.since is not None and s.last-self.since>=.10:
                self.follow(s.last,True)
                return Show.send(s,q,caps)
            permitted=self.joint_targets(q)
            sent=Show.send(s,permitted,caps)
            if crosses and sent:s.phase('group_catch',s.last)
            return sent
        if phase=='group_restore':
            guard(all(q[k]==self.before[k] for k in (0,3,4))
                  and all(a.goal[k]<=q[k]<=self.restore_to[k] and
                          (q[k]==a.goal[k] or q[k]<=a.pos[k]) for k in (1,2)),
                  'restoration would reverse encoder')
        return Show.send(s,q,caps)

    def restore(self,t):
        s,a=self.s,self.a
        self.before=a.goal[:]
        self.preload=a.current_load[:]
        self.errors=[p-g for p,g in zip(a.pos,a.goal)]
        self.restore_to=a.goal[:]
        for k in (1,2):
            # Credit real joint travel. Restore the original supporting
            # deflection around its new encoder without reversing that travel.
            progress=max(0,self.origin[k]-a.pos[k])
            if progress<3:progress=0
            target=min(self.start[k]-progress,a.pos[k])
            self.restore_to[k]=max(a.goal[k],target)
        if self.restore_to==a.goal:
            self.finish()
            return
        s.plan('group_restore',[(self.restore_to,18)],t)

    def finish(self):
        s,a=self.s,self.a
        guard(a.goal==self.restore_to and all(r[0]==q and not r[1] and not r[5]
              for r,q in zip(a.feedback,a.goal)),'free trial restored target readback')
        for k in (1,2):
            if a.goal[k]!=self.before[k]:
                guard(a.pos[k]-a.goal[k]<self.errors[k] and a.current_load[k]<self.preload[k],
                      'free trial restored effort unconfirmed')
        s.settled_targets=a.goal[:]
        s.held(s.last,'free trial did not track; added demand withdrawn at measured posture')

    def arrived(self,t):
        if self.s.c.phase=='group_restore':
            self.finish()
            return True
        return False

    def run(self,t):
        s=self.s
        if s.c.phase=='group_pull' and t-self.started>7:
            s.phase('group_catch',t)
        elif s.c.phase=='group_catch':
            if self.since is not None and t-self.since>=.10 and t-s.c.arrived>=.10:
                self.follow(t,False)
            elif t-s.c.arrived>=.55:self.restore(t)
