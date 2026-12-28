"""Attended, one-shot path from the measured 2924 hold. No direct bus writes."""
import math
from lamp_arm import guard
from scene4 import Show
from trajectory4 import CAPS,LOOK,diff,rise

START=[2025,1572,2898,2309,2631]
MEASURED=[2025,1581,2924,2324,2633]
STATIC_REASONS=('witness elbow static effort','witness elbow travel budget','elbow did not catch up')


def waypoints():
    # Reverse the measured shoulder/pitch corridor with the elbow target held.
    # The first new elbow pull follows the measured upper arc only if feedback
    # confirms breakaway. The former stall itself is never a waypoint.
    return [([2018,1540,2898,2340,2640],32),
            ([2018,1520,2898,2443,2640],40),
            ([2018,1492,2898,2605,2640],40),
            ([2018,1490,2898,2620,2640],24),
            ([2019,1492,2882,2622,2638],20)]+rise()[8:]


class WitnessShow(Show):
    def accepts_extra_start(self,a):
        return (getattr(a,'witness_verified',False) is True and getattr(a,'stock_verified',False)
                and getattr(a,'coordinated',False) and tuple(a.ids)==(1,2,3,4,5)
                and a.torque[:5]==[1]*5 and a.active_caps==[1000]*5
                and a.goal==START and diff(a.pos,MEASURED)<=1
                and all(r[0]==g and not r[1] and not r[4] and not r[5] for r,g in zip(a.feedback,a.goal))
                and min(a.volts)>=5 and max(a.temp)<38
                and all(l<=cap for l,cap in zip(a.current_load,(40,104,240,154,48))))

    def __init__(self,c,t):
        # Also check here: an ordinary Show admits other taught starting poses.
        guard(self.accepts_extra_start(c.a),'different witnessed start')
        self.relief_candidate=None
        self.progress_at=None
        self.broke_away=False
        self.pull_load=None
        self.pull_position=None
        self.approach_time=t
        self.approach_position=c.a.pos[2]
        self.closest_position=self.approach_position
        self.approach_load=c.a.current_load[2]
        self.static_since=None
        self.budget_held=False
        self.peak_elbow_load=c.a.current_load[2]
        try:
            super().__init__(c,t)
        finally:
            c.a.witness_verified=False

    def lift(self,t):
        self.plan('rise',waypoints(),t)

    def safety(self,t):
        super().safety(t)
        if self.c.phase!='rise' or self.broke_away:return
        a=self.a
        if a.goal[2]==START[2]:
            # The old target is already inward of the measured encoder. As the
            # shoulder takes weight, the elbow can settle towards it without a
            # new elbow instruction. This is not breakaway on the later pull.
            pos=a.pos[2]
            # Recorded unloading moved up to two encoder counts per 20 ms
            # frame. Account for count quantization and gaps separately.
            dt=t-self.approach_time
            frame_budget=(1+math.ceil(2*dt/.02)) if 0<dt<=.08 else 2
            guard(a.feedback[2][0]==START[2] and START[2]<=pos<=self.closest_position+2
                  and abs(pos-self.approach_position)<=frame_budget and a.current_load[2]<=255,
                  'witness elbow changed before pull')
            if pos<MEASURED[2]-2:
                guard(a.current_load[2]<self.approach_load,'witness unloading unconfirmed')
            self.closest_position=min(self.closest_position,pos)
            self.approach_position,self.approach_time=pos,t
            guard(abs(a.goal[1]-a.pos[1])<=24 and abs(a.goal[3]-a.pos[3])<=25
                  and a.current_load[1]<225 and a.current_load[3]<225,'witness approach tracking')
        else:
            self.peak_elbow_load=max(self.peak_elbow_load,a.current_load[2])
            # Require multiple encoder samples in the commanded direction.
            if min(MEASURED[2],self.pull_position)-a.pos[2]>2:
                if self.progress_at is None:self.progress_at=t
                elif t-self.progress_at>=.04:self.broke_away=True
            else:self.progress_at=None

    def wait_for_feedback(self,t,reason):
        self.scale=0.
        self.recovery.cruise_duration=None
        if self.static_since is None:self.static_since=t
        guard(t-self.static_since<.32,reason)

    def advance(self,t,dt,ceiling):
        a=self.a
        if self.c.phase=='rise' and not self.broke_away and a.goal[2]<START[2]:
            # Stop advancing the entire path while current/lag rises against
            # the previously stationary encoder; keep the last position hold.
            if a.current_load[2]>=min(336,self.pull_load+112):
                self.wait_for_feedback(t,'witness elbow static effort')
                return
            if self.budget_held:
                self.wait_for_feedback(t,'witness elbow travel budget')
                return
        super().advance(t,dt,ceiling)

    def send(self,q,caps=CAPS):
        a=self.a
        if self.c.phase=='rise' and not self.broke_away and q[2]<START[2]:
            if a.goal[2]==START[2]:
                guard(1478<=a.pos[1]<=1508 and 2600<=a.pos[3]<=2645,'witness pull geometry')
                self.pull_load=a.current_load[2]
                self.pull_position=a.pos[2]
            if q[2]<START[2]-16:
                self.budget_held=True
                self.wait_for_feedback(self.last,'witness elbow travel budget')
                return False
        self.static_since=None
        return super().send(q,caps)

    def stop(self,reason):
        a=self.a
        if (str(reason) in STATIC_REASONS and self.c.phase=='rise' and not self.broke_away
                and self.pull_position is not None and START[2]-16<=a.goal[2]<START[2]
                and abs(a.pos[2]-self.pull_position)<=2):
            self.relief_candidate=dict(axis=3,prior_target=START[2],stopped_target=a.goal[2],
                    pull_position=self.pull_position,pull_load=self.pull_load,
                    position=a.pos[2],load=a.current_load[2],peak_load=self.peak_elbow_load,
                    held_goals=a.goal[:],reason=str(reason))
        super().stop(reason)

    def arrived(self,t):
        if self.c.phase=='rise':
            guard(diff(self.a.pos,LOOK)<=22,'end feedback rise')
            self.phase('witness_look',t)
            return
        super().arrived(t)

    def run(self,t,d):
        super().run(t,d)
        if self.c.phase=='witness_look':
            guard(diff(self.a.pos,LOOK)<=22,'witness look drift')
            if not self.confirm and t-self.c.arrived>=1.2:self.returning(t)
