"""Coordinated lift after the prior commanded withdrawal and a fresh supply review."""
import time

from lamp_arm import guard
from trajectory4 import diff,rise
from witness_free4 import FreeTrial
from witness_group4 import GroupShow
from witness_withdraw4 import END as START

SOURCE=1798293280047311399


class ReviewedTrial(FreeTrial):
    def joint_targets(self,q):
        step=super().joint_targets(q)
        # Keep a stalled axis just inside the existing non-following watchdog
        # so the bounded restore can unwind our added demand under its guard.
        # Encoder travel advances both anchors, freeing the full pulse.
        for k,limit in ((1,20),(2,27),(3,21)):
            travel=min(abs(step[k]-self.s.anchor_goal[k]),abs(step[k]-self.s.anchor[k]))
            if travel>=limit:
                self.clipped.add(k)
                step[k]=self.a.goal[k]
        return step


class ReviewedShow(GroupShow):
    def accepts_extra_start(self,a):
        return (getattr(a,'group_review_verified',False) is True and getattr(a,'group_clear',False) is True
                and getattr(a,'witness_verified',False) is True and getattr(a,'stock_verified',False)
                and a.coordinated and tuple(a.ids)==(1,2,3,4,5) and a.torque[:5]==[1]*5
                and a.active_caps==[1000]*5 and a.goal==START and diff(a.pos,a.snapshot['ticks'])<=1
                and all(lo<=p-q<=hi for p,q,(lo,hi) in zip(a.pos,START,((-8,8),(-1,23),(-1,26),(-8,8),(-10,10))))
                and min(a.volts)>=5 and max(a.volts)<=5.9 and max(a.temp)<38
                and all(0<=x<=m for x,m in zip(a.current_load,(88,200,232,112,112)))
                and all(r[0]==g and not r[1] and not any(r[4:]) for r,g in zip(a.feedback,START)))

    def lift(self,t):
        a=self.a
        a.group_review_verified=False
        # The supported axes have moved closer to their held references since
        # withdrawal. Base the initial deflection on their encoders, then blend
        # into the original taught upper arc on the same trajectory clock.
        pulse=START[:]
        pulse[1]=max(1520,min(START[1]-5,a.pos[1]-30))
        pulse[2]=max(2848,min(START[2]-8,a.pos[2]-48))
        pulse[3]+=26
        join=[2021,min(pulse[1]-1,1530),min(pulse[2]-1,2858),2431,2636]
        points=[(join,24),([2018,min(join[1]-1,1520),min(join[2]-1,2848),2443,2640],32),
                ([2019,1495,2828,2600,2638],36)]+rise()[8:]
        self.free_trial=ReviewedTrial(self,t,start=START,pulse=pulse,next_points=points)


def run_reviewed(fd,claim,check,h):
    from witness4 import run_trial
    check()
    guard(claim.get('cmd')=='witness_reviewed4' and claim.get('mode')=='resume-lift'
          and claim.get('witness_seq')==SOURCE,'reviewed motion source')
    supply_review(h,time.monotonic())
    return run_trial(fd,claim,check,h,ReviewedShow)



def supply_review(h,now):
    review=h.get('resume_review') or {}
    passive=review.get('passive') or {}
    guard(passive.get('seconds',0)>=119.5 and passive.get('samples',0)>=150
          and review.get('seconds',0)>=4 and review.get('rounds',0)>=12
          and 0<=now-review.get('end_mono',-1e9)<=.50
          and len(review.get('minimum_volts',[]))==2 and all(5<=v<=5.9 for v in review['minimum_volts']),
          'continuous supply verification missing or expired')
