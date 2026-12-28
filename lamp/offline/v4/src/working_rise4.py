"""One coordinated pickup from the pitched-wrist support on the owner's bus."""
import time
from collections import deque

from assist_splice4 import AssistedArm
from lamp_arm import guard,within,load
from rise_resume4 import run_rise_path
from servo import sync_positions
from support_rebalance4 import read_frame
from trajectory4 import Curve,DESK,READ,diff,ramp,rise


JOINTS=(1,2,3)  # zero-based shoulder, elbow, pitch
SPEEDS={2:24,3:20,4:32}


def entry(h,assist=False,current_review=False,coupled=False,elbow_start=False,aligned_start=False,taught=False):
    q,p=h['goals'],h['ticks']
    guard(not current_review or assist,'current review requires explicit pickup assist')
    pitch_goal,pitch_position=(3057,3065) if current_review else (3072,3081)
    support=(q[2]==2202 and q[3]==pitch_goal and abs(p[3]-pitch_position)<=2 and abs(p[1]-1757)<=2
             and abs(p[2]-2227)<=2) if assist else (
             q[2] in (2195,2202) and 3088<=q[3]<=3100 and 3094<=p[3]<=3103)
    shoulder_ok=(q[1]==1739 and 1753<=p[1]<=1760)
    if coupled:
        support=(assist and not current_review and q[2]==2202 and q[3]==3050 and
                 abs(p[3]-3058)<=2 and abs(p[2]-2227)<=2)
        shoulder_ok=q[1]==1729 and abs(p[1]-1747)<=2
    if elbow_start:
        support=(assist and coupled and not current_review and q[2]==2202
                 and abs(p[2]-2227)<=2 and (2650 if taught else 2668 if aligned_start else 3010)<=q[3]<=3040 and 4<=p[3]-q[3]<=(15 if taught else 12))
        shoulder_ok=((1499 if aligned_start else 1696)<=q[1]<=1720 and 12<=p[1]-q[1]<=22)
    guard(support and shoulder_ok and q==h['raw_goals'] and q[0]==2037 and q[4]==2588
          and 2223<=p[2]<=2230
          and 0<=p[3]-q[3]<=15 and abs(p[0]-q[0])<=4
          and abs(p[4]-q[4])<=3 and h['torque_on']==h['locked']==[1]*5
          and h['actual_caps']==[1000]*5 and h['load'][1]<=180 and h['load'][2]<=300
          and h['load'][3]<=125 and all(f[0]==g and not f[4] and not f[5]
          for f,g in zip(h['feedback'],q)), 'working rise requires the measured pitched support')


def moves(initial,h):
    return [initial['ticks'][k]-h['ticks'][k] for k in JOINTS]


def unearned(home,origin,goal,pos):
    # Retain the support gained by each joint. Remove only added inward
    # deflection, and never command a sign change in its position error.
    target=goal[:]
    for k in JOINTS:
        target[k]=max(goal[k],min(home[k],pos[k]-max(0,origin[k]-home[k])))
    return target


class Pickup:
    def __init__(self,fd,h,publish,check,clock=time,reader=read_frame,writer=sync_positions):
        self.fd,self.initial,self.publish,self.check=fd,h,publish,check
        self.clock,self.reader,self.writer=clock,reader,writer
        self.goal=h['goals'][:]
        self.h=h
        self.load_at=None
        self.load_encoder=h['ticks'][1]
        self.history=[self.goal[:]]
        self.stop_reason=''
        self.assist=h.get('pickup_assist') is True
        self.allow_current_review=self.assist and h.get('pickup_current_review') is True
        self.current_review=None
        self.high_since=None
        self.high_target=None
        self.high_target_at=None
        self.terminal_target=None
        self.terminal_at=None
        self.terminal_sent=None
        self.review_stop=''
        self.peak_gap=self.peak_drive=self.peak_current=0

    def read(self,phase):
        self.check()
        # Motion (speed and moving flag) is normal during pickup. The
        # original reader still checks a fixed raw packet, voltage, thermal
        # limits, calibration, status and the five torque registers.
        elbow_at=getattr(self,'elbow_at',None)
        guarded=self.assist and (self.high_since is not None or elbow_at is not None) and phase.startswith('working_assist_')
        read_at=self.clock.monotonic()
        def during_read():
            self.check()
            if guarded:
                now=self.clock.monotonic()
                if (now-read_at>=.22 or self.high_since is not None and now-self.high_since>=1.85 or
                        elbow_at is not None and now-elbow_at>=.55 or
                        self.terminal_sent and self.goal[1]==self.terminal_target
                        and now-self.terminal_sent[0]>=.30 and self.terminal_sent[1]-self.h['ticks'][1]<3):
                    self.review_stop='assist time budget expired during feedback review'
        review={'relieving_elbow':True} if phase=='working_retract' and self.initial.get('elbow_start_assist') else {}
        self.h=self.reader(self.fd,during_read,self.publish,self.goal,active=True,require_quiet=False,**review)
        h=self.h
        if self.assist:
            guard(0<=self.clock.time()-h.get('at',0)<.22,'assist requires fresh complete servo feedback')
            if guarded and (h.get('independent_support') or h.get('thermal_review')):
                self.review_stop='electrical or thermal review interrupted loaded assist'
        guard(all(r[5] in (0,1) for r in h['feedback']) and
              abs(h['ticks'][0]-self.initial['ticks'][0])<=3 and
              abs(h['ticks'][4]-self.initial['ticks'][4])<=3,'uncommanded base or roll movement')
        self.publish(dict(h,working_travel=moves(self.initial,h)),phase)
        return h

    def write(self,next_q):
        changes={k+1:next_q[k] for k in JOINTS if next_q[k]!=self.goal[k]}
        guard(within(next_q) and diff(next_q,self.goal)<=2 and
              next_q[0]==self.goal[0] and next_q[4]==self.goal[4],'working packet step')
        if not changes:return
        self.check()
        if self.assist and next_q[1]<self.goal[1]:
            stamp=self.clock.monotonic()
            if self.high_since is None and self.h['ticks'][1]-next_q[1]>=31:
                self.high_since,self.load_encoder=stamp,self.h['ticks'][1]
            if next_q[1]==self.terminal_target:
                self.terminal_sent=stamp,self.h['ticks'][1]
        self.writer(self.fd,changes,SPEEDS)
        self.goal=next_q[:]
        self.history.append(self.goal[:])

    def mechanical_stop(self,h,now,*,review_trigger=False):
        p,q,L=h['ticks'],self.goal,h['load']
        sh,el,wr=moves(self.initial,h)
        current=h['feedback'][1][3]&32767
        gap=p[1]-q[1]
        self.peak_gap=max(self.peak_gap,gap)
        self.peak_drive=max(self.peak_drive,L[1])
        self.peak_current=max(self.peak_current,current)
        if sh< -2 or el< -2 or wr< -3:return 'joint reversed during inward pickup'
        if not (-3<=gap<=(38 if self.assist else 34) and -3<=p[2]-q[2]<=48 and -4<=p[3]-q[3]<=30):
            return 'pickup deflection outside measured window'
        if (L[1]>(316 if self.assist else 288) or
                current>(41 if review_trigger else 40 if self.assist else 37) or L[2]>392 or L[3]>225):
            return 'pickup drive above measured window'
        if self.assist:
            if self.review_stop:return self.review_stop
            if self.terminal_sent and self.terminal_target==q[1]:
                sent,encoder=self.terminal_sent
                if encoder-p[1]<3 and now-sent>=.30:
                    return 'terminal assist packet exceeded its real-time exposure'
            if gap>=31 or L[1]>=260 or current>=29:
                if self.high_since is None or self.load_encoder-p[1]>=3:
                    self.high_since,self.load_encoder=now,p[1]
                    self.high_target=None
                    self.terminal_at=None
                if self.high_target!=q[1]:
                    self.high_target,self.high_target_at=q[1],now
                if self.terminal_target==q[1] and h['feedback'][1][0]==q[1]:
                    if self.terminal_at is None:self.terminal_at=now
                    if now-self.terminal_at>=.20:
                        return 'no measured shoulder travel on the terminal assist packet'
                # A stalled bus reference or an intermediate packet that
                # cannot progress is independently bounded.
                if now-self.high_target_at>=.35:
                    return 'assist shoulder did not progress on the confirmed packet'
                if now-self.high_since>=1.85:
                    return 'assist shoulder exhausted the bounded loaded ramp'
            else:
                self.high_since=self.high_target=None
            return ''
        if p[1]-q[1]>=31 or L[1]>=260 or current>=29:
            if self.load_at is None or self.load_encoder-p[1]>=3:
                self.load_at,self.load_encoder=now,p[1]
            if now-self.load_at>=.55:return 'shoulder remained loaded without measured progress'
        return ''

    def assessed(self,phase):
        h=self.read(phase)
        current=h['feedback'][1][3]&32767
        trigger=(self.allow_current_review and self.current_review is None
                 and current==41 and 31<=h['ticks'][1]-self.goal[1]<=38 and 248<=h['load'][1]<=316
                 and self.packet_confirmed(h) and not h.get('thermal_review') and not h.get('independent_support'))
        reason=self.mechanical_stop(h,self.clock.monotonic(),review_trigger=trigger)
        if reason or not trigger:return h,reason
        review=dict(goal=self.goal[:],axis=2,units='raw register 69; 6.5 mA/count',
                    trigger=self.shoulder_sample(h),confirmations=[],result='pending')
        self.current_review=review
        def report():
            self.publish(dict(h,pickup_shoulder_current=review),'working_assist_current_review')
        report()
        previous=h['at']
        for _ in range(2):
            self.clock.sleep(.018)
            h=self.read('working_assist_current_review')
            review['confirmations'].append(self.shoulder_sample(h))
            if not self.packet_confirmed(h) or h['at']<=previous:
                reason='current confirmation did not match the held packet or was stale'
            else:
                reason=self.mechanical_stop(h,self.clock.monotonic())
            if reason:
                review['result']=reason
                report()
                return h,reason
            previous=h['at']
            report()
        review['result']='two healthy fresh confirmations on held packet'
        report()
        return h,''

    def packet_confirmed(self,h):
        return (h['raw_goals']==h['goals']==self.goal and h['torque_on']==h['locked']==[1]*5
                and all(r[0]==q and not r[4] for r,q in zip(h['feedback'],self.goal)))

    def shoulder_sample(self,h):
        raw=h['feedback'][1][3]
        return dict(at_unix=h['at'],at_monotonic=self.clock.monotonic(),feedback=h['feedback'][1][:],
                    current_register=raw,current_magnitude=raw&32767,position=h['ticks'][1],
                    goal=h['raw_goals'][1],duty=h['load'][1],volts=h['volts'][1],temp=h['temps'][1])

    def segment(self,phase,target,span,ready):
        start=self.goal[:]
        now=self.clock.monotonic()
        previous=began=now
        elapsed=0.
        confirmed=0
        while True:
            h,reason=self.assessed(phase)
            now=self.clock.monotonic()
            if reason:return reason
            dt=min(.045,max(0.,now-previous))
            previous=now
            echoed=all(r[0]==g for r,g in zip(h['feedback'],self.goal))
            if echoed and ready(h):
                confirmed+=1
                if confirmed>=3:return ''
            else:confirmed=0
            if now-began>span+2.:return 'joint displacement not confirmed by encoder'
            if echoed and self.goal!=target:
                p=h['ticks']
                # Spend less trajectory time as measured deflection rises.
                # A long full-frame reread cannot advance the command clock.
                factor=max(.5,min(1.,((45 if self.assist else 38)-(p[1]-self.goal[1]))/10.,
                                  (51-(p[2]-self.goal[2]))/11.))
                step=min(span,elapsed+dt*factor)
                u=ramp(step/span)
                q=[s+round((d-s)*u) for s,d in zip(start,target)]
                if self.assist and target[1]>start[1]:
                    q[1]=min(q[1],max(self.goal[1],p[1]-24))
                if (p[1]-q[1]<=(38 if self.assist else 34) and p[2]-q[2]<=48 and p[3]-q[3]<=30 and
                        diff(q,self.goal)<=2 and abs(q[1]-self.goal[1])<=1):
                    self.write(q)
                    elapsed=step
            self.clock.sleep(.02)

    def retract(self,reason):
        self.stop_reason=reason
        home=self.initial['goals']
        end=self.clock.monotonic()+3.
        while self.clock.monotonic()<end:
            h=self.read('working_retract')
            if not all(r[0]==g for r,g in zip(h['feedback'],self.goal)):
                self.clock.sleep(.035)
                continue
            dest=unearned(home,self.initial['ticks'],self.goal,h['ticks'])
            if self.goal==dest:break
            q=[min(v+1,d) for v,d in zip(self.goal,dest)]
            guard(all(abs(p-n)<=abs(p-g) for p,n,g in zip(h['ticks'],q,self.goal)),
                  'retraction would add position error')
            self.write(q)
            self.clock.sleep(.045)
        h=self.read('working_held')
        guard(all(r[0]==g for r,g in zip(h['feedback'],self.goal)),'held joint reference not confirmed')
        return h,dict(completed=False,reason=reason,goals=self.goal[:],
                      shoulder_current_review=self.current_review,
                      shoulder_peak=dict(gap=self.peak_gap,duty=self.peak_drive,current=self.peak_current),
                      retained_ticks=h['ticks'][:],packets=len(self.history)-1,torque_on=h['torque_on'])

    def run(self):
        home=self.initial['goals']
        q=home[:]
        for k,travel in zip(JOINTS,(16,4,12 if self.allow_current_review else 20)):q[k]-=travel
        if self.assist:
            # 38 counts was observed on the real follower before inward
            # encoder travel. Current duty/current are measured, never set.
            q[1]=max(1719,self.initial['ticks'][1]-38)
            self.terminal_target=q[1]
        def support_ready(h):
            sh,el,wr=moves(self.initial,h)
            issued=[home[k]-self.goal[k] for k in JOINTS]
            return sh>=3 and wr>=4 and el>=-1 and all(x>=n for x,n in zip(issued,(3,1,4)))
        reason=self.segment('working_assist_pickup' if self.assist else 'working_pickup',q,1.65,support_ready)
        if reason:return self.retract(reason)
        q=self.goal[:]
        # Once both supports have moved, hold their actual earned commands.
        # Give the elbow the remainder of its earlier 2195→2183 interval.
        q[2]=2183
        if self.assist:
            self.terminal_target=self.terminal_at=None
            # As the elbow takes up load, taper the earned shoulder's added
            # deflection on the same trajectory clock.
            q[1]=max(q[1],min(home[1],self.h['ticks'][1]-24))
        def joined(h):
            sh,el,wr=moves(self.initial,h)
            if self.assist:return sh>=3 and el>=3 and wr>=4 and home[2]-self.goal[2]>=3
            # Enter the normal curve inside its ordinary support window,
            # not on the static 29-count hold boundary.
            return (sh>=3 and el>=3 and wr>=4 and h['ticks'][1]-self.goal[1]<=27
                    and home[2]-self.goal[2]>=3
                    and h['load'][1]<248 and h['load'][3]<228
                    and (h['feedback'][1][3]&32767)<=32 and
                    all(r[0]==g and not r[5] for r,g in zip(h['feedback'],self.goal)))
        reason=self.segment('working_assist_elbow' if self.assist else 'working_elbow',q,1.05,joined)
        if reason:return self.retract(reason)
        if self.assist:
            reason=self.unwind()
            if reason:return self.retract(reason)
        return self.h,dict(qualified=True,travel=moves(self.initial,self.h),packets=len(self.history)-1,
                           shoulder_current_review=self.current_review,
                           shoulder_peak=dict(gap=self.peak_gap,duty=self.peak_drive,current=self.peak_current))

    def unwind(self):
        """Keep achieved wrist/elbow support; taper only added shoulder strain."""
        start=self.goal[1]
        home=self.initial['goals'][1]
        began=self.clock.monotonic()
        settled=0
        while self.clock.monotonic()-began<2.2:
            h,reason=self.assessed('working_assist_unwind')
            now=self.clock.monotonic()
            if reason:return reason
            sh,el,wr=moves(self.initial,h)
            if sh<2 or el<2 or wr<3:return 'support slipped during assist handoff'
            p=h['ticks'][1]
            confirmed=all(r[0]==g for r,g in zip(h['feedback'],self.goal))
            quiet=confirmed and all(not r[5] for r in h['feedback'])
            normal=(p-self.goal[1]<=27 and h['load'][1]<248 and h['load'][3]<228
                    and (h['feedback'][1][3]&32767)<=32)
            settled=settled+1 if normal and quiet and sh>=3 and el>=3 and wr>=4 else 0
            if settled>=3:return ''
            if confirmed and not normal:
                end=min(home,p-24)
                limit=start+round(max(0,end-start)*ramp((now-began)/.70))
                if self.goal[1]<min(end,limit):
                    q=self.goal[:]
                    q[1]+=1
                    self.write(q)
            self.clock.sleep(.02)
        return 'assist handoff did not reach the normal support window'


class CoupledPickup(Pickup):
    """A bounded continuous approach after the measured shoulder/wrist stroke."""
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.recent=deque()
        self.elbow_at=None
        self.elbow_anchor=None
        self.elbow_peak=0
        self.allow_current_review=False

    def write(self,q):
        if q[2]<self.goal[2] and self.h['ticks'][2]-q[2]>=41 and self.elbow_at is None:
            self.elbow_at=self.clock.monotonic()
            self.elbow_anchor=self.h['ticks'][2]
        super().write(q)

    def movement(self,now):
        p=self.h['ticks']
        # A single encoder count can be quantization. Use an earlier actual
        # sample from this stroke, with commanded inward travel on both axes.
        support=any(old[1]-p[1]>=2 and old[3]-p[3]>=2 and goals[1]>self.goal[1] and goals[3]>self.goal[3]
                    for stamp,old,goals in self.recent if .08<=now-stamp<=.40)
        elbow=any(old[2]-p[2]>=2 for stamp,old,_ in self.recent if .08<=now-stamp<=.40)
        return support,elbow

    def mechanical_stop(self,h,now,*,review_trigger=False):
        reason=super().mechanical_stop(h,now)
        if reason:return reason
        p=h['ticks']
        gap=p[2]-self.goal[2]
        self.elbow_peak=max(self.elbow_peak,h['load'][2])
        if self.goal[2]<2183 or gap>44 or h['load'][2]>364:
            return 'coupled elbow exceeded prior held support'
        while self.recent and now-self.recent[0][0]>.45:self.recent.popleft()
        self.recent.append((now,p[:],self.goal[:]))
        if gap>=41 or h['load'][2]>=340:
            if self.elbow_at is None or self.elbow_anchor-p[2]>=2:
                self.elbow_at,self.elbow_anchor=now,p[2]
            support,elbow=self.movement(now)
            if not support and not elbow:
                return 'coupled elbow load persisted without moving supports'
            if now-self.elbow_at>=.55:
                return 'moving supports did not produce elbow travel'
        else:self.elbow_at=self.elbow_anchor=None
        return ''

    def run(self):
        start=self.initial['goals']
        def knot(delta):
            q=start[:]
            for k,d in zip(JOINTS,delta):q[k]-=d
            return q
        path=Curve(start,[(knot((18,5,12)),22),(knot((27,19,21)),22),
                          (knot((30,19,25)),15)],.62)
        self.terminal_target=max(start[1]-21,self.initial['ticks'][1]-38)
        t0=last=self.clock.monotonic()
        elapsed=0.
        confirmed=0
        shoulder_samples=0
        shoulder_started=False
        while True:
            h,reason=self.assessed('working_assist_coupled')
            now=self.clock.monotonic()
            if reason:return self.retract(reason)
            sh,el,wr=moves(self.initial,h)
            echo=all(r[0]==g for r,g in zip(h['feedback'],self.goal))
            shoulder_samples=shoulder_samples+1 if echo and sh>=3 and start[1]>self.goal[1] else 0
            shoulder_started=shoulder_started or shoulder_samples>=3
            earned=(sh>=3 and el>=3 and wr>=4 and all(start[k]-self.goal[k]>=3 for k in JOINTS))
            confirmed=confirmed+1 if echo and earned else 0
            if confirmed>=3:break
            if now-t0>path.duration+1.8:
                return self.retract('coupled stroke ended without three measured joint displacements')
            dt=max(0.,min(.04,now-last))
            last=now
            if echo:
                p=h['ticks']
                factor=max(.65,min(1.,(46-(p[1]-self.goal[1]))/10.,
                                    (52-(p[2]-self.goal[2]))/10.))
                next_time=min(path.duration,elapsed+dt*factor)
                q=path.sample(next_time)
                # The elbow can wait while shoulder and pitch keep moving;
                # never catch up with a larger packet when its gate opens.
                q[1]=max(q[1],p[1]-38,self.goal[1]-1)
                if not shoulder_started:q[1]=max(q[1],self.terminal_target)
                q[2]=max(q[2],p[2]-44,self.goal[2]-1)
                q[3]=max(q[3],p[3]-30,self.goal[3]-2)
                if q[2]<self.goal[2] and p[2]-q[2]>=41 and not any(self.movement(now)):
                    q[2]=self.goal[2]
                self.write(q)
                elapsed=next_time
            self.clock.sleep(.02)
        self.terminal_target=self.terminal_at=self.terminal_sent=None
        reason=self.unwind()
        if reason:return self.retract(reason)
        receipt=dict(qualified=True,travel=moves(self.initial,self.h),packets=len(self.history)-1,
                     elbow_peak_duty=self.elbow_peak,
                     shoulder_peak=dict(gap=self.peak_gap,duty=self.peak_drive,current=self.peak_current))
        return self.h,receipt


class SupportedElbowRise(Pickup):
    """Transfer load toward the taught shoulder/wrist angles on one clock."""
    def run(self):
        start=self.goal[:]
        dest=start[:]
        # This approach knot was traversed on the earlier successful rise.
        dest[1],dest[3]=rise()[-2][0][1],rise()[-2][0][3]
        taught=self.initial.get('taught_support') is True
        pitch_ready=taught and abs(self.initial['ticks'][3]-2670)<=3
        if pitch_ready:dest[1]=rise()[-1][0][1]  # Gravity-compensated shoulder command at LOOK.
        if taught:dest[3]=start[3] if pitch_ready else 2655  # Command offset for the demonstrated 2670 wrist angle.
        shoulder_lead=40 if taught else 38
        elbow_lead=52 if taught else 50
        dest[2]=2160
        # On the final pitch approach use the achieved shoulder support as
        # an anchor. Asking it to start again adds load before elbow pickup.
        anchored=(not taught and self.initial.get('alignment_only') is True
                  and abs(self.initial['ticks'][3]-dest[3])<=60
                  and 0<=self.initial['ticks'][1]-dest[1]<=122)
        if anchored:dest[1]=start[1]
        path=Curve(start,[(dest,30)],.72)
        previous=began=self.clock.monotonic()
        elapsed=0.
        anchor=self.initial['ticks'][:]
        since=[None]*5
        burst=None
        high=None
        peak_since=None
        shoulder_confirmed_at=None
        peak_gap=peak_duty=peak_current=0
        missed=self.initial.get('alignment_only') is True
        stable=0
        shift_from=None
        shifted=False
        while True:
            h=self.read('working_supported_elbow')
            now=self.clock.monotonic()
            dt=min(.065,max(0.,now-previous))
            previous=now
            p=h['ticks']
            sh,el,wr=moves(self.initial,h)
            gap=[v-q for v,q in zip(p,self.goal)]
            currents=[r[3]&32767 for r in h['feedback']]
            if taught and 48<currents[1]<=52 and gap[1]<=shoulder_lead and self.packet_confirmed(h):
                # Wait on the same command for a fresh current sample. Do not
                # increment any target during a transient breakaway spike.
                if shoulder_confirmed_at is None:shoulder_confirmed_at=now
                if now-shoulder_confirmed_at<.11 and h['load'][2]<300 and currents[2]<40:
                    self.clock.sleep(.025)
                    continue
            else:shoulder_confirmed_at=None
            peak_gap=max(peak_gap,gap[2])
            peak_duty=max(peak_duty,h['load'][2])
            peak_current=max(peak_current,currents[2])
            self.peak_gap=max(self.peak_gap,gap[1])
            self.peak_drive=max(self.peak_drive,h['load'][1])
            self.peak_current=max(self.peak_current,currents[1])
            reason=''
            if (min(sh,el,wr)<-3 or min(gap[1:4])< -6 or gap[1]>shoulder_lead+1 or gap[2]>elbow_lead or gap[3]>30
                    or h['load'][1]>(336 if taught else 324) or h['load'][2]>(432 if taught else 416) or h['load'][3]>248
                    or currents[1]>48 or currents[2]>(70 if taught else 65)):
                reason=('support transfer exceeded measured joint envelope: gaps=%s PWM=%s current=%s'
                        %(gap[1:4],h['load'][1:4],currents[1:4]))
            # Allow each support its own breakaway time. A held endpoint
            # needs no continuing motion once it has carried its share.
            for k,limit in ((1,35),(3,26)):
                if gap[k]<limit or p[k]<=anchor[k]-2:
                    since[k]=None
                    anchor[k]=p[k]
                elif since[k] is None:since[k]=now
                elif now-since[k]>.7:
                    if k==1 and not shifted and missed and p[3]-dest[3]>40:
                        # Move the wrist farther into its taught support angle
                        # while the shoulder sheds only the extra deflection.
                        shift_from=p[3]
                        shifted=True
                        since[k]=None
                    elif k!=1 or shift_from is None:
                        reason='support joint %d stalled under load'%(k+1)
            if now-began>path.duration*2+5:reason='taught support approach timed out'
            if reason:break
            echo=self.packet_confirmed(h)
            if not echo:
                self.clock.sleep(.018)
                continue
            if sh>=4 and wr>=4 and burst is None and not missed:
                burst=(p[2],now)
            # After a physically unproductive pulse, change the geometry
            # before any further elbow effort. This occurs at most once.
            shoulder_supported=(abs(p[1]-self.initial['ticks'][1])<=2 if anchored else sh>=3)
            wrist_supported=abs(wr)<=2 if pitch_ready else wr>=4
            if anchored and not shoulder_supported:
                reason='retained shoulder support moved before elbow pickup'
                break
            # Stop advancing pitch when it reaches the earlier load-bearing
            # interval. Measured steady deflection is included in that test.
            aligned=(abs(p[1]-dest[1])<=21 and abs(p[3]-dest[3])<=18)
            if taught:
                aligned=((abs(p[1]-1504)<=20 or not pitch_ready and sh>=6 and gap[1]<=30) and abs(p[3]-2670)<=12)
            if missed and aligned and burst is None:burst=(p[2],now)
            if burst is None and shoulder_supported and wrist_supported and el>=3:
                stable+=1
                if stable>=3:break
            elif burst is None:stable=0
            if burst is not None:
                if gap[2]>=45 and high is None:high=now
                if gap[2]>=elbow_lead-1 and peak_since is None:peak_since=now
                if el>=3 and shoulder_supported and wrist_supported:stable+=1
                else:stable=0
                if stable>=3:break
                expired=(high is not None and now-high>=.58 or
                         peak_since is not None and now-peak_since>=.18 or now-burst[1]>=1.35)
                if expired:
                    if missed or aligned:
                        reason='elbow did not break away at the supported approach'
                        break
                    missed=True
                    burst=high=peak_since=None
            # Slow the common trajectory if either support falls behind.
            # While collecting a short elbow pulse, retain acquired shoulder
            # support and continue pitch rather than accumulating spring load.
            q=path.sample(min(path.duration,elapsed+dt))
            if (shift_from is not None or q[1]>=p[1]-48 or self.goal[3]==dest[3]) and q[3]>=p[3]-42:
                elapsed=min(path.duration,elapsed+dt)
            if taught:
                # Bring pitch to its support angle early enough to unload the
                # shoulder during breakaway, then retain the earned shoulder.
                q[3]=start[3]+round((dest[3]-start[3])*ramp(elapsed/1.1))
                if burst is not None:q[1]=max(q[1],min(start[1],p[1]-24))
            for k,cap in ((1,shoulder_lead),(3,30)):
                q[k]=max(q[k],p[k]-cap,self.goal[k]-2)
                q[k]=min(q[k],self.goal[k]+1)
            if shift_from is not None:
                q[1]=min(self.goal[1]+1,max(self.goal[1],p[1]-22))
                if shift_from-p[3]>=48 or abs(p[3]-dest[3])<=14:
                    shift_from=None
                    since[1]=None
            target=max(dest[2],p[2]-(elbow_lead if burst is not None else 28))
            q[2]=max(self.goal[2]-1,min(self.goal[2]+1,target))
            self.write(q)
            self.clock.sleep(.018)
        h,receipt=self.retract(reason or 'remove temporary breakaway preload')
        receipt.update(elbow_peak_gap=peak_gap,elbow_peak_duty=peak_duty,elbow_peak_current=peak_current)
        if reason:return h,receipt
        shoulder_ok=abs(h['ticks'][1]-self.initial['ticks'][1])<=2 if anchored else moves(self.initial,h)[0]>=3
        wrist_travel=moves(self.initial,h)[2]
        wrist_ok=abs(wrist_travel)<=2 if pitch_ready else wrist_travel>=4
        if (not shoulder_ok or not wrist_ok or moves(self.initial,h)[1]<3 or
                h['ticks'][2]-self.goal[2]>30):
            receipt['reason']='elbow travel did not persist after removing starting preload'
            return h,receipt
        return h,dict(receipt,qualified=True,travel=moves(self.initial,h))


class SideObservedPickup(Pickup):
    """Use an independent view of the joint before entering the taught rise."""
    gap_limit=60
    # In the reference run the stationary interval began at a 47-count gap;
    # .64 s included the approach to 60, not another .64 s at peak drive.
    loaded_gap=47
    stall_seconds=.64

    @classmethod
    def limit_reason(cls,h,gap,travel):
        duty=h['load'][2]
        current=h['feedback'][2][3]&32767
        if current>64:return f'elbow current {current} exceeds 64'
        if duty>404:return f'elbow PWM {duty} exceeds 404'
        if gap>cls.gap_limit:return f'elbow position gap {gap} exceeds {cls.gap_limit}'
        if max(h['load'][1],h['load'][3])>320:return 'support joint drive exceeded 320'
        if travel< -2:return 'reverse elbow travel'
        return ''

    def run(self):
        initial=self.initial
        q0=initial['goals']
        guard(q0==[2037,1495,2202,2657,2588] and diff(initial['ticks'],[2039,1513,2227,2670,2590])<=3,
              'side camera origin changed')
        baseline=load('side-view-live.json')
        def fresh(v):
            return v.get('valid') and 0<=self.clock.time()-v['at']<.5
        guard(fresh(baseline),'no side camera at pickup')
        previous=began=self.clock.monotonic()
        elapsed=0.
        witnessed=[]
        hold_started=None
        duty_peak=current_peak=gap_peak=0
        reason='no paired elbow travel'
        while True:
            h=self.read('working_side_pickup')
            now=self.clock.monotonic()
            view=load('side-view-live.json')
            if not fresh(view) or max(abs(a-b) for a,b in zip(baseline['fixed'],view['fixed']))>2:
                reason='side view became stale or camera shifted'
                break
            travel=initial['ticks'][2]-h['ticks'][2]
            angle=abs(view['angle']-baseline['angle'])
            gap=[p-g for p,g in zip(h['ticks'],self.goal)]
            duty=h['load'][2]
            current=h['feedback'][2][3]&32767
            duty_peak=max(duty_peak,duty)
            current_peak=max(current_peak,current)
            gap_peak=max(gap_peak,gap[2])
            limit=self.limit_reason(h,gap[2],travel)
            if limit:
                reason=limit
                break
            if (travel>=8 and abs(view['ticks'][2]-h['ticks'][2])<=2 and angle>=.70):
                if not witnessed or view['at']>witnessed[-1]:witnessed.append(view['at'])
                if len(witnessed)>=3:break
            else:witnessed=[]
            capped=duty>=392 or current>=60
            if self.packet_confirmed(h) and (capped or gap[2]>=self.loaded_gap) and hold_started is None:
                hold_started=now
            if now-began>=2.3 or (hold_started is not None and now-hold_started>=self.stall_seconds):
                reason='elbow travel not optically confirmed before pickup deadline'
                break
            dt=min(.055,now-previous)
            previous=now
            if self.packet_confirmed(h):
                t=min(1.5,elapsed+dt)
                u=ramp(min(1.,t/1.35))
                q=q0[:]
                elbow_span=self.gap_limit-(initial['ticks'][2]-q0[2])
                for k,delta in ((1,7),(2,elbow_span),(3,4)):
                    q[k]=max(q0[k]-round(delta*u),self.goal[k]-2)
                if capped:q[2]=self.goal[2]
                q[2]=max(q[2],h['ticks'][2]-self.gap_limit)
                self.write(q)
                elapsed=t
            self.clock.sleep(.015)
        h,receipt=self.retract(reason)
        receipt.update(elbow_peak_gap=gap_peak,elbow_peak_duty=duty_peak,elbow_peak_current=current_peak)
        if len(witnessed)>=3 and initial['ticks'][2]-h['ticks'][2]>=8:
            view=load('side-view-live.json')
            if fresh(view) and abs(view['angle']-baseline['angle'])>=.70:
                receipt.update(qualified=True,travel=moves(initial,h))
        return h,receipt


def run(fd,initial_frame,publish,check):
    """Run under the existing exclusive owner. Never enables or releases torque."""
    check()
    h=read_frame(fd,check,publish,initial_frame['goals'],active=True,require_quiet=False)
    alignment=initial_frame.get('alignment_only') is True
    elbow_start=alignment or initial_frame.get('elbow_start_assist') is True
    coupled=elbow_start or initial_frame.get('coupled_lift') is True
    assist=coupled or initial_frame.get('pickup_assist') is True
    current_review=not coupled and initial_frame.get('pickup_current_review') is True
    taught=initial_frame.get('taught_support') is True
    side=initial_frame.get('side_observed') is True
    if not side:entry(h,assist,current_review,coupled,elbow_start,alignment,taught)
    h=dict(h,taught_support=taught,pickup_assist=assist or side,elbow_start_assist=elbow_start or side,alignment_only=alignment,pickup_current_review=current_review)
    guard(diff(initial_frame['ticks'],h['ticks'])<=3,'pickup source drift')
    controller=SideObservedPickup if side else SupportedElbowRise if elbow_start else CoupledPickup if coupled else Pickup
    pickup=controller(fd,h,publish,check)
    support,receipt=pickup.run()
    if not receipt.get('qualified'):return support,receipt
    arm=AssistedArm(fd,support,check)
    arm.retain_sensor_scan=True
    # These are the original loaded approach and final look waypoints.
    path=Curve(arm.goal,rise()[-2:],.84)
    source=dict(seq=initial_frame['seq'],show_after_rise=dict(style='greet',seconds=initial_frame.get('seconds',60)))
    last={}
    def report(frame,phase,*args):
        if phase=='read':
            last.update(frame)
        publish(frame,phase,*args)
    run_rise_path(fd,check,report,source,arm,path,0.,assisted=True)
    guard(last.get('look_reached') and last.get('show_outcome') in ('no_person','lost_person','followed')
          and last['raw_goals']==READ and diff(last['ticks'],DESK)<=22
          and last.get('torque_on')==[1]*5,'working rise missing desktop receipt')
    return last,dict(receipt,completed=True,show_outcome=last['show_outcome'],goals=last['raw_goals'],
                     retained_ticks=last['ticks'],torque_on=last['torque_on'])
