"""Hand off from the loaded lift to the normal camera and lighting scene."""
import math
import time
from collections import deque
from contextlib import contextmanager,nullcontext
from types import SimpleNamespace

from lamp_arm import Arm, RANGE, guard, load, pack, store
from desk_thermal4 import DESK_TRIP_C, valid_desk_temperatures
from light_program import select
from powerwatch4 import IDS, sample
from pan_damping import PanCompliance
from center_follow import GAIN, s_curve
from pan4 import TravelPan, WalkingPan, reverse_crawl_blend
from scene4 import Show, check_joint_feedback
from scenes import AXIS
from servo import SceneSpeeds, read, request, sync_positions, word
from desk_dispatch4 import dispatch
from trajectory4 import CAPS, Curve, DESK, FOLD, FOLDED, HIGH, LEFT, LOOK, READ, RIGHT, diff, fold
from witness4 import WitnessArm, WitnessSession


class DeskArm(WitnessArm):
    # Set before WitnessArm.preflight() reads and checks the first frame.
    desk_temp_limit=DESK_TRIP_C
    retain_sensor_scan=True


def look_entry(h):
    guard(h['torque_on']==h['locked']==[1]*5 and h['raw_goals']==HIGH and
          h['actual_caps'] in ([240,360,480,300,300],[1000]*5) and diff(h['ticks'],LOOK)<=28 and
          all(not r[4] and not r[5] for r in h['feedback']), 'look trim entry')


def pan_speed_word(velocity,goal,reference,target,*,shaft_feedback=True):
    direction=1 if target>goal else -1
    lag=max(0,direction*(goal-reference))
    speed=abs(velocity)
    if velocity>0:
        # One-count advances at walking pace should not each start at full
        # slew. Restore the measured cruise setting at 24 counts/s.
        blend=max(0.,min(1.,(speed-12.)/12.))
        crawl=max(6.,speed+min(8.,2.*max(0,lag-3)))
        return min(CAPS[1],round(crawl+(CAPS[1]-crawl)*blend*blend*(3.-2.*blend)))
    if speed<=32:
        crawl=min(CAPS[1],max(6,round(speed+4*max(0,lag-3))))
        if shaft_feedback and velocity<0:
            blend=reverse_crawl_blend(velocity)
            return round(crawl+blend*(78-crawl))
        return crawl
    return min(CAPS[1],max(8,round(1.12*speed+5*lag+3)))


def sample_crawl_position(fd,arm,velocity):
    arm.crawl_position=None
    if not -18.<=velocity<=-3.:
        return
    # The primary snapshot reads ID 1 first. Refresh only its encoder after
    # the other four replies so a breakaway is visible before this write.
    try:
        raw=read(fd,1,56,2)
    except OSError:
        return
    if raw and len(raw)==2:
        position=word(raw)
        if abs(position-arm.pos[0])<=6:
            arm.crawl_position=position


@contextmanager
def motion_acceleration(fd,cancelled,record,axis,value,event):
    """Temporarily set one identified servo's volatile interpolation acceleration."""
    cancelled()
    before=read(fd,axis,41,1)
    guard(before in (bytes([2]),bytes([3]),bytes([value])), 'unexpected '+event)
    setting=bytes([value])
    try:
        if before!=setting:
            request(fd,axis,3,[41,value])
        guard(read(fd,axis,41,1)==setting,event+' readback')
        record(event,dict(prior=before[0],current=value))
        yield
    finally:
        if before!=setting:
            request(fd,axis,3,[41,before[0]])
        guard(read(fd,axis,41,1)==before,event+' restore')
        record(event+'_restored',dict(current=before[0]))


def pan_acceleration(fd,cancelled,record):
    return motion_acceleration(fd,cancelled,record,1,20,'pan_acceleration')


@contextmanager
def temporary_setting(fd,record,axis,reg,stock,update,event,*,intermediate=None,settle=None):
    """Change the selected register bytes, with model, lock and full setting readback."""
    original=read(fd,axis,reg,len(stock))
    locked=read(fd,axis,55,1)
    model=read(fd,axis,3,2)
    if model!=bytes((9,3)) or original!=stock or locked!=bytes((1,)):
        record(event+'_skipped',dict(axis=axis,model=model.hex() if model else None,
               original=original.hex() if original else None))
        yield
        return
    try:
        if intermediate is not None:
            request(fd,axis,3,[reg,*intermediate])
            observed=read(fd,axis,reg,len(stock))
            guard(observed in (original,intermediate),event+' intermediate readback')
            record(event+'_intermediate',dict(axis=axis,setting=observed.hex()))
            selected=settle()
            if selected is not None:
                update=selected
        request(fd,axis,3,[reg,*update])
        actual=read(fd,axis,reg,len(stock))
        guard(actual in (original,update+stock[len(update):]),event+' readback')
        record(event,dict(axis=axis,prior=original[0],current=actual[0],setting=actual.hex(),lock=1))
        yield
    finally:
        for attempt in range(3):
            try:
                request(fd,axis,3,[reg,*original[:len(update)]])
                if read(fd,axis,reg,len(stock))==original and read(fd,axis,55,1)==locked:
                    break
            except OSError:
                if attempt==2:
                    raise
        else:
            raise RuntimeError(event+' restore')
        record(event+'_restored',dict(axis=axis,current=original[0],lock=1))


def pan_start_force(fd,record):
    return temporary_setting(fd,record,1,24,bytes((16,0)),bytes((44,)),'pan_start_force')


@contextmanager
def tracking_gains(fd,record,settle):
    # Position P, D and I occupy registers 21..23. A smaller position
    # error can now overcome static friction after a direction change.
    stock=bytes((32,32,0))
    with temporary_setting(fd,record,1,21,stock,bytes((28,42)),'pan_position_pd'), \
         temporary_setting(fd,record,4,21,stock,bytes((62,50,2)),'pitch_tracking_pid',intermediate=bytes((48,42,0)),settle=settle):
        yield


RAD_PER_TICK=math.tau/4096.
# Effective focal length estimated from this lamp's measured near-centre yaw
# response. Both axes refer to the same raw 640 x 360 image, before rotation.
FOCAL_PX=GAIN/RAD_PER_TICK

def face_bearing(point,pitch_ticks):
    dx,dy=(point[0]-.5)*640,(point[1]-.5)*360
    right=dx*AXIS[0]+dy*AXIS[1]
    down=dx*AXIS[1]-dy*AXIS[0]
    pitch=(pitch_ticks-LOOK[3])*RAD_PER_TICK
    forward=FOCAL_PX*math.cos(pitch)-down*math.sin(pitch)
    vertical=FOCAL_PX*math.sin(pitch)+down*math.cos(pitch)
    yaw=math.atan2(right,forward)
    elevation=math.atan2(vertical,math.hypot(forward,right))
    return -yaw,elevation-pitch

class FromLook(Show):
    # The drive brakes on stale frames at 0.42 s. Keep a short-lived visual
    # association while stationary so one occlusion need not restart a greeting.
    immediate_tracking_review=True
    overlap_tracking_scans=True
    reacquire_after=1.10
    look_dwell=5.

    @staticmethod
    def face_frame(d):
        nose=d.get('nose')
        if (isinstance(nose,(list,tuple)) and len(nose)==2 and
                all(isinstance(v,(float,int)) and .02<v<.98 for v in nose) and
                d.get('confidence',0)>=.70 and d.get('nose_score',0)>.65):
            return dict(d,kind='nose',point=nose)
        return d

    def observe(self,t,d):
        self.pitch_history.append((t,self.a.pos[3]))
        previous=self.last_seen
        d=self.face_frame(d)
        super().observe(t,d)
        if self.last_seen==previous:
            return
        if self.seen[-1][1][0]!='nose':
            self.face_error=None
            self.face_solution=None
            return
        x,y=d['point']
        # Detector coordinates have already been mapped back to the raw frame.
        # Camera down is perpendicular to the calibrated pan axis, toward +X.
        error=(x-.5)*640*AXIS[1]-(y-.5)*360*AXIS[0]
        elapsed=self.last_seen-self.face_stamp
        continuous=0<elapsed<.24
        self.face_error=error
        self.face_stamp=self.last_seen
        pitch=self.pitch_at(self.face_stamp)
        pan=self.follow.pan_at(self.face_stamp)
        if pan is None:
            self.face_solution=None
            return
        yaw,tilt=face_bearing(d['point'],pitch)
        target=pitch+tilt/RAD_PER_TICK
        if continuous:
            # Estimate the person's motion in joint coordinates. Counting
            # our own camera tilt as subject motion causes a twitch on reversal.
            pole=math.exp(-elapsed/.14)
            predicted=self.filtered_pitch+self.subject_pitch_rate*elapsed
            residual=target-predicted
            self.filtered_pitch=predicted+(1.-pole*pole)*residual
            old_rate=self.subject_pitch_rate
            self.subject_pitch_rate=max(-70.,min(70.,old_rate+(1.-pole)**2*residual/elapsed))
            slope=max(-125.,min(125.,(self.subject_pitch_rate-old_rate)/elapsed))
            self.subject_pitch_accel+=elapsed/(.20+elapsed)*(slope-self.subject_pitch_accel)
            self.pitch_rate_peak=max(abs(self.subject_pitch_rate),self.pitch_rate_peak*math.exp(-elapsed/1.4))
        else:
            self.filtered_pitch=target
            self.subject_pitch_rate=self.subject_pitch_accel=self.pitch_rate_peak=0.
        self.face_solution=dict(stamp=self.face_stamp,yaw_deg=round(math.degrees(yaw),3),
                                pitch_deg=round(math.degrees(tilt),3),
                                pan_ticks=round(pan+yaw/RAD_PER_TICK),
                                pitch_ticks=round(pitch+tilt/RAD_PER_TICK),
                                measured_ticks=[round(pan),round(pitch)])

    def pitch_at(self,stamp):
        old_t,old_p=self.pitch_history[0]
        for t,p in self.pitch_history:
            if t>=stamp:
                f=max(0.,(stamp-old_t)/(t-old_t)) if t>old_t else 0.
                return old_p+f*(p-old_p)
            old_t,old_p=t,p
        return old_p

    def angular_measurement(self,t,d):
        pair=super().measurement(t,d)
        if pair and pair[0][0]=='nose':
            yaw,_=face_bearing(d['point'],self.pitch_at(d['stamp']))
            # WalkingPan accepts pixel-equivalent angular error to preserve its
            # tuned timing and jerk limits. Positive base travel is camera left.
            pair=(pair[0],-yaw/RAD_PER_TICK*GAIN)
        return pair

    def measurement(self,t,d):
        d=self.face_frame(d)
        pair=self.angular_measurement(t,d)
        if pair or self.c.phase!='notice' or self.waiting_person:
            return pair
        stamp=d.get('stamp',0.)
        follow=self.follow
        if (not d.get('valid') or d.get('count') not in (1,2) or
                d.get('confidence',0)<.72 or not 0<=t-stamp<=.20 or
                follow.stamp is None or not 0<=stamp-follow.stamp<=.55 or
                follow.goal_at_frame is None or follow.raw is None):
            return None
        # Count resets on a missed pose. Accept a fresh measured landmark
        # early only when its type and camera-motion-corrected location agree.
        pair=self.angular_measurement(t,dict(d,count=3))
        pan=follow.pan_at(stamp)
        if pair and pair[0]==follow.key and pan is not None:
            elapsed=stamp-follow.stamp
            expected=follow.raw+GAIN*(pan-follow.goal_at_frame)+follow.drift*elapsed
            if abs(pair[1]-expected)<=20.+36.*elapsed:
                return pair
        return None

    def accepts_extra_start(self,a):
        return diff(a.pos,LOOK)<=22 and diff(a.goal,HIGH)<=20

    def lift(self,t):
        guard(self.accepts_extra_start(self.a),'look not measured')
        self.elapsed=0.
        self.deadline=t
        self.arrival_speeds=None
        self.neutral=self.a.goal[:]
        self.face_offset=0.
        self.pitch_lead=0.
        self.pitch_lead_rate=0.
        self.settling_pitch=False
        self.pitch_shaft=self.a.pos[3]
        self.pitch_shaft_rate=0.
        self.face_speed=0.
        self.face_acceleration=0.
        self.subject_pitch_rate=self.subject_pitch_accel=self.pitch_rate_peak=0.
        self.filtered_pitch=self.a.pos[3]
        self.face_error=None
        self.face_stamp=-1.
        self.face_clock=t
        self.sent_pitch=None
        self.follow_speed_words={}
        self.pitch_history=deque([(t,self.a.pos[3])],maxlen=32)
        self.face_solution=None
        self.follow=WalkingPan()
        self.cue_lock=-1
        self.welcomed_back=False
        self.missing_since=None
        self.loss_duration=None
        self.played=set()
        self.intent=None
        self.intent_since=t
        self.last_greeting=t
        self.start_cue('stretch',t)
        self.scan_damping=TravelPan()
        self.last_clean_pitch=self.last_extended_pitch=-math.inf
        self.wake_hold=None
        self.wake_repeat=False
        self.pitch_temperature_base=None
        self.pitch_temperature_seen=False
        self.pitch_supply_pair=None
        self.pitch_pair_used=False
        self.pitch_pair_hold=None
        self.pitch_restart=None
        self.settled_bearing=None
        self.pitch_drift_held=False
        self.scan_review_period=.020
        self.phase('waking',t)
        self.c.wake_at=t

    def start_cue(self,name,t,side=1):
        poses={
            'stretch': [(-34,12),(-15,22),(0,0)],
            'hello': [(42,0),(0,0)],
            'recognize': [(-12,-26),(7,-12),(0,0)],
            'lean': [(-18,22),(-12,28),(0,0)],
            'listen': [(-20,-14),(-23,-24),(-16,-24),(0,0)],
            'wonder': [(20,12),(28,21),(12,24),(0,0)],
        }
        pitch,roll=self.neutral[3:]
        rate={'lean':50,'listen':34,'wonder':40}.get(name,68)
        knots=[([*self.neutral[:3],pitch+dp,roll+side*dr],rate) for dp,dr in poses[name]]
        start=[*self.neutral[:3],*self.a.goal[3:]]
        start[3]-=round(self.face_offset+self.pitch_lead)
        self.cue_path=Curve(start,knots,width=.60,local_blends=True)
        self.cue_name=name
        self.cue_started=t
        self.cue_time=0.
        self.cue_last=t
        self.pending_cue=None
        self.events.append((round(t-self.t0,3),name))

    def cue_pose(self,t,pan):
        resting=[pan,*self.neutral[1:]]
        resting[3]+=round(self.face_offset+self.pitch_lead)
        if self.cue_path is None:
            resting[3]=self.a.goal[3]+max(-2,min(2,resting[3]-self.a.goal[3]))
            return resting
        dt=t-self.cue_last
        self.cue_last=t
        # Commit both wrists together. If a packet was withheld, the curve
        # resumes at its last accepted sample instead of racing to catch up.
        if self.pending_cue is not None:
            when,target=self.pending_cue
            if self.a.goal[3:]==target:
                self.cue_time=when
        if self.cue_time>=self.cue_path.duration:
            self.cue_path=None
            self.cue_name=None
            return self.cue_pose(t,pan)
        step=min(.026,dt) if 0<=dt<=.080 else 0.
        when=min(self.cue_time+step,self.cue_path.duration)
        point,_=self.cue_path.evaluate(when)
        point=list(point)
        point[3]+=self.face_offset+self.pitch_lead
        pose=[round(x) for x in point]
        self.pending_cue=(when,pose[3:])
        for i in (3,4):
            pose[i]=self.a.goal[i]+max(-2,min(2,pose[i]-self.a.goal[i]))
        return [pan,*pose[1:]]

    def waking_done(self,t):
        pose=self.cue_pose(t,self.a.goal[0])
        if pose!=self.a.goal:
            self.send(pose)
        return self.cue_path is None and super().waking_done(t)

    def contextual_cue(self,t):
        intent=None
        if self.waiting_person:
            if t-self.last_seen>=3.2:
                intent=('wonder',1)
        elif t-self.last_seen<=.20 and self.follow.raw is not None:
            speed=self.follow.velocity
            subject=getattr(self.follow,'world_rate',0.)
            if abs(speed)>=42. and subject*(1 if speed>0 else -1)>=24.:
                intent=('lean',1 if speed>0 else -1)
            elif abs(speed)<=10. and abs(subject)<=12. and abs(self.follow.raw)<=20.:
                intent=('listen',1)
        if intent!=self.intent:
            self.intent=intent
            self.intent_since=t
        if intent is None or self.cue_path is not None or self.timeout-t<=4.5:
            return
        name,side=intent
        dwell={'lean':.65,'listen':1.2,'wonder':.30}[name]
        if name not in self.played and t-self.intent_since>=dwell and t-self.cue_started>=8.:
            self.start_cue(name,t,side)
            self.played.add(name)

    def pitch_braking_excess(self,age):
        """Remove only the part of the running bias already past a turn."""
        if (self.cue_path is not None or not self.face_solution or self.waiting_person
                or not 0<=age<=.12 or self.pitch_rate_peak<19.
                or not 0.<abs(self.face_speed)<10. or abs(self.pitch_shaft_rate)>10.
                or self.a.current_load[3]>=165):
            return 0.
        sign=math.copysign(1.,self.face_speed)
        rate=sign*self.subject_pitch_rate
        brake=-sign*self.subject_pitch_accel
        if (sign*self.face_acceleration>=0 or brake<14. or not 0<rate<=20.
                or sign*self.pitch_lead<=0):
            return 0.
        # An estimate from the last observed world bearing, independent of
        # the synthetic benchmark. Allow for quantisation near the apex.
        shaft=self.a.pos[3]
        ahead=sign*(shaft-self.filtered_pitch)
        measured=sign*(shaft-self.face_solution['pitch_ticks'])
        excess=min(ahead,measured)-rate*rate/(2.*brake)-1.
        return min(4.,max(0.,excess))

    def update_pitch_lead(self,dt,age,demand):
        # Ease the directional offset across zero without introducing a
        # velocity step. Its amplitude follows recent subject motion.
        predicted=self.face_speed+.12*self.face_acceleration
        # When the world bearing is turning and the planned sweep is
        # already braking, unload the old flank before the zero crossing.
        next_rate=self.subject_pitch_rate+.25*self.subject_pitch_accel
        turning=(abs(self.face_speed)<14. and self.face_speed*self.face_acceleration<0.
                 and abs(next_rate)>4. and self.face_speed*next_rate<0.
                 and self.subject_pitch_accel*self.face_acceleration>0.)
        if turning:
            predicted=next_rate
        # On a small, slow sweep the load starts to reverse before the
        # shaft does. Unload the old direction continuously around the
        # apex, using the observed person's rate rather than shaft noise.
        gentle=(self.cue_path is None and 1.5<self.pitch_rate_peak<9.
                and abs(self.subject_pitch_rate)+abs(self.subject_pitch_accel)>.75)
        if gentle:
            anticipated=self.subject_pitch_rate+.42*max(-9.,min(9.,self.subject_pitch_accel))
        aligned=abs(predicted)>2. and (turning or predicted*self.face_speed>0. or predicted*demand>0.)
        # A turn can already be unloading the old flank when the predicted
        # rate enters the two-count/s deadband. Keep the damped transition
        # moving only while the measured bearing and planner agree with it.
        if (not aligned and self.cue_path is None and self.pitch_rate_peak>=9.
                and self.face_solution is not None and 0<=age<=.16
                and abs(self.face_speed)<6. and abs(self.pitch_lead_rate)>20.):
            direction=math.copysign(1.,self.pitch_lead_rate)
            if (direction*(self.filtered_pitch-self.a.pos[3])>4.
                    and direction*demand>0. and direction*self.face_acceleration>0.):
                predicted=self.pitch_lead_rate
                aligned=True
        excess=self.pitch_braking_excess(age)
        if not self.waiting_person and age<=.22 and (gentle or aligned or excess):
            sign=math.copysign(1.,anticipated if gentle else predicted)
            # A tiny sustained face motion needs less running bias. Keep
            # full take-up through the zero crossing of a wider sweep by
            # using the recent subject speed, not the instantaneous command.
            activity=max(0.,min(1.,(self.pitch_rate_peak-6.)/13.))
            bias=2.5+4.5*activity*activity*(3.-2.*activity)
            end=5.25*math.tanh(anticipated/2.2) if gentle else bias*sign
            if not gentle and self.cue_path is None and sign*self.pitch_lead>bias-1.5:
                # Only compensate a measured loss of shaft speed after
                # the internal interpolator has taken up the reversal.
                ahead=sign*(self.a.feedback[3][0]-self.a.pos[3])
                weight=max(0.,min(1.,(ahead-2.)/4.))
                deficit=sign*(self.face_speed-self.pitch_shaft_rate)
                end+=sign*weight*max(-2.,min(4.,.16*deficit))
            # On the last short return the speed envelope can decay before
            # the shaft breaks away. Retain up to the normal seven counts
            # while the measured bearing is still ahead of a stationary shaft.
            closing=(self.cue_path is None and self.face_solution is not None
                     and 0<=age<=.16 and 9.<=self.pitch_rate_peak<19.
                     and abs(self.subject_pitch_rate)<9. and sign*demand>0.
                     and 0.<sign*self.face_speed<14. and sign*self.pitch_lead>0.
                     and sign*self.face_acceleration>=0.)
            if (closing and abs(self.pitch_shaft_rate)<5.
                    and 4.<sign*(self.filtered_pitch-self.a.pos[3])<=12.
                    and 0<=sign*(self.a.feedback[3][0]-self.a.pos[3])<8):
                end=sign*max(sign*end,min(7.,bias+3.))
            if excess and (not aligned or sign*self.face_speed>0):
                # Only bleed off existing preload. No reverse command from
                # a prediction alone, and no return to a larger offset.
                sign=math.copysign(1.,self.face_speed)
                end=sign*min(sign*self.pitch_lead,bias-excess)
                self.braking_trim=excess
            previous_lead=self.pitch_lead
            error=self.pitch_lead-end
            pole=19.
            decay=math.exp(-pole*dt)
            blend=self.pitch_lead_rate+pole*error
            self.pitch_lead=end+(error+blend*dt)*decay
            self.pitch_lead_rate=(self.pitch_lead_rate-pole*blend*dt)*decay
            if excess and not aligned:
                self.pitch_lead=sign*max(0.,min(sign*previous_lead,sign*self.pitch_lead))
            # When the shaft starts moving, the friction correction recedes.
            # Do not let that withdrawal reverse an advancing face trajectory.
            # Leave braking, intentional reversals and expressive poses alone.
            if (not gentle and self.cue_path is None and not turning
                    and (closing or (sign*self.face_speed>=8. and sign*self.face_acceleration>=0.
                         and sign*self.subject_pitch_rate>0. and sign*demand>0.))
                    and sign*previous_lead>0. and sign*self.pitch_lead>0.):
                release_rate=-.5*abs(self.face_speed)
                if sign*(self.pitch_lead-previous_lead)<release_rate*dt:
                    self.pitch_lead=previous_lead+sign*release_rate*dt
                    self.pitch_lead_rate=sign*max(release_rate,sign*self.pitch_lead_rate)
        else:
            self.pitch_lead_rate=0.
        bounded=max(-145.-self.face_offset,min(145.-self.face_offset,self.pitch_lead))
        if bounded!=self.pitch_lead:
            self.pitch_lead=bounded
            self.pitch_lead_rate=0.

    def settle_pitch_lead(self,dt,age):
        """Close a short residual angle when the bearing has come to rest."""
        anchor=self.settled_bearing
        self.settled_bearing=None
        if (self.face_solution is None or self.waiting_person or self.cue_path is not None
                or not 0<=age<=.20 or abs(self.subject_pitch_rate)>5.
                or abs(self.subject_pitch_accel)>18. or abs(self.face_speed)>14.):
            return False
        shaft=self.a.pos[3]
        ref=self.a.feedback[3][0]
        error=self.filtered_pitch-shaft
        if abs(error)>12. or abs(self.a.goal[3]-ref)>3:
            return False
        # The servo can hold a stationary face on bearing with a few counts
        # of preload. Preserve that accepted *absolute* goal as the planner
        # settles, instead of unwinding the preload against static friction.
        held=self.a.goal[3]-self.neutral[3]-self.face_offset
        # A few counts of creep under a stationary, accepted preload need
        # not start an opposite stroke. Anchor on the *original* bearing and
        # shaft, so a sequence of small subject moves cannot walk the band.
        bearing=self.face_solution.get('pitch_ticks')
        stable=(bearing is not None and age<=.12 and 0<dt<=.055
                and abs(self.subject_pitch_rate)<1. and abs(self.subject_pitch_accel)<3.
                and abs(self.face_speed)<3. and abs(held)<=11.
                and abs(self.face_offset+held)<=145. and self.a.current_load[3]<100
                and self.a.goal[3]==ref and abs(self.filtered_pitch-bearing)<=.5)
        if stable and anchor:
            since,at,origin,packet=anchor
            if (at==bearing and packet==ref and abs(error)<=4.25
                    and abs(bearing-shaft)<=4 and abs(shaft-origin)<=3
                    and min(origin,ref)<=shaft<=max(origin,ref)):
                self.settled_bearing=anchor
                if self.face_clock-since>=.35 and abs(self.pitch_shaft_rate)<35.:
                    self.pitch_lead,self.pitch_lead_rate=held,0.
                    self.pitch_drift_held=abs(error)>2.5
                    return True
        if (abs(error)<=2.5 and abs(self.subject_pitch_rate)<1.
                and abs(self.subject_pitch_accel)<3. and abs(self.face_speed)<3.
                and abs(self.pitch_shaft_rate)<5. and abs(held)<=11.
                and abs(self.face_offset+held)<=145.):
            if stable and not self.settled_bearing:
                self.settled_bearing=(self.face_clock,bearing,shaft,ref)
            self.pitch_lead,self.pitch_lead_rate=held,0.
            return True
        # Use measured travel. Once the interpolator has arrived it can sit
        # several counts off the requested face angle under the head's weight.
        # Build a bounded static offset and retain it when the shaft catches up.
        sign=math.copysign(1.,error)
        remaining=abs(error)-1.25-.12*max(0.,sign*self.pitch_shaft_rate)
        rate=sign*max(0.,min(16.,3.5*remaining))
        self.pitch_lead_rate+=(rate-self.pitch_lead_rate)*(-math.expm1(-dt/.08))
        step=self.pitch_lead_rate*dt
        limit=min(11.,145.-self.face_offset)
        lower=max(-11.,-145.-self.face_offset)
        lead=max(lower,min(limit,self.pitch_lead+step))
        if lead!=self.pitch_lead+step:
            self.pitch_lead_rate=0.
        self.pitch_lead=lead
        return True

    def projected_pitch(self,age):
        projected=self.filtered_pitch+self.subject_pitch_rate*min(.22,age+.14)
        # The filtered velocity lags a change of direction. Extrapolating
        # that stale slope alone drove the wrist beyond both ends of a sweep.
        # Correct only established broad motion, before the ordinary S-curve.
        if self.cue_path is None and self.face_solution is not None and 0<=age<=.16:
            weight=max(0.,min(1.,(self.pitch_rate_peak-12.)/10.))
            projected+=weight*max(-5.,min(5.,.16*self.subject_pitch_accel))
        return projected

    def notice_pose(self,t,pan):
        dt=t-self.face_clock
        self.face_clock=t
        self.settling_pitch=False
        self.pitch_drift_held=False
        shaft=self.a.pos[3]
        if 0<dt<=.080:
            self.pitch_shaft_rate+=(shaft-self.pitch_shaft-dt*self.pitch_shaft_rate)/(.07+dt)
            self.pitch_shaft=shaft
            demand=0.
            age=t-self.face_stamp
            if not self.waiting_person and age<=.22 and t<self.timeout:
                # Include shaft feedback without counteracting an intentional nod.
                cue_pitch=self.a.goal[3]-(self.neutral[3]+self.face_offset+self.pitch_lead)
                shaft=self.a.pos[3]-cue_pitch
                # Follow the estimated world trajectory with the fractional
                # planner. Feeding every shaft breakaway back into the planner
                # at full gain made it brake, then restart, during one sweep.
                nominal=self.neutral[3]+self.face_offset
                projected=self.projected_pitch(age)
                trim=max(-6.,min(6.,.55*(nominal-shaft)))
                demand=self.subject_pitch_rate+2.8*(projected-nominal)+trim
                # A slow moving face used to fall in the same deadband as a
                # stationary one. Preserve feedforward through slow sweeps
                # and park only after recent observed motion has also settled.
                if (self.pitch_rate_peak<1.5 and abs(self.subject_pitch_rate)<.6
                        and abs(self.filtered_pitch-shaft)<4 and abs(projected-nominal)<3):
                    demand=0.
            accepted=self.sent_pitch in (None,self.a.goal[3])
            self.resume_moving_pitch(t,age,demand,accepted)
            self.face_speed,self.face_acceleration=s_curve(self.face_speed,self.face_acceleration,
                    demand if accepted else 0.,dt,62.,165.,900.)
            if accepted:
                target=self.face_offset+self.face_speed*dt
                self.face_offset=max(-145.,min(145.,target))
                self.settling_pitch=t<self.timeout and self.settle_pitch_lead(dt,age)
                if not self.settling_pitch:
                    self.update_pitch_lead(dt,age,demand)
                if self.face_offset!=target:
                    self.face_speed=self.face_acceleration=0.
        else:
            self.face_speed=self.face_acceleration=0.
        if not self.settling_pitch:
            self.settled_bearing=None
        if self.waiting_person:
            if self.missing_since is None:
                self.missing_since=self.last_seen
            self.loss_duration=None
        elif self.missing_since is not None and self.loss_duration is None:
            self.loss_duration=t-self.missing_since
        if not self.waiting_person and self.cue_lock!=self.pan_resumes and self.cue_path is None:
            if self.timeout-t>4.:
                if self.pan_resumes==0:
                    self.start_cue('hello',t)
                    self.last_greeting=t
                elif (not self.welcomed_back and self.loss_duration is not None and self.loss_duration>=1.45 and
                      t-self.last_greeting>=8.):
                    self.start_cue('recognize',t)
                    self.welcomed_back=True
            self.cue_lock=self.pan_resumes
            self.missing_since=None
            self.loss_duration=None
        self.contextual_cue(t)
        pose=self.cue_pose(t,pan)
        self.sent_pitch=pose[3]
        return pose

    def measured_resume_speed(self,axis,t,demand):
        scans=(getattr(self.a,'last_anomaly',None) or {}).get('held_scans',[])
        prior=self.review_velocity.get(axis,0.)
        if len(scans)!=2 or demand*prior<=0 or self.waiting_person or t>=self.timeout:
            return 0.
        first,last=scans
        a,b=first.get('sampled_at'),last.get('sampled_at')
        if a is None or b is None or not .020<=b-a<=.10 or not .008<=t-b<=.09:
            return 0.
        sign=math.copysign(1.,prior)
        early=(last['ticks'][axis]-first['ticks'][axis])/(b-a)
        late=(self.a.pos[axis]-last['ticks'][axis])/(t-b)
        # Seed only motion observed in both intervals, still wanted by the
        # new face observation, bounded by the speed before the held packet.
        return sign*max(0.,min(abs(prior),sign*early,sign*late,abs(demand)))

    def watch_pitch_restart(self,t,demand):
        """After a brief roll review the reference can precede the shaft."""
        a=self.a
        detail=getattr(a,'last_anomaly',None) or {}
        scans=detail.get('held_scans',[])
        prior=self.review_velocity.get(3,0.)
        if (self.face_speed or self.review_axes!={5} or detail.get('volts')!=4.8
                or detail.get('first_pass') or len(scans)!=2 or prior*demand<=0
                or min(abs(prior),abs(demand))<16. or not 0<t-self.review_started<=.12
                or self.waiting_person or t>=self.timeout or a.feedback[3][0]!=a.goal[3]):
            return
        sign=math.copysign(1.,prior)
        refs=[h['feedback'][3][0] for h in scans]+[a.feedback[3][0]]
        if (all(0<sign*(b-c)<=2 for c,b in zip(refs,refs[1:]))
                and all(h['ticks'][3]==a.pos[3] and h['load'][3]<100 and
                        h['raw_goals']==a.goal and min(h['volts'])>=5.1 for h in scans)
                and 0<sign*(a.goal[3]-a.pos[3])<=6):
            self.pitch_restart=(t,a.pos[3],prior)

    def resume_moving_pitch(self,t,age,demand,accepted):
        if self.pitch_restart is None:return
        start,origin,prior=self.pitch_restart
        a=self.a
        sign=math.copysign(1.,prior)
        if (not accepted or not 0<t-start<=.08 or self.cue_path is not None
                or self.waiting_person or not 0<=age<=.12 or t>=self.timeout
                or self.face_solution is None or sign*demand<16.
                or sign*(self.filtered_pitch-a.pos[3])<6 or a.current_load[3]>=100
                or sign*(a.pos[3]-origin)<0 or min(a.volts)<5.1):
            self.pitch_restart=None
            return
        if sign*(a.pos[3]-origin)>=2:
            # Seed only after real motion in the requested direction. Never
            # advance the position clock over the missing control periods.
            self.pitch_restart=None
            seed=min(16.,abs(prior),abs(demand),sign*self.pitch_shaft_rate)
            if seed>max(0.,sign*self.face_speed):
                self.face_speed=sign*seed
                self.resumed_speed=self.face_speed

    def run(self,t,d):
        reviewing=self.confirm and self.c.phase=='notice'
        if self.pitch_pair_hold is not None:
            a=self.a
            guard(reviewing and a.goal==self.review_goals and min(a.volts)>=5.1
                  and diff(a.pos,self.pitch_pair_hold)<=2 and a.current_load[3]<165
                  and all(r[0]==q and not r[1] and not r[5] for r,q in zip(a.feedback,a.goal)),
                  'unstable held pitch supply')
        super().run(t,d)
        if not self.confirm:
            self.pitch_temperature_base=None
            self.pitch_pair_hold=None
            self.pitch_supply_pair=None
        if self.wake_hold is not None:
            if self.c.phase!='waking':
                self.wake_hold=None
            elif not self.same_wake_hold() or min(self.a.volts)<5.1:
                guard(not self.wake_repeat,'unstable wake verification')
                self.wake_hold=None
        if reviewing:
            self.settled_bearing=None
            self.pitch_drift_held=False
            # The normal review path checked the whole bus and kept the goals
            # frozen. Update perception on these frames, never replay missed
            # motion when tracking restarts.
            self.follow.record(t,self.a.pos[0])
            self.observe(t,d)
            if not self.waiting_person:
                self.follow.see(t,d.get('stamp',0),self.measurement(t,d))
            if not self.confirm:
                self.follow.last=self.face_clock=self.cue_last=t
                self.follow.previous_pos=self.a.pos[0]
                self.follow.servo_filter.step(self.a,t,self.a.goal[0])
                self.face_speed=self.face_acceleration=self.pitch_lead_rate=0.
                self.pitch_shaft,self.pitch_shaft_rate=self.a.pos[3],0.
                if t-self.last_seen<=.20 and hasattr(self.follow,'world'):
                    pan=self.follow.world_rate+2.*(self.follow.world-self.a.pos[0])
                    self.follow.velocity=self.follow.request=self.measured_resume_speed(0,t,pan)
                if self.cue_path is None and t-self.face_stamp<=.20:
                    pitch=self.subject_pitch_rate+1.5*(self.filtered_pitch-self.a.pos[3])
                    self.face_speed=self.measured_resume_speed(3,t,pitch)
                    self.watch_pitch_restart(t,pitch)

    def same_wake_hold(self):
        goal,pos,steps=self.wake_hold
        a=self.a
        return (a.goal==goal and a.steps==steps and diff(pos,a.pos)<=2
                and all(r[0]==g and not r[1] and not r[4] and not r[5]
                        for r,g in zip(a.feedback,goal)))

    def wake_pitch_evidence(self,volts,samples,detail):
        a=self.a
        raw=detail.get('trigger_payload') or []
        full=(detail.get('full_confirmation') or {}).get('payload') or []
        short=detail.get('short_frames') or []
        return (4.7<=volts<4.9 and detail.get('id')==4 and detail.get('volts')==volts
                and not detail.get('first_pass') and len(raw)==len(full)==31
                and raw[22]/10==volts and 51<=full[22]<=59
                and all(d[0]==d[15]==1 and 0<d[23]<DESK_TRIP_C and not any(d[25:27])
                        and word(d[2:4])==word(d[27:29])==a.goal[3]
                        and abs(word(d[16:18])-a.pos[3])<=2 and not word(d[18:20])
                        and word(d[20:22])&1023<100 for d in (raw,full))
                and len(samples)==len(short)==3 and samples==detail.get('samples')
                and all(v>=5.1 and not state and not moving and h.get('ms')==ms
                        and h.get('payload')==[round(v*10),temp,0,0,0]
                        for (ms,v,temp,state,moving),h in zip(samples,short))
                and all(25<=b[0]-a0[0]<=100 for a0,b in zip(samples,samples[1:]))
                and a.goal==self.neutral and diff(a.goal,HIGH)<=3 and diff(a.pos,LOOK)<=22
                and a.torque==[1]*5 and not a.hold and not a.warning and not a.expected
                and all(5.1<=v<=5.9 for i,v in enumerate(a.volts) if i!=3)
                and valid_desk_temperatures(a.temp) and all(not r[4] for r in a.feedback)
                and all(v<n for v,n in zip(a.current_load,(156,265,485,100,145))))

    def pitch_jump(self,prior):
        # Preserve the abrupt 27 -> 40 -> 27 diagnostic without treating
        # steady warming past 40 C as a trip. Fail closed on missing history.
        if self.a.temp[3]<40:
            return False
        previous=prior[1].get(4) if prior else None
        return not (previous and len(previous)==31 and 0<previous[23]<DESK_TRIP_C
                    and abs(self.a.temp[3]-previous[23])<=2)

    def review_pitch_temperature(self,session,t,prior,check):
        """A single abrupt pitch reading during tracking earns a read-only hold."""
        a=self.a
        baseline=self.pitch_temperature_base
        guard(valid_desk_temperatures(a.temp),'temperature outside demo range')
        if baseline is None and not self.pitch_jump(prior):
            return False
        event=session.motion_io['pitch_temperature']=dict(temp=a.temp[3],remaining=self.confirm)
        scan=getattr(a,'last_sensor_scan',None)
        def complete(s):
            return (s and tuple(s[1])==(1,2,3,4,5) and
                    all(len(d)==31 and d[0]==d[15]==1 and not d[25] and d[26] in (0,1)
                        and 50<=d[22]<=59 for d in s[1].values()))
        # Only the first frame after the synchronous short reads can be
        # farther from its predecessor than an ordinary tracking tick.
        gap_limit=.25 if baseline is not None and self.confirm==12 else .075
        guard(complete(prior) and complete(scan) and 0<scan[0]-prior[0]<=gap_limit
              and 0<=time.time()-scan[0]<.075 and
              all(word(d[2:4])==a.goal[i-1] and d[23]==a.temp[i-1]
                  and d[22]/10==a.volts[i-1] for i,d in scan[1].items()),
              'missing or changed thermal evidence')
        check_joint_feedback(a)
        guard(all(abs(v-prior[1][k+1][23])<=2 for k,v in enumerate(a.temp) if k!=3),
              'another temperature jump during pitch review')
        if baseline is not None:
            guard(self.confirm and self.c.phase=='notice' and a.goal==self.review_goals and 0<a.temp[3]<38
                  and a.active_caps==[1000]*5 and abs(a.temp[3]-baseline)<=2,'unstable pitch temperature')
            if self.confirm<=3:
                if self.confirm==3:self.thermal_settled=a.pos[:]
                guard(diff(a.pos,self.thermal_settled)<=3 and
                      all(r[0]==g and not r[1] and not r[5] for r,g in zip(a.feedback,a.goal)),
                      'motion during thermal hold')
            # Ordinary safety() and the hold counter must consume this scan.
            event.update(baseline=baseline,remaining=self.confirm-1)
            return False
        baseline=prior[1][4][23]
        guard(self.c.phase=='notice' and not self.confirm and not self.pitch_temperature_seen
              and getattr(a,'stock_verified',False) and a.active_caps==[1000]*5
              and not self.blocked and not self.finished and 0<=t-self.last<.12 and t<self.limit
              and 0<baseline<=32 and a.temp[3] in (40,41) and a.temp[3]-baseline>=8
              and all(0<d[23]<DESK_TRIP_C for d in prior[1].values()),'unconfirmed pitch temperature')
        self.pitch_temperature_seen=True
        self.review_goals=a.goal[:]
        self.review_axes.clear()
        self.review_started=t
        self.review_velocity={}
        self.follow_speed_words.clear()
        self.scan_review_period=.020
        self.begin_feedback_hold(t)
        self.pitch_temperature_base=baseline
        event.update(baseline=baseline,trigger=list(scan[1][4]),short=[],scans=[],remaining=self.confirm)
        # First require an independent full bus read. No writes or overwrites
        # of the trigger frame, even when all three short replies are clean.
        h=session.scan_held_axes(self.review_goals,check,event['scans'])
        guard(h['actual_caps']==a.active_caps and min(h['volts'])>=5 and valid_desk_temperatures(h['temps'])
              and all(abs(v-a.temp[k])<=2 for k,v in enumerate(h['temps']) if k!=3)
              and abs(h['temps'][3]-baseline)<=2,'pitch temperature repeated')
        stamp=None
        for i in range(3):
            if i:time.sleep(.025)
            check()
            d=session.sensor(a.fd,4,62,5)
            now=session.clock()
            event['short'].append(dict(ms=round((now-t)*1000),payload=list(d) if d else None))
            check()
            guard(d and len(d)==5 and 50<=d[0]<=59 and 0<d[1]<38 and abs(d[1]-baseline)<=2
                  and not d[3] and d[4] in (0,1) and a.goal==self.review_goals
                  and 0<now-t<=.25 and (stamp is None or .025<=now-stamp<=.1),
                  'invalid pitch temperature confirmation')
            stamp=now
        return True

    def clean_pitch_readback(self,detail,samples):
        """Evidence for an isolated 4.8 V reading at an unchanged wrist target."""
        a=self.a
        raw=detail.get('trigger_payload') or []
        full=(detail.get('full_confirmation') or {}).get('payload') or []
        shorts=detail.get('short_frames',[])
        return (detail.get('id')==4 and detail.get('volts')==4.8 and a.volts[3]==4.8
                and len(raw)==len(full)==31 and raw[22]==48 and 51<=full[22]<=59
                and all(d[0]==d[15]==1 and not any(d[25:27]) and not word(d[18:20])
                        and word(d[8:10])==1000 and word(d[2:4])==word(d[27:29])==a.goal[3]
                        and word(d[16:18])==a.pos[3] and word(d[20:22])&1023<165
                        and 0<d[23]<DESK_TRIP_C and abs(d[23]-a.temp[3])<=1 for d in (raw,full))
                and len(samples)==len(shorts)==3 and detail.get('samples')==samples
                and all(v>=5.1 and not alarm and not moving and abs(temp-a.temp[3])<=1
                        and frame==dict(ms=ms,payload=[round(v*10),temp,0,0,0])
                        for (ms,v,temp,alarm,moving),frame in zip(samples,shorts))
                and all(25<=b[0]-c[0]<=90 for c,b in zip(samples,samples[1:]))
                and all(5.1<=v<=5.9 for k,v in enumerate(a.volts) if k!=3)
                and a.active_caps==[1000]*5 and self.c.phase=='notice')

    def recheck(self,t,axis,volts,samples):
        self.pitch_restart=None
        guard(self.pitch_pair_hold is None,'recurring voltage')
        guard(self.pitch_temperature_base is None and valid_desk_temperatures(self.a.temp)
              and not self.pitch_jump(getattr(self.a,'last_complete_sensor_scan',None)),
              'concurrent temperature and supply review')
        isolated=not self.confirm
        repeat_roll=(not isolated and axis==5 and self.review_axes=={5}
                     and self.review_goals==self.a.goal and self.c.phase=='notice')
        self.follow_speed_words.clear()
        self.review_velocity={0:self.follow.velocity,3:self.face_speed} if isolated else {}
        # In a pan-only scan all four carrying joints have fixed targets.
        # Acquire the same twelve healthy full-bus frames at 100 Hz after
        # an isolated mild roll reading. Repeated/deeper dips use normal timing.
        fast=(isolated and axis==5 and 4.8<=volts<5.0 and
              ((self.c.phase=='notice' and diff(self.a.goal[1:],HIGH[1:])<=20) or
               (self.c.phase in ('scan','front') and self.path and
                self.path.start[1:]==self.path.finish[1:]==self.a.goal[1:])) and
              not (getattr(self.a,'last_anomaly',None) or {}).get('first_pass') and
              all(v>=5.1 and not moving for _,v,_,_,moving in samples) and
              all(not r[1] and not r[4] and not r[5] for r in self.a.feedback[1:]))
        # The driver has recorded three independent short replies spaced
        # at least 25 ms apart with all five goals held. Finish an
        # independently verified trigger with three fresh complete bus scans.
        # A new dip during this hold returns to the extended review above.
        detail=getattr(self.a,'last_anomaly',None) or {}
        shorts=detail.get('short_frames',[])
        full=(detail.get('full_confirmation') or {}).get('payload') or []
        verified_pitch=(axis==4 and len(full)==31 and full[0]==1 and full[25]==0
                        and 51<=full[22]<=59 and word(full[2:4])==self.a.goal[3]
                        and abs(word(full[27:29])-self.a.goal[3])<=12)
        clean_wrist=(isolated and self.c.phase=='notice' and (axis==5 or verified_pitch)
                    and detail.get('id')==axis and detail.get('samples')==samples
                    and not detail.get('first_pass') and len(shorts)==3
                    and all(v>=5.1 and not state for _,v,_,state,_ in samples))
        scans=detail.get('held_scans',[])
        complete=(clean_wrist and len(scans)==2 and .020<=scans[1]['at']-scans[0]['at']<=.10 and
                  all(h['raw_goals']==self.a.goal and min(h['volts'])>=5.1 for h in scans))
        # A second isolated pitch frame can occur after motion has already
        # resumed. Reserve the full twelve-frame hold for this case. Dips in
        # an ongoing review or a cluster of three still latch the fault.
        last=self.last_wrist4_review
        extended=(complete and verified_pitch and volts>=4.7 and isolated and
                  last==self.last_clean_pitch and .5<=t-last<2. and t-self.last_extended_pitch>=5.)
        # At the settled end of the stretch only, two isolated readings may
        # be separated by a fully verified stationary hold. Never credit
        # tracking samples here. Each event still needs 12 fresh bus scans.
        wake=(self.c.phase=='waking' and isolated and axis==4 and verified_pitch
              and self.wake_pitch_evidence(volts,samples,detail))
        repeat=(wake and not self.wake_repeat and self.cue_path is None
                and self.wake_hold is not None and .5<=t-last<2. and self.same_wake_hold())
        # If the very next frame also reads 4.8 V, review the same held
        # packet once. Never accept a low confirmation, third event, new
        # position packet or a previous scan in place of a fresh scan.
        a=self.a
        pair=self.pitch_supply_pair
        self.pitch_supply_pair=None
        clean=(axis==4 and volts==4.8 and not self.pitch_pair_used
               and self.clean_pitch_readback(detail,samples))
        held_repeat=False
        if clean and pair and self.confirm==1 and self.review_axes=={4}:
            begin,packet,position,stamp=pair
            raw_at=detail.get('trigger_at')
            held_repeat=(raw_at is not None and .05<=raw_at-stamp<=.12 and .05<=t-begin<=.12
                         and self.review_started==last==begin and a.goal==packet==self.review_goals
                         and a.pos==position and all(r[0]==q and not r[1] and not r[5]
                                                     for r,q in zip(a.feedback,packet)))
            if held_repeat:
                check_joint_feedback(a)
                self.pitch_pair_hold=position
                self.pitch_pair_used=True
                detail['held_pitch_repeat']=True
        if clean and complete and detail.get('trigger_at') is not None and all(
                h['ticks']==a.pos and h['load'][3]<165 and not any(h['feedback'][3][4:])
                for h in scans):
            self.pitch_supply_pair=(t,a.goal[:],a.pos[:],detail['trigger_at'])
        if self.wake_repeat and self.c.phase=='waking':
            self.stop('recurring voltage')
            raise RuntimeError('recurring voltage')
        super().recheck(t,axis,volts,samples,separate_verified_pitch=extended or repeat,
                        held_pitch_repeat=held_repeat)
        self.wake_hold=(self.a.goal[:],self.a.pos[:],self.a.steps) if wake else None
        if repeat:
            detail['stationary_wake_repeat']=True
            self.wake_repeat=True
            self.last_extended_pitch=t
        if axis==4:
            self.last_clean_pitch=t if complete and verified_pitch and volts>=4.7 else -math.inf
        deep_pitch=detail.get('interleaved_pitch') and axis==4 and volts==4.6 and isolated
        if extended or deep_pitch or repeat_roll:
            # Count a scan already taken within this very review only when
            # its monotonic timestamp, held targets and five supplies agree.
            times=[h.get('sampled_at') for h in scans]
            fresh_pair=(len(times)==2 and None not in times and t<=times[0]<times[1]<=t+.25
                    and .020<=times[1]-times[0]<=.10
                    and all(h['raw_goals']==self.a.goal and min(h['volts'])>=5.1 for h in scans)
                    and len(samples)==3 and all(v>=5.1 and not state for _,v,_,state,_ in samples))
            verified_repeat=(repeat_roll and detail.get('id')==5 and detail.get('samples')==samples
                             and len(shorts)==3 and not detail.get('first_pass') and fresh_pair)
            if fresh_pair and (not repeat_roll or verified_repeat):
                self.confirm-=2
            if extended:
                self.review_velocity={}
                self.last_extended_pitch=t
            # Still require all twelve checks after the latest trigger. The
            # first two already ran on the held bus between its short reads.
            if verified_repeat:
                self.scan_review_period=.010
            elif extended and fresh_pair:
                # This is a separate recovered mild pitch sample after
                # motion resumed. Keep the twelve scans and final owner
                # checks, with an 80 Hz cadence. A third dip still latches.
                self.scan_review_period=.0125
            else:
                self.scan_review_period=.020
            return
        if clean_wrist:
            # Two distinct five-axis snapshots may already have been taken in
            # the required spaces between independent short reads. Keep the
            # final fresh owner scan after the third reply in all cases.
            self.confirm=1 if complete else 3
        self.scan_review_period=.010 if fast or clean_wrist else .020

    def smooth_follow_words(self,q,caps,envelope=CAPS):
        # The speed word is the interpolator speed ceiling for one target.
        # The next target can arrive only a count away. Preserve its launch
        # on reversal, then meter upward jumps on consecutive accepted writes.
        proposals={}
        if self.c.phase!='notice' or self.waiting_person:
            self.follow_speed_words.clear()
            return proposals
        for axis,rate in ((1,250.),(4,330.)):
            if axis==4 and self.cue_path is not None:
                self.follow_speed_words.pop(axis,None)
                continue
            k=axis-1
            if q[k]==self.a.goal[k]:
                continue
            direction=1 if q[k]>self.a.goal[k] else -1
            speed=caps[axis]
            prior=self.follow_speed_words.get(axis)
            turned=self.last
            if prior is not None:
                stamp,last_goal,last_direction,last_speed,last_turn=prior
                gap=self.last-stamp
                if 0.<gap<=.16 and last_goal==self.a.goal[k] and last_direction==direction:
                    turned=last_turn
                    wrist=axis==4
                    feedback=direction*(self.a.feedback[k][0]-self.a.pos[k])
                    shaft_speed=(self.pitch_shaft_rate if wrist else self.follow.servo_filter.shaft_rate)
                    planned=abs(self.face_speed if wrist else self.follow.velocity)
                    travel=direction*(q[k]-self.a.pos[k])
                    # A shaft already at or beyond the new target has no
                    # breakaway travel left in the commanded direction.
                    take_up=(self.last-turned<=.22 and feedback<(4 if wrist else 2)
                             and direction*shaft_speed<8. and 0<travel<=(8 if wrist else 5))
                    if not take_up:
                        # While no packet was needed the shaft could already
                        # cross this target. Don't spend several idle ticks'
                        # worth of acceleration on its first one-count update.
                        rise_time=min(gap,.020) if travel<=0 else gap
                        speed=min(speed,last_speed+max(1,round(rate*rise_time)))
                    # A low speed word can also park the interpolator in the
                    # middle of a sweep. Ease that drop only while the target
                    # is still ahead and the shaft is below the requested pace.
                    if (planned>=18. and 0.<=direction*shaft_speed<planned-5.
                            and direction*(q[k]-self.a.feedback[k][0])>=2):
                        floor=min(last_speed-rate*gap,planned+8.,envelope[axis])
                        speed=max(speed,round(floor))
            proposals[axis]=(self.last,q[k],direction,speed,turned)
        return proposals

    def send(self,q,caps=CAPS):
        envelope=caps
        endpoint=True
        velocity=None
        if self.c.phase in ('scan','front') and self.path:
            # Supply the fractional sample to the filter. Integer targets
            # alone alternate between zero speed and one count per frame.
            pose,rate=self.path.evaluate(self.elapsed+.020*self.scale)
            nominal=pose[0]
            velocity=rate[0]*self.scale
            pan=self.scan_damping.step(self.a,self.last,q[0]+max(-.49,min(.49,nominal-q[0])))
            pan=max(min(LEFT,RIGHT,LOOK[0]),min(max(LEFT,RIGHT,LOOK[0]),pan))
            if q==self.path.finish:
                pan=self.a.goal[0]+max(-3,min(3,q[0]-self.a.goal[0]))
                endpoint=pan==q[0]
            q=[pan,*q[1:]]
        elif self.c.phase=='notice':
            velocity=self.follow.velocity
            # Face tracking and an expression can request pitch travel together.
            # Meter the combined command against both the servo's interpolation
            # register and the shaft. A held wrist must not interrupt base pan.
            old=self.a.goal[3]
            ref=self.a.feedback[3][0]
            shaft=self.a.pos[3]
            low=min(old,max(ref-8,shaft-27))
            high=max(old,min(ref+8,shaft+27))
            # Near breakaway the pitch drive can rise another 22 counts per
            # reference tick while the encoder is still. Include travel already
            # queued in the servo. Always allow motion back toward the shaft.
            effort=self.a.current_load[3]
            if effort>=165:
                room=max(0,(228-effort)//22)
                if old<shaft and ref<=shaft:
                    low=max(low,min(old,ref-room))
                elif old>shaft and ref>=shaft:
                    high=min(high,max(old,ref+room))
            q=[*q[:3],max(low,min(high,q[3])),q[4]]
        if velocity is not None and q[0]!=self.a.goal[0]:
            caps=SceneSpeeds(caps)
            goal=self.a.goal[0]
            reference=self.a.feedback[0][0]
            speed=pan_speed_word(velocity,goal,reference,q[0])
            if self.c.phase=='notice' and velocity>0:
                # Meter each packet at walking speed. Allow the reference
                # to catch up in proportion to its measured following error.
                speed=min(speed,round(1.12*velocity+3.+3.*max(0,goal-reference)))
            if self.c.phase=='notice' and velocity<0 and abs(velocity)>18:
                # Leave a small rolling target queue instead of exhausting
                # each short negative packet before the next control tick.
                ahead=max(0,reference-q[0])
                speed=max(12,round(abs(velocity)+2.*(ahead-3)))
            if self.c.phase=='notice' and abs(velocity)>24:
                measured=self.follow.servo_filter.packet_rate
                if measured is not None:
                    along=measured if velocity>0 else -measured
                    blend=min(1.,(abs(velocity)-24.)/16.)
                    trim=max(-20.,min(12.,.44*(abs(velocity)-along)))
                    speed=max(12,round(speed+blend*trim))
            caps[1]=min(caps[1],speed)
        if self.c.phase=='notice' and self.cue_path is None and q[3]!=self.a.goal[3]:
            along=1 if q[3]>self.a.goal[3] else -1
            ahead=along*(q[3]-self.a.feedback[3][0])
            # The packet includes both the geometric path and friction take-up.
            # At reversal their rates differ by tens of ticks/s. Sending the
            # nominal path speed alone leaves the servo interpolator behind.
            reference_rate=max(0.,along*(self.face_speed+self.pitch_lead_rate))
            caps=SceneSpeeds(caps)
            caps[4]=min(caps[4],max(16,round(reference_rate+8.+3.*(ahead-2))))
        proposals=self.smooth_follow_words(q,caps,envelope)
        if proposals:
            caps=SceneSpeeds(caps)
            caps.update({axis:packet[3] for axis,packet in proposals.items()})
        accepted=super().send(q,caps)
        for axis,packet in proposals.items():
            if self.a.goal[axis-1]==packet[1]:
                self.follow_speed_words[axis]=packet
        return accepted and endpoint

    def waiting_pan(self,t):
        # Keep the last view through ordinary occlusions. If the camera has
        # remained pointed away for several seconds, ease back toward centre.
        if self.follow.recentering or (t-self.last_seen>4.5 and abs(self.a.goal[0]-RANGE['ticks']['center'])>72):
            return self.follow.recenter_goal(self.a,t,self.timeout-t)
        return self.a.goal[0]

    def notice_done(self):
        return self.cue_path is None and super().notice_done()

    def scene_curve(self,name,points):
        if name=='scan':
            scan=[]
            pan=self.a.goal[0]
            for (q,speed),offset in zip(points,(-45,45,0),strict=True):
                target=[*q[:3],self.neutral[3]+offset,q[4]]
                # Change height early in each sweep. Spreading a few wrist
                # counts over the whole pan stroke stalls the loaded wrist.
                delta=q[0]-pan
                if abs(delta)>140:
                    scan.append(([pan+(110 if delta>0 else -110),*target[1:]],speed))
                scan.append((target,speed))
                pan=q[0]
            points=scan
        if name in ('scan','front'):
            rate=84 if name=='scan' else 94
            return Curve(self.a.goal,[(pose,rate) for pose,_ in points],.80,
                         limits=(96.,55.,44.,78.,32.),local_blends=True)
        return super().scene_curve(name,points)

    def lock(self,t,dt):
        if not super().lock(t,dt):
            return False
        self.face_offset=self.a.goal[3]-self.neutral[3]
        self.face_clock=t
        return True

    def returning(self,t):
        if self.a.goal!=HIGH:
            self.plan('front',[(HIGH,94)],t)
        else:
            self.phase('desk_handoff',t)
            self.finished=True


def at_desk(h,pan_allowance=0):
    pan=h['raw_goals'][0]-READ[0]
    expected=[DESK[0]+pan,*DESK[1:]]
    guard(h['torque_on']==h['locked']==[1]*5 and h['raw_goals'][1:]==READ[1:] and
          abs(pan)<=pan_allowance and h['actual_caps']==[1000]*5 and diff(h['ticks'],expected)<=22 and
          all(not r[1] and not r[4] and not r[5] for r in h['feedback']),
          'verified desktop position required')


def at_fold(h):
    guard(h['raw_goals']==FOLD and diff(h['ticks'],FOLDED)<=16 and
          h['torque_on']==h['locked']==[1]*5 and h['actual_caps']==[1000]*5 and
          all(not r[1] and not r[4] and not r[5] for r in h['feedback']),
          'verified powered fold required')


# Measured on this lamp. A large forward shoulder sweep lowers the shade
# mid-lift. The wrist clears the desk as the shoulder retracts in one pass.
WAKE_CLEAR=[2016,1018,3064,2350,2649]


def fold_entry(h):
    if h['raw_goals']==FOLD:
        at_fold(h)
    else:
        at_desk(h)


def fold_rise_check(fd,capture,cancelled,record,ascending):
    from contact_rise4 import coordinated,unload_excess
    h=capture('rise_entry' if ascending else 'fold_entry')
    if ascending:
        at_fold(h)
        curve=Curve(FOLD,[(WAKE_CLEAR,52)])
    else:
        fold_entry(h)
        if h['raw_goals']==FOLD:
            record('fold_verified',h)
            return
        curve=Curve(READ,fold())
    try:
        coordinated(fd,h,capture,cancelled,record,curve,full=True,rolling=True)
    except RuntimeError as exc:
        if ascending and str(exc) in ('elbow failed to break away','elbow high-drive window elapsed',
                                      'current or drive limit','excess group tracking error'):
            unload_excess(fd,cancelled,record)
        raise
    h=capture('rise_arrival' if ascending else 'fold_arrival')
    if not ascending:
        at_fold(h)
        record('fold_verified',h)
        return
    guard(h['raw_goals']==WAKE_CLEAR and diff(h['ticks'],WAKE_CLEAR)<=36 and h['torque_on']==[1]*5,
          'wake endpoint feedback')
    record('wake_verified',h)
    # Finish this repeatable startup check at the same powered fold.
    coordinated(fd,h,capture,cancelled,record,Curve(WAKE_CLEAR,[(FOLD,48)]),
                full=True,rolling=True)
    h=capture('fold_arrival')
    at_fold(h)
    record('fold_verified',h)


def folded_look_curve():
    # Start unfolding the elbow during the clearance stroke. Carry wrist
    # support through breakaway and unwind it over the remaining elbow travel.
    points=[([2016,1072,3015,2773,2649],115),
            ([2020,1148,2695,3012,2648],170),
            ([2094,1258,2430,2912,2614],170),
            ([2217,1432,2116,2724,2592],170),
            (HIGH,120)]
    return Curve(FOLD,points,limits=(68.,102.,170.,120.,32.),local_blends=True)


def lift_from_fold(fd,capture,cancelled,record):
    from contact_rise4 import coordinated,unload_excess
    h=capture('forearm_entry')
    at_fold(h)
    curve=folded_look_curve()
    try:
        with motion_acceleration(fd,cancelled,record,3,12,'elbow_acceleration'):
            coordinated(fd,h,capture,cancelled,record,curve,full=True,rolling=True,loaded_clock=True)
    except RuntimeError as err:
        if str(err) in ('elbow failed to break away','elbow high-drive window elapsed',
                        'current or drive limit','excess group tracking error'):
            unload_excess(fd,cancelled,record)
        raise
    h=capture('look_arrival')
    look_entry(h)
    record('look_verified',h)
    return h


def forearm_check(fd,capture,cancelled,record):
    h=lift_from_fold(fd,capture,cancelled,record)
    # Leave the taught pose visible before starting the return stroke.
    deadline=time.monotonic()+1.2
    while time.monotonic()<deadline:
        time.sleep(.08)
        h=capture('look_hold')
        look_entry(h)
    return_from_look(fd,h,capture,cancelled,record)
    h=capture('desk_arrival')
    at_desk(h)
    steady_light()
    record('desk_verified',h)


def return_from_look(fd,h,capture,cancelled,record):
    try:
        return_with_support(fd,h,capture,cancelled,record)
        return
    except RuntimeError as exc:
        if str(exc)!='control feedback gap':
            raise
    # Only retry a departure that still holds the exact taught command.
    # A gap after the first changed goal must remain a stopped trajectory.
    baseline=h['ticks']
    for _ in range(3):
        time.sleep(.02)
        start=time.monotonic()
        h=capture('return_recheck')
        look_entry(h)
        guard(time.monotonic()-start<.065 and diff(h['ticks'],baseline)<=2 and
              all(r[1]==0 for r in h['feedback']), 'return hold not steady')
    return_with_support(fd,h,capture,cancelled,record)


class PreviousReversePan(TravelPan):
    """Negative crawl command shipped in 2bed1fd, for the paired bench test."""
    def reverse_crawl(self,a,path,speed):
        old=a.goal[0]
        lead=max(-5.,min(5.,.30*speed))
        lead=max(-6.,min(0.,lead+.16*(speed-self.rate)))
        return max(RIGHT,old-2) if old-round(path+lead)>=2 else old


def pan_comparison(fd,capture,cancelled,record,reverse=False):
    h=capture('pan_check_entry')
    at_desk(h,75)
    if h['raw_goals']!=READ:
        from contact_rise4 import coordinated
        coordinated(fd,h,capture,cancelled,record,Curve(h['raw_goals'],[(READ,24)]),full=True,rolling=True)
        h=capture('pan_check_center')
    at_desk(h)
    knots=((36,24),(-36,12),(0,24)) if reverse else ((36,12),(0,12),(72,24),(0,24),(-72,48),(0,48))
    path=Curve(READ,[([READ[0]+d,*READ[1:]],v) for d,v in knots])
    def run(label,tuned,filt):
        goal=READ[:]
        clock=0.
        last=time.monotonic()
        stable=0
        while stable<8:
            t=time.monotonic()
            h=capture(label)
            guard(h['raw_goals']==goal and h['torque_on']==[1]*5 and
                  diff(h['ticks'][1:],DESK[1:])<=22 and abs(h['ticks'][0]-goal[0])<=20 and
                  h['load'][0]<168,'pan comparison tracking')
            guard(t-last<.24,'pan comparison feedback gap')
            clock+=min(.035,t-last)
            last=t
            pose,velocity=path.evaluate(clock)
            record(label+'_sample',dict(clock=clock,velocity=velocity[0],nominal=pose[0],
                                         actual=h['ticks'][0],target=goal[0]))
            arm=SimpleNamespace(goal=goal,pos=h['ticks'],feedback=h['feedback'],hold=False)
            if tuned and not isinstance(filt,PreviousReversePan):
                sample_crawl_position(fd,arm,velocity[0])
            dest=filt.step(arm,t,pose[0] if tuned else round(pose[0]))
            if clock>=path.duration:dest=READ[0]
            dest=goal[0]+max(-3,min(3,dest-goal[0]))
            guard(abs(dest-READ[0])<=75,'pan comparison range')
            if dest!=goal[0]:
                word=CAPS[1]
                if tuned:
                    word=pan_speed_word(velocity[0],goal[0],h['feedback'][0][0],dest,
                                        shaft_feedback=not isinstance(filt,PreviousReversePan))
                cancelled()
                sync_positions(fd,{1:dest},SceneSpeeds({1:word}))
                goal[0]=dest
            settled=(clock>=path.duration and h['raw_goals']==READ and
                     h['feedback'][0][0]==READ[0] and not h['feedback'][0][5])
            stable=stable+1 if settled else 0
            guard(clock<path.duration+2,'pan comparison settle')
            time.sleep(max(.001,t+.020-time.monotonic()))
        at_desk(h)
    if reverse:
        with pan_acceleration(fd,cancelled,record):
            for index,new in enumerate((False,True,True,False,True,False,False,True),1):
                mode='new' if new else 'ref'
                run(f'reverse_{index}_{mode}',True,TravelPan() if new else PreviousReversePan())
    else:
        for trial in (1,2):
            run('pan_ref_'+str(trial),False,PanCompliance())
            with pan_acceleration(fd,cancelled,record):
                run('pan_new_'+str(trial),True,TravelPan())
    h=capture('pan_check_arrived')
    at_desk(h)
    record('desk_verified',h)


def daily_start(h):
    # Check the scene's own thermal gate before the lift. An arm that has
    # been holding the lamp for a long time must not first discover this
    # condition when control is handed over at LOOK.
    guard(valid_desk_temperatures(h.get('temps')),'temperature outside demo range')
    if h['raw_goals']==FOLD:
        at_fold(h)
        return
    if h['raw_goals']==READ:
        at_desk(h)
        return
    # A stopped desk-to-look arc may be resumed from its settled measured
    # reference. Use the wrist as path progress, not a stale action receipt.
    q,p=h['raw_goals'],h['ticks']
    u=(READ[3]-q[3])/(READ[3]-HIGH[3])
    predicted=[round(a+(b-a)*u) for a,b in zip(READ,HIGH)]
    guard(0<u<1 and diff(q,predicted)<=42 and diff(p,q)<=48 and
          h['torque_on']==h['locked']==[1]*5 and h['actual_caps']==[1000]*5 and
          all(not r[1] and not r[4] and not r[5] for r in h['feedback']),'settled lift corridor required')


def lift_from_desk(fd,capture,cancelled,record):
    from contact_rise4 import coordinated
    from trajectory4 import desk_to_look
    h=capture('desktop_start')
    daily_start(h)
    points=[(q,min(rate,50)) for q,rate in desk_to_look(h['raw_goals'])]
    if h['raw_goals']==READ:
        # Blend out the measured static holding offsets before the main lift.
        # Keep the pickup inside the first span, including after a warm restart.
        p=h['ticks']
        pickup=[READ[0]+3,p[1]-23,p[2]-11,p[3]-14,READ[4]]
        mid=points[0][0]
        pickup=[max(min(a,b),min(max(a,b),v)) for a,b,v in zip(READ,mid,pickup)]
        # The taught wrist leads the shoulder. Give the loaded elbow one
        # faster central stroke without stopping at either support cue.
        def support_cue(a,b,u,elbow_fraction):
            pose=[round(x+(y-x)*u) for x,y in zip(a,b)]
            pose[2]=round(pickup[2]+(HIGH[2]-pickup[2])*elbow_fraction)
            return pose
        first=support_cue(pickup,mid,.50,.06)
        last=support_cue(mid,HIGH,.46,.93)
        points=[(pickup,38),(first,70),(last,70),(HIGH,70)]
    coordinated(fd,h,capture,cancelled,record,Curve(h['raw_goals'],points),full=True,rolling=True)


def daily(fd,previous,capture,cancelled,record,bench=None):
    if capture('demo_entry')['raw_goals']==FOLD:
        lift_from_fold(fd,capture,cancelled,record)
    else:
        lift_from_desk(fd,capture,cancelled,record)
    perform(fd,previous,capture,cancelled,record,bench)


def pitch_comparison(fd,capture,cancelled,record):
    at_desk(capture('pitch_check_entry'))
    lift_from_desk(fd,capture,cancelled,record)
    h=capture('look_verified')
    look_entry(h)
    return_with_support(fd,capture('return_entry'),capture,cancelled,record)
    h=capture('desktop_readback')
    at_desk(h)
    record('desk_verified',h)


def return_support(source,elbow_fraction=.20,shoulder_lead=False):
    support=[round(a+.64*(b-a)) for a,b in zip(source,READ)]
    support[2]=round(source[2]+elbow_fraction*(READ[2]-source[2]))
    if shoulder_lead:
        support[1]=round(source[1]+.68*(READ[1]-source[1]))
    return support


def return_pickup(source,shoulder_lead=False,elbow_fraction=None):
    pickup=[round(a+.20*(b-a)) for a,b in zip(source,READ)]
    if elbow_fraction is None:
        elbow_fraction=.30 if shoulder_lead else .32
    pickup[2]=round(source[2]+elbow_fraction*(READ[2]-source[2]))
    if shoulder_lead:
        pickup[1]=round(source[1]+.25*(READ[1]-source[1]))
    return pickup


def supported_reference(q,elbow_fraction=.20,shoulder_lead=False):
    support=return_support(HIGH,elbow_fraction,shoulder_lead)
    a,b=(HIGH,support) if q[3]<support[3] else (support,READ)
    if a==HIGH and elbow_fraction in (.64,.66,.68,.71):
        pickup=return_pickup(HIGH,shoulder_lead,.24 if elbow_fraction in (.64,.66) else None)
        a,b=(HIGH,pickup) if q[3]<pickup[3] else (pickup,support)
    u=(q[3]-a[3])/(b[3]-a[3])
    if 0<=u<=1:
        return [round(x+u*(y-x)) for x,y in zip(a,b)]


def on_supported_return(q):
    paths=((.20,False),(.15,False),(.68,False),(.71,False),
           (.68,True),(.71,True),(.64,True),(.66,True))
    refs=(supported_reference(q,fraction,lead) for fraction,lead in paths)
    return any(ref is not None and diff(q,ref)<=4 for ref in refs)


def relieved_return(h):
    q=h['raw_goals']
    ref=supported_reference(q)
    return (ref is not None and HIGH[3]<q[3]<return_support(HIGH)[3] and
            all(abs(q[i]-ref[i])<=4 for i in (0,1,3,4)) and
            1<=q[2]-ref[2]<=28 and abs(h['ticks'][2]-q[2]-33)<=2)


def settled_elbow(h,review,held,final,reason):
    """Only the elbow may have moved farther toward the unchanged relief goal."""
    q=held['raw_goals']
    return (reason=='elbow failed to break away' and return_support(HIGH)[3]<q[3]<READ[3] and
            review['ticks'][2]-review['raw_goals'][2]==52 and
            final['raw_goals']==h['raw_goals']==q and
            final['ticks'][2]==held['ticks'][2]==q[2]+33 and
            0<h['ticks'][2]-q[2]<=18 and
            all(abs(h['ticks'][k]-held['ticks'][k])<=6 and abs(h['ticks'][k]-q[k])<=8
                for k in (0,1,3,4)) and
            all(s['torque_on']==s['locked']==[1]*5 and not any(r[4] for r in s['feedback'])
                for s in (review,held,final,h)) and
            h['load'][2]<160<final['load'][2] and (h['feedback'][2][3]&0x7fff)<24 and
            min(h['volts'])>=5. and len(h['feedback'])==5 and
            all(r[0]==g and not r[1] and not r[5] for r,g in zip(h['feedback'],q)))


def recent_return_relief(h):
    import json
    from lamp_arm import BASE
    # The observer and the worker both check the last completed motion.
    # The worker may already have created its own (still open) trace.
    files=sorted((BASE/'offline/v4/records').glob('desk-contact-*.jsonl'),reverse=True)[:2]
    for index,path in enumerate(files):
        with path.open('rb') as f:
            f.seek(0,2)
            offset=max(0,f.tell()-16384)
            f.seek(offset)
            if offset:
                f.readline()
            rows=[json.loads(line) for line in f if line.endswith(b'\n')]
        if index==0 and all(r['stage'] in ('return_resume','return_resume_check',
                                          'voltage_review','voltage_confirmation') for r in rows):
            continue
        if [r['stage'] for r in rows[-4:]]!=['relief_review','relieved_hold','final_readback','stopped']:
            return False
        review,held=rows[-4]['data'],rows[-3]['data']
        before=review['raw_goals']
        expected=before[:]
        expected[2]=review['ticks'][2]-33
        return (on_supported_return(before) and 0<expected[2]-before[2]<=28 and
                h['raw_goals']==held['raw_goals']==expected and
                (diff(h['ticks'],held['ticks'])<=6 or
                 settled_elbow(h,review,held,rows[-2]['data'],rows[-1]['data'].get('reason'))))
    return False


def desk_return(h):
    from lamp_arm import within
    q,p=h['raw_goals'],h['ticks']
    fraction=max(0.,(q[3]-HIGH[3])/(READ[3]-HIGH[3]))
    expected=[round(a+(b-a)*fraction) for a,b in zip(HIGH,READ)]
    guard(0<=fraction<1 and within(q) and within(p) and
          (diff(q,expected)<=26 or on_supported_return(q) or relieved_return(h) or recent_return_relief(h)) and
          h['actual_caps']==[1000]*5 and h['torque_on']==h['locked']==[1]*5 and
          diff(q,p)<=55 and not any(r[4] for r in h['feedback']),'outside demonstrated return')
    return Curve(q,[(READ,32)])


def held_scan_return(h,*,allow_relief=False):
    q,p=h['raw_goals'],h['ticks']
    neutral=q[3]==HIGH[3]
    # A held vertical scan may have stopped with a small pitch command
    # while the shaft is still at LOOK. Returning toward the shaft unloads it.
    unloading=(abs(q[3]-HIGH[3])<=52 and abs(p[3]-HIGH[3])<=16 and
               abs(p[3]-HIGH[3])<abs(p[3]-q[3])<=28)
    scan=q[4]==HIGH[4] and (neutral or unloading) and diff(p[1:],LOOK[1:])<=22
    # For a stopped face gesture, verify the loaded support and that both
    # wrist references have finished their last command before blending home.
    face=(abs(q[3]-HIGH[3])<=187 and abs(q[4]-HIGH[4])<=28 and
          diff(p[1:3],LOOK[1:3])<=22 and abs(p[3]-q[3])<=(27 if allow_relief else 18) and abs(p[4]-q[4])<=8 and
          all(r[0]==g for r,g in zip(h['feedback'],q)) and
          all(v<limit for v,limit in zip(h.get('load',[1000]*5),(156,265,485,245,145))))
    return (min(LEFT,RIGHT)<=q[0]<=max(LEFT,RIGHT) and abs(p[0]-q[0])<=12 and
            q[1:3]==HIGH[1:3] and (scan or face) and
            h['actual_caps']==[1000]*5 and h['torque_on']==h['locked']==[1]*5 and
            all(not r[1] and not r[4] and not r[5] for r in h['feedback']))


def recenter_held_scan(fd,h,capture,cancelled,record):
    from contact_rise4 import coordinated
    q=h['raw_goals']
    for _ in range(12):
        h=capture('scan_return_check')
        guard(held_scan_return(h,allow_relief=True) and h['raw_goals']==q and min(h['volts'])>=5.,
              'scan hold changed before return')
        time.sleep(.10)
    origin=h['ticks'][3]
    for _ in range(12):
        if held_scan_return(h):
            break
        # Only retract accumulated demand toward the stationary shaft. No
        # other joint moves until the normal return entry is verified again.
        q=q[:]
        q[3]+=1 if h['ticks'][3]>q[3] else -1
        cancelled()
        sync_positions(fd,{4:q[3]},{4:18})
        time.sleep(.15)
        h=capture('held_pitch_relief')
        guard(h['raw_goals']==q and abs(h['ticks'][3]-origin)<=3 and min(h['volts'])>=5.
              and held_scan_return(h,allow_relief=True),'pitch relief hold changed')
    guard(held_scan_return(h),'pitch relief did not reach normal return range')
    if q!=HIGH:
        coordinated(fd,h,capture,cancelled,record,Curve(q,[(HIGH,45)]),full=True,rolling=True)
    return capture('return_centered')


def look_return_curve(source,support):
    points=[(return_pickup(source,shoulder_lead=True,elbow_fraction=.24),125),(support,144),(READ,134)]
    return Curve(source,points,limits=(68.,84.,56.,144.,32.),local_blends=True)


def return_with_support(fd,h,capture,cancelled,record):
    from contact_rise4 import coordinated,unload_excess
    desk_return(h)
    from_look=h['raw_goals']==HIGH
    if h['ticks'][2]-h['raw_goals'][2]>34:
        unload_excess(fd,cancelled,record)
        h=capture('return_relaxed')
    q=h['raw_goals']
    # Change the wrist and shoulder support geometry first. The elbow keeps
    # its holding bias as the loaded lamp approaches its desktop orientation.
    if relieved_return(h):
        support=return_support(HIGH)
        # Give the wrist its remaining support travel before asking the
        # stationary elbow to break away again.
        support[2]=q[2]-min(6,q[2]-support[2])
    else:
        # The same LOOK goal can settle with different static elbow offsets.
        # For the larger offset, let the wrist travel farther before pickup.
        if from_look:
            # Pick up the static elbow offset on the first shoulder/wrist
            # stroke, leaving less elbow travel for the final approach.
            elbow_fraction=.64 if h['ticks'][2]-q[2]>=20 else .66
        else:
            elbow_fraction=.15 if h['ticks'][2]-q[2]>=20 else .20
        support=return_support(HIGH if on_supported_return(q) else q,elbow_fraction,shoulder_lead=from_look)
    if from_look:
        curve=look_return_curve(q,support)
    elif q[3]>=return_support(HIGH)[3]:
        # Past the supporting waypoint, resume the remaining diagonal from rest.
        points=[(READ,32)]
    else:
        points=[(support,59),(READ,51)]
    try:
        if from_look:
            interpolation=motion_acceleration(fd,cancelled,record,3,12,'return_elbow_acceleration')
        else:
            curve=Curve(q,points)
            interpolation=nullcontext()
        with interpolation:
            coordinated(fd,h,capture,cancelled,record,curve,full=True,pickup=True,
                        pickup_gap=59 if from_look else 52,rolling=True,desk_stroke=from_look)
    except RuntimeError as exc:
        if str(exc) in ('elbow high-drive window elapsed','elbow failed to break away',
                        'current or drive limit','excess group tracking error'):
            unload_excess(fd,cancelled,record)
        raise


def steady_light():
    with dispatch():
        settings=select(load('options.json'),'normal',time.time())
        settings['mode']='on'
        store('options.json',settings)


def ready_at_look(h):
    guard(h['actual_caps']==[1000]*5 and h['torque_on']==h['locked']==[1]*5 and
          diff(h['ticks'],LOOK)<=22 and diff(h['raw_goals'],HIGH)<=20 and
          all(not r[1] and not r[4] and not r[5] for r in h['feedback']),
          'prepared look hold changed')


def perform(fd,previous,capture,cancelled,record,bench=None):
    h=capture('look_entry')
    look_entry(h)
    q=h['raw_goals'][:]
    origin=h['ticks'][:]
    bias=[max(-16,min(16,b-a)) for a,b in zip(origin,LOOK)]
    curve=Curve(q,[([a+b for a,b in zip(q,bias)],20)])
    start=time.monotonic()
    stable=0
    while stable<6:
        h=capture('look_trim')
        guard(h['torque_on']==[1]*5 and h['raw_goals']==q,'look target changed')
        t=time.monotonic()-start
        if diff(h['ticks'],LOOK)<=22 and all(not r[1] and not r[5] for r in h['feedback']):
            stable+=1
        else:
            stable=0
            target=curve.sample(t)
            if target!=q:
                guard(diff(target,q)<=3,'trim timing')
                cancelled()
                sync_positions(fd,{i:target[i-1] for i in IDS},{i:26 for i in IDS})
                q=target
        guard(t<curve.duration+.8,'look trim did not settle')
        time.sleep(.027)
    record('look_verified',h)
    # The scene owner uses the stock runtime caps. The existing setpoints
    # remain latched while each cap is restored and the support is read back.
    arm=Arm.__new__(Arm)
    arm.fd,arm.ids=fd,IDS
    verified=h['ticks'][:]
    for i in IDS:
        h=capture('look_handoff')
        guard(h['raw_goals']==q and h['torque_on']==[1]*5 and diff(h['ticks'],verified)<=5
              and h['load'][i-1]+12<h['actual_caps'][i-1],'loaded cap handoff')
        cancelled()
        if h['actual_caps'][i-1]!=1000:
            Arm.put(arm,i,48,pack(1000))
    h=capture('look_handoff')
    guard(diff(h['ticks'],LOOK)<=22 and h['raw_goals']==q and h['actual_caps']==[1000]*5,
          'look changed during handoff')
    run_scene(fd,h,previous,capture,cancelled,record,bench)


def stop_scan(scan):
    """Serialize only replies actually obtained in this bus scan."""
    if not scan:
        return None
    at,frames=scan
    return dict(at=at,complete=set(frames)==set(IDS) and all(len(d)==31 for d in frames.values()),
                replies=[dict(axis=i,raw=list(d),volts=d[22]/10 if len(d)==31 else None,
                              temp=d[23] if len(d)==31 else None) for i,d in frames.items()])


def run_scene(fd,h,previous,capture,cancelled,record,bench=None):
    claim=dict(seq=previous['seq'],session=previous['session'])
    def current():
        cancelled()
        return claim
    def target():
        show=scene.show
        velocity=0.
        if scene.c.phase=='notice':
            velocity=show.follow.velocity
        elif scene.c.phase in ('scan','front') and show.path:
            velocity=show.path.evaluate(show.elapsed)[1][0]*show.scale
        sample_crawl_position(fd,scene.c.a,velocity)
        if scene.c.phase not in ('look','scan','notice'):
            return {}
        frame=load('target.json')
        guard(0<=time.monotonic()-frame.get('stamp',-1)<.45,'missing live lamp camera')
        if bench is not None:
            return bench.frame(time.monotonic(),scene.c.a.pos[0],scene.c.a.pos[3])
        return frame
    with dispatch():
        cancelled()
        prior=load('options.json')
        options=dict(prior,mode='auto',intent='show4',show4_style='greet',track=False,
                     show4_token=claim['seq'],preflight=time.time())
        store('options.json',options)
    done=False
    try:
        deadline=time.monotonic()+12.
        while True:
            cancelled()
            h=sample(fd)
            guard(valid_desk_temperatures(h.get('temps')),'temperature outside demo range')
            ready_at_look(h)
            record('camera_start',dict(h,controller='V4',light='full',mode='smart'))
            frame=load('target.json')
            if 0<=time.monotonic()-frame.get('stamp',-1)<.45:
                break
            guard(time.monotonic()<deadline,'camera startup: '+str(load('state.json').get('camera_fault')))
            time.sleep(.09)
        def settle_gains():
            nonlocal h
            goals=h['raw_goals'][:]
            def held_load():
                nonlocal h
                peak=0
                settled=deque(maxlen=3)
                # If another joint still reports motion on the sixth read,
                # give it up to three more held samples. The original drive,
                # travel and all-axis stillness gates still apply below.
                for n in range(9):
                    time.sleep(.020)
                    h=capture('tracking_gain_settle')
                    guard(h['torque_on']==[1]*5 and h['raw_goals']==goals
                          and all(v<n for v,n in zip(h['load'],(156,265,485,245,145))),
                          'tracking gain transition load or target')
                    drive=h['load'][3]
                    peak=max(peak,drive)
                    reference,speed,_,_,_,moving=h['feedback'][3]
                    if reference==goals[3] and not speed and not moving:
                        settled.append(drive)
                    else:
                        settled.clear()
                    if n>=5 and (peak*62<=218*48 or not any(r[1] or r[5] for r in h['feedback'])):
                        break
                return max(settled) if len(settled)==3 else peak
            peak=held_load()
            # A fixed encoder error produces more drive when P is raised.
            # Retract a maximum of three ticks towards a settled shaft.
            # Verify the held pose before each packet and base the new gain
            # on settled drive, not a sample from the middle of interpolation.
            shaft=h['ticks'][:]
            for step in (2,1):
                error=h['ticks'][3]-goals[3]
                if peak*62<=218*48 or abs(error)<8 or any(r[1] or r[5] for r in h['feedback']):
                    break
                goals[3]+=step if error>0 else -step
                cancelled()
                sync_positions(fd,{4:goals[3]},{4:18})
                peak=held_load()
                guard(diff(h['ticks'],shaft)<=3,'wrist gain transfer drift')
            gain=max(48,min(62,int(218*48/max(1,peak))))
            record('tracking_gain_choice',dict(load=peak,p=gain,goals=goals))
            return bytes((gain,42+round((gain-48)*8/14),2))
        @contextmanager
        def wrist_start_assist():
            nonlocal h
            goals=h['raw_goals'][:]
            peak=0
            for _ in range(3):
                time.sleep(.020)
                h=capture('wrist_drive_before')
                guard(h['raw_goals']==goals and h['torque_on']==[1]*5,'changed wrist target')
                peak=max(peak,h['load'][3])
            apply=(peak<=195 and h['feedback'][3][0]==goals[3] and not any(h['feedback'][3][4:]))
            setting=(temporary_setting(fd,record,4,24,bytes((16,0)),bytes((28,)),'wrist_tracking_start')
                     if apply else nullcontext())
            record('wrist_drive_choice',dict(peak=peak,apply=apply))
            with setting:
                for _ in range(3):
                    time.sleep(.020)
                    h=capture('wrist_drive_settle')
                    guard(h['raw_goals']==goals and h['torque_on']==[1]*5
                          and all(v<n for v,n in zip(h['load'],(156,265,485,245,145))),
                          'wrist output transfer')
                yield
        with (pan_acceleration(fd,cancelled,record), pan_start_force(fd,record),
              tracking_gains(fd,record,settle_gains),wrist_start_assist()):
            arm=DeskArm(fd,h,cancelled)
            scene=WitnessSession(arm,claim,lambda c,t:FromLook(c,t,'greet',60))
            while not scene.finished:
                t=time.monotonic()
                scene.show.braking_trim=scene.show.resumed_speed=0.
                previous_scan=getattr(arm,'last_sensor_scan',None)
                try:
                    scene.tick(current,target)
                except Exception as exc:
                    latest=getattr(arm,'last_sensor_scan',None)
                    record('tracking_interrupted',dict(reason=str(exc),last_anomaly=getattr(arm,'last_anomaly',None),
                            pitch_temperature=scene.motion_io.get('pitch_temperature'),
                            tick_scan=stop_scan(latest) if latest is not previous_scan else None,
                            prior_scan=stop_scan(previous_scan),
                            held_goals=arm.goal[:],observed_ticks=arm.pos[:]))
                    raise
                report_time=time.monotonic()
                row=scene.report(report_time)
                face_fresh=0<=report_time-scene.show.face_stamp<=.24
                row['tracking_input']=bench.source if bench is not None else 'lamp_camera'
                if bench is not None and bench.source=='generated_short_pitch':
                    row['short_pitch_goal']=getattr(bench,'pitch_signal',None)
                row['head_cue']=scene.show.cue_name
                row['face_pitch']={'error_px':scene.show.face_error if face_fresh else None,
                                   'offset_ticks':round(scene.show.face_offset,1),'lead_ticks':round(scene.show.pitch_lead,2)}
                row['pitch_motion']=dict(path_speed=round(scene.show.face_speed,2),
                        braking_trim=round(scene.show.braking_trim,2),
                        resumed_speed=round(scene.show.resumed_speed,2),
                        held_drift=scene.show.pitch_drift_held,
                        lead_speed=round(scene.show.pitch_lead_rate,2),
                        shaft_speed=round(scene.show.pitch_shaft_rate,2),
                        settling=scene.show.settling_pitch)
                if scene.motion_io.get('issued'):
                    row['issued_speed_words']=scene.motion_io['issued']
                row['face_bearing']=scene.show.face_solution if face_fresh else None
                record(row['phase'],row)
                period=scene.show.scan_review_period if scene.show.confirm else .020
                time.sleep(max(.001,t+period-time.monotonic()))
        guard(scene.c.phase=='desk_handoff' and row['show_outcome'] in ('no_person','followed','lost_person'),
              'no scene return request')
        return_with_support(fd,capture('return_entry'),capture,cancelled,record)
        h=capture('desktop_readback')
        at_desk(h)
        done=True
        record('desk_verified',dict(h,show_outcome=row['show_outcome']))
    finally:
        with dispatch():
            if load('options.json')==options:
                store('options.json',dict(select(prior,'normal',time.time()),mode='on') if done else prior)
