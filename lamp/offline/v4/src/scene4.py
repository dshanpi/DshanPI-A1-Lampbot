"""Position-only five-axis lamp controller. Invoked by a feedback owner.
No device discovery or opening, no torque command, no autostart.
"""
from trajectory4 import (DESK,LOOK,FOLD,FOLDED,LEFT,RIGHT,HIGH,READ,CAPS,PROFILES,
                         Curve,rise,fold,expression,ramp,diff)
from lamp_arm import within,guard,clamp,WRIST5_LOW_ALARM_RAW
from desk_thermal4 import valid_desk_temperatures
from trajectory4 import GAZE,GAZE_FEEDBACK,from_raised_wrist,desk_to_look
from pan4 import PanFollow
from scenes import error
from recovery import Recovery
from elbow_progress import ElbowProgress
from arrival4 import ArrivalSpeeds
from exit4 import END,REBOOT_REST,SUPPORT,identified,same_support

# Keep the pose briefly if someone is occluded. PanFollow already ramps the
# pan speed to zero on stale detections before this dwell expires.
PAN_HOLD_DELAY = .42

# Extra *measured* folded start after a verified one-way retraction. Never
# substitute a folded position based on elbow angle alone.
def shoulder_entry(a):
    return (getattr(a,'shoulder_clear',False) and getattr(a,'inward_complete',False)
        and a.goal==[2050,1140,3086,2768,2626] and 3083<=a.pos[2]<=3108
        and abs(a.pos[1]-1140)<=12 and all(abs(a.pos[k]-a.goal[k])<=4 for k in (0,3,4))
        and max(a.current_load)<235)
ARC=[2017,1487,2918,2616,2643]
CONT=[2017,1487,2910,2617,2642]
EASED=[2018,1487,2910,2619,2641]
def eased_entry(a):
    return (getattr(a,'eased_verified',False) and a.goal==EASED and
        diff(a.pos,[2020,1490,2923,2622,2644])<=4 and 2920<=a.pos[2]<=2926
        and 70<=a.current_load[2]<=148 and max(a.current_load[k] for k in (0,1,3,4))<=85)
def arc_entry(a):
    if eased_entry(a):return True
    if getattr(a,'turn_measured',False) and a.goal==CONT:
        return (all(abs(a.pos[k]-CONT[k])<=8 for k in (0,1,3,4)) and 2935<=a.pos[2]<=2948
            and a.current_load[2]<=320 and max(a.current_load[k] for k in (0,1,3,4))<=100)
    return (getattr(a,'arc_measured',False) and a.goal==ARC
        and diff(a.pos,[2020,1487,2953,2615,2645])<=4 and a.pos[2]<=2953
        and a.current_load[2]<=292 and max(a.current_load[k] for k in (0,1,3,4))<=100)
def raised_wrist_entry(a):
    return (getattr(a,'stock_verified',False) and a.goal==GAZE and diff(a.pos,GAZE_FEEDBACK)<=4
            and 18<=a.pos[2]-a.goal[2]<=29 and 12<=a.pos[3]-a.goal[3]<=21
            and a.current_load[2]<=238 and a.current_load[3]<=175
            and max(a.current_load[k] for k in (0,1,4))<=80)
def reboot_retracted(a):
    origin=getattr(a,'cold_origin',None)
    return (getattr(a,'inward_complete',False) and getattr(a,'stock_verified',False)
            and origin is not None and identified(origin) and same_support(origin,REBOOT_REST)
            and a.goal[2]==END and a.goal[1]==getattr(a,'assist_shoulder',origin[1])
            and 0<=a.goal[1]-origin[1]<=105 and abs(a.pos[1]-a.goal[1])<=12
            and all(a.goal[k]==origin[k] and abs(a.pos[k]-origin[k])<=8 for k in (0,3,4))
            and 3077<=a.pos[2]<=3108 and within(a.pos) and max(a.current_load)<245)

def fold_entry(a):
    if raised_wrist_entry(a):return True
    if arc_entry(a):return True
    if shoulder_entry(a) or reboot_retracted(a):return True
    if diff(a.goal,FOLD)<=5 and diff(a.pos,FOLDED)<=16:return True
    return (getattr(a,'inward_complete',False) and a.goal[2]==3080 and diff(a.goal,[2050,1035,3080,2768,2625])<=3
        and all(abs(a.pos[k]-a.goal[k])<=8 for k in (0,1,3,4))
        and 3077<=a.pos[2]<=3108 and max(a.current_load)<245)
def lift_points(a):
    if raised_wrist_entry(a):return from_raised_wrist()
    pts=rise()
    if eased_entry(a):return [([2018,1487,2892,2619,2641],21)]+pts[8:]
    if arc_entry(a):return [([2018,1487,2892,2619,2641],18)]+pts[8:]
    if shoulder_entry(a):
        # Do not reverse the raised shoulder to the old 1094 waypoint.
        for i in range(6):
            q=pts[i][0]
            w=1-i/5.
            q[0]+=round(34*w)
            q[4]-=round(23*w)
            if i<=2:q[2]=3086
        pts[0][0][1]=1152
        pts[0][0][3]=2725
        return pts
    recent=reboot_retracted(a)
    if recent or (getattr(a,'inward_complete',False) and a.goal[2]==3080 and diff(a.goal,[2050,1035,3080,2768,2625])<=3):
        return cold_lift_points(a.goal,recent)
    return pts

def cold_lift_points(goal,recent):
    pts=rise()
    for i in range(6):
        q=pts[i][0]
        w=max(0.,1.-i/5.)
        if recent:
            q[1]+=round((goal[1]-1035)*w)
            q[3]+=round((goal[3]-2768)*w)
        q[0]+=round((goal[0]-2016)*w)
        q[4]-=round((2649-goal[4])*w)
        if i<=2:q[2]=3080
    return pts

def elastic_wait(tracker,t,position,goal,load):
    """Pause for actual encoder progress at the shoulder-to-elbow transition."""
    return (2920<=position<=2950 and tracker.since is not None and
        t-tracker.since>=.46 and tracker.anchor-position<2 and
        tracker.initial_goal-goal>=10 and position-goal>=42 and
        load-tracker.initial_load>=72)
def elbow_relief_confirmed(gain,lag,unloaded,load):
    """Measured encoder catch-up and less effort on one unchanged elbow goal."""
    return gain>=8 and -2<=lag<=46 and unloaded>=60 and 0<=load<400


def valid_joint_temperatures(temps, loaded_elbow=False, support_only=False):
    if len(temps)!=5:
        return False
    if loaded_elbow:
        elbow_limit=50 if support_only else 47
        return all(0<t<(elbow_limit if axis==3 else 38) for axis,t in enumerate(temps,1))
    return all(0<t<40 for t in temps)

def wrist_reviewable(axis, volts, confirming):
    upper = 5.0 if confirming else 4.9
    return (axis == 5 and WRIST5_LOW_ALARM_RAW / 10 < volts < upper
            or axis == 4 and 4.5 <= volts < upper)


def check_joint_feedback(a):
    guard(tuple(a.ids)==(1,2,3,4,5) and a.torque[:5]==[1]*5 and (a.active_caps==[900]*5 or getattr(a,'stock_verified',False) and a.active_caps==[1000]*5),'held five only')
    guard(all(x[4]==0 for x in a.feedback) and not a.hold and not a.warning and not a.expected,'joint alarm')
    guard(within(a.pos) and within(a.goal),'calibration')
    guard(all(abs(x-y)<=n for x,y,n in zip(a.pos,a.goal,(23,34,60,34,17))),'following error')
    guard(all(x<n for x,n in zip(a.current_load,(156,265,485,245,145))),'load')
    guard(all(abs(r[0]-v)<=12 for r,v in zip(a.feedback,a.goal)),'servo reference')


def health(a):
    check_joint_feedback(a)
    if getattr(a,'desk_temp_limit',None) is not None:
        guard(valid_desk_temperatures(a.temp),'temperature outside demo range')
    else:
        guard(valid_joint_temperatures(a.temp,getattr(a,"elbow_support_reviewed",False),
                                       getattr(a,"elbow_support_only",False)),'check temperature/supply')
    guard(4.9<=min(a.volts)<=max(a.volts)<=5.9,'check temperature/supply')


class WristNods:
    """Count measured pitch down/up cycles on this one commanded greeting."""
    def __init__(self,curve,initial_measured_wrist):
        # The blended curve rounds a reversal before reaching the waypoint.
        # Find where its wrist velocity changes sign, in trajectory time.
        self.turns=[(0.,curve.start[3])]
        for n in range(1,len(curve.velocity)):
            incoming=curve.velocity[n-1][3]
            outgoing=curve.velocity[n][3]
            if incoming*outgoing>=0:continue
            lo=curve.knots[n]
            hi=lo+curve.width
            for _ in range(20):
                mid=(lo+hi)/2
                if curve.evaluate(mid)[1][3]*incoming>0:lo=mid
                else:hi=mid
            self.turns.append((hi,round(curve.evaluate(hi)[0][3])))
        self.turns.append((curve.duration,curve.finish[3]))
        self.count=0
        self.cycle=0
        self.done=False
        self.last_time=None
        self.neutral=self.baseline=self.previous=initial_measured_wrist
        self.peak=None

    def observe(self,t,elapsed,commanded,actual):
        if len(self.turns)!=5 or self.last_time is not None and t<=self.last_time:
            return self.count
        # Samples at exactly 80 ms on a millisecond logger can subtract to
        # 0.08000000000000007 in binary floating point.
        paired=self.last_time is not None and t-self.last_time<=.08+1e-9
        self.last_time=t
        valley_time,valley=self.turns[2]
        if self.cycle==0 and elapsed>valley_time and commanded>=valley+2:
            # The next downward command has cleared the intermediate valley.
            # A missed first cycle cannot borrow the second peak.
            self.cycle=1
            self.done=False
            self.peak=None
            self.baseline=min(self.previous,actual)
            paired=False
        i=2*self.cycle
        start=self.turns[i][1]
        top_time,top=self.turns[i+1]
        end=self.turns[i+2][1]
        down,up=top-start,top-end
        if not self.done and min(down,up)>0:
            # Require at least two thirds of each planned stroke and allow
            # at most the existing 24-count wrist arrival tolerance.
            min_down=down-min(24,down//3)
            min_up=up-min(24,up//3)
            home_band=min(12,up//4)
            if self.peak is None and elapsed<top_time and commanded<=start+home_band:
                self.baseline=min(self.baseline,actual)
            if paired and commanded>=start+min_down:
                peak=min(self.previous,actual)
                if peak>=self.baseline+min_down:
                    self.peak=peak if self.peak is None else max(self.peak,peak)
            # Use two distinct encoder samples beyond each threshold; a
            # solitary high/low sample cannot confirm either half-cycle.
            returned=max(self.previous,actual)
            # Old measured greetings can reach the original neutral between
            # nods, while this blended path turns above it. Use the measured
            # local baseline for downstroke depth and the original neutral
            # for the commanded return posture.
            return_limit=self.neutral+(end-self.turns[0][1])+home_band
            if (paired and self.peak is not None and elapsed>=top_time and commanded<=end+home_band
                and self.peak-returned>=min_up and returned<=return_limit):
                self.count+=1
                self.done=True
        self.previous=actual
        return self.count

class Show:
    reacquire_after=PAN_HOLD_DELAY
    look_dwell=.40
    completed=0
    short_reach=False
    def accepts_extra_start(self,a):
        return False
    def __init__(self,c,t,style='greet',seconds=60,fold_first=False):
        a=c.a
        guard(c.phase in ('read','pause') and not c.queue and not c.reason,'not released for movement')
        health(a)
        guard((style in PROFILES or style=='lift-return') and 12<=seconds<=60,'scene')
        guard(min(a.volts)>=5. and all(r[0]==g and not r[5] for r,g in zip(a.feedback,a.goal)),'moving at start')
        self.folded=fold_entry(a)
        guard(self.folded or (diff(a.pos,DESK)<=22 and diff(a.goal,READ)<=18) or self.accepts_extra_start(a),'use a verified starting pose')
        self.c=c
        self.a=a
        self.style=style
        self.follow_seconds=seconds
        self.t0=self.last=t
        self.follow=PanFollow()
        self.recovery=Recovery()
        self.progress=ElbowProgress()
        self.seen=[]
        self.last_seen=-100.
        self.waiting_person=False
        self.pan_resumes=0
        self.confirm=0
        self.last_wrist4_review=-100.
        self.review_axes=set()
        self.review_started=None
        self.finished=False
        self.arrival=None
        self.path=None
        self.events=[]
        # Budget each planned path once, including an optional fold, a late
        # acquisition, and the full return from either taught pan boundary.
        # Keep a separate deadline on each path to catch a stuck segment.
        self.limit=t+4.2+self.look_dwell+seconds+4.
        c.greet_at=c.search_at=c.first_track=None
        c.last_pan=-10.
        c.detected=c.greeted=False
        c.show_outcome=None
        c.confirmed_nods=c.planned_nods=self.completed=0
        self.wrist_nods=None
        c.valid_samples=c.pan_steps=0
        c.best_error=c.first_error=None
        if hasattr(c,'tracker'):c.tracker.err=None
        self.release_clock=t
        self.last_motion=t
        self.anchor=a.pos[:]
        self.anchor_goal=a.goal[:]
        self.axis_time=[t]*5
        self.scale=1.
        self.lag_since=None
        self.blocked=False
        c.mode='smart';c.queue=[];c.wake_at=t
        if fold_first and not self.folded:self.plan('fold',fold(),t)
        else:self.lift(t)
    def lift(self,t):
        if self.folded:self.plan('rise',lift_points(self.a),t)
        else:self.plan('to_look',desk_to_look(self.a.goal),t)
    def phase(self,name,t):
        self.c.phase=name
        if name!='notice' and hasattr(self.c,'tracker'):self.c.tracker.err=None
        self.events.append((round(t-self.t0,3),name))
        self.c.arrived=t
        self.path=None
        self.arrival=None
    def scene_curve(self,name,points):
        return Curve(self.a.goal,points,.64 if name=='gesture' else .84)

    def plan(self,name,points,t):
        self.phase(name,t)
        self.path=self.scene_curve(name,points)
        self.wrist_nods=None
        if name=='gesture' and self.style=='greet':
            self.wrist_nods=WristNods(self.path,self.a.pos[3])
            self.c.planned_nods=2
        self.arrival_speeds=ArrivalSpeeds(self.a.goal,t) if name in ('fold','rise','to_look','to_read') else None
        self.elapsed=0.
        budget=1.6*self.path.duration+2.2
        self.deadline=t+budget
        self.limit+=budget
        self.scale=1.
    def stop(self,reason):
        self.blocked=True
        self.c.reason=str(reason)
        self.c.phase='fault_hold'
        self.c.mode='pause'
        self.c.queue=[]
        self.path=None
        self.follow.stop_motion()
    def recheck(self,t,axis,volts,samples,*,separate_verified_pitch=False,held_pitch_repeat=False):
        """The bus owner freezes the command and independently obtains three replies."""
        try:
            guard(not self.blocked and not self.finished,'recurring voltage')
            waiting=getattr(self,'elbow_wait',None)
            fixed=waiting is not None and waiting['goals']==self.a.goal
            if axis==4 and volts<4.9 and not fixed:
                guard((t-self.last_wrist4_review>=2. or separate_verified_pitch) and
                      (not self.confirm or 4 not in self.review_axes) or
                      (held_pitch_repeat and self.confirm==1 and self.review_axes=={4}
                       and volts==4.8 and self.c.phase=='notice' and self.a.goal==self.review_goals),
                      'recurring voltage')
            guard(wrist_reviewable(axis,volts,self.confirm) and len(samples)==3 and
                  all(5.0<=v<=5.9 and 0<h<getattr(self.a,'desk_temp_limit',38) and not err
                      for ms,v,h,err,_ in samples)
                  and 0<samples[0][0]<samples[1][0]<samples[2][0]<=250,'unconfirmed voltage')
            if self.confirm:
                guard(t-self.review_started<4.,'wrist voltage failed to stabilize')
                guard(self.a.goal==self.review_goals and (5 not in self.review_axes or
                      abs(self.a.pos[4]-self.a.goal[4])<=self.review_wrist_error+2),
                      'wrist changed during voltage review')
            else:
                self.review_started=t
                self.review_goals=self.a.goal[:]
                self.review_axes.clear()
            if axis==5 and 5 not in self.review_axes:self.review_wrist_error=abs(self.a.pos[4]-self.a.goal[4])
            if axis==4:self.last_wrist4_review=t
            self.review_axes.add(axis)
            self.begin_feedback_hold(t)
        except Exception as exc:
            self.stop(exc)
            raise
    def begin_feedback_hold(self,t):
        self.confirm=12
        self.recovery.pause(self.c.phase in ('rise','to_read'),self.a.goal,self.a.pos)
        if self.arrival_speeds:self.arrival_speeds=ArrivalSpeeds(self.a.goal,t)
        self.follow.stop_motion()
        # A bus hold freezes motors. A camera-aware tracker can still
        # use its recent, already confirmed sightings at the deadline.
        if not (getattr(self,'overlap_tracking_scans',False) and self.c.phase=='notice'
                and not self.waiting_person and self.confirmed_person(t)):
            self.seen.clear()
        self.arrival=None
        self.last=t
        self.scale=0.
    def rise_clearance(self,pos,goal):
        return pos[1]>=1200 and pos[3]<2700

    def holding_axis_target(self,axis):
        return False

    def axis_travel_limit(self,axis):
        return (12,20,27,21,12)[axis]

    def elbow_lag_bound(self):
        return 55

    def safety(self,t):
        a=self.a
        health(a)
        p,g,L=a.pos,a.goal,a.current_load
        phase=self.c.phase
        # The loaded turn starts only with the shoulder already up and
        # wrist tucked. Prior full-frame traces crossed 2950 with lag 35-42.
        turn=(phase=='rise' and 2950<p[2]<=2959 and 2890<=g[2]<=2940
              and 1478<=p[1]<=1498 and 1478<=g[1]<=1498
              and 2600<=p[3]<=2630 and 2600<=g[3]<=2630
              and abs(g[1]-p[1])<=12 and abs(g[3]-p[3])<=15)
        if turn:
            guard(0<=p[2]-g[2]<=42 and L[2]<=348 and a.temp[2]<38,'loaded turn')
            if p[2]-g[2]>=38 and abs(g[2]-self.anchor_goal[2])>=6:
                guard(t-self.axis_time[2]<.60,'no progress at loaded turn')
        elif phase in ('rise','fold') and max(p[2],g[2])>2950:
            guard(abs(p[2]-g[2])<=36 and L[2]<=285 and p[2]<=3110,'fold clearance')
        if phase=='rise':
            guard(self.progress.observe(t,p[2],g[2],L[2]),'stalled raising')
            if g[2]<3079:guard(self.rise_clearance(p,g),'shoulder first')
            if 2920<=p[2]<=2950:guard(abs(p[2]-g[2])<=50 and L[2]<=408,'turn exit load')
            if g[2]<2920:guard(p[1]>1440 and p[2]<2980,'shoulder behind')
        if phase=='fold':
            guard(g[2]-p[2]<=(11 if p[2]>2950 else 22),'fold resistance')
            if g[2]>2920:guard(p[1]<1110 and p[3]<2805 and L[2]<245,'fold alignment')
        for i in range(5):
            if abs(p[i]-self.anchor[i])>=2:
                self.anchor[i]=p[i]
                self.anchor_goal[i]=g[i]
                self.axis_time[i]=t
            travel=min(abs(g[i]-self.anchor_goal[i]),abs(g[i]-self.anchor[i]))
            if travel<3 or self.holding_axis_target(i):self.axis_time[i]=t
            if travel>=self.axis_travel_limit(i):
                guard(t-self.axis_time[i]<.90,'axis %d not following'%(i+1))
    def send(self,q,caps=CAPS):
        a=self.a
        guard(not self.blocked and not self.confirm and within(q) and diff(q,a.goal)<=3,'step')
        if q!=a.goal:a.step(q,3,caps)
        return q==a.goal
    def measurement(self,t,d):
        return error(d,t,True)

    def observe(self,t,d):
        pair=self.measurement(t,d)
        self.seen=[r for r in self.seen if t-r[0]<.40]
        if self.waiting_person and not pair and self.seen and self.last_seen<d.get('stamp',0)<=t:
            self.seen.clear()
        if not pair or d['stamp']<=self.last_seen:return
        self.last_seen=d['stamp']
        if self.seen and self.seen[-1][1]!=pair[0]:self.seen.clear()
        self.seen.append((self.last_seen,*pair))
        self.c.valid_samples+=1
    def confirmed_person(self,t):
        last=self.seen[-3:]
        return len(last)==3 and t-self.last_seen<=.20 and max(r[2] for r in last)-min(r[2] for r in last)<=52
    def lock(self,t,dt):
        if not self.confirmed_person(t):return False
        last=self.seen[-3:]
        self.follow.reset()
        if self.path and dt>0:
            # Continue from the last issued scan sample, including its sub-tick
            # remainder. The first PD update consumes this control period.
            pos,vel=self.path.evaluate(self.elapsed)
            _,prev_vel=self.path.evaluate(max(0.,self.elapsed-dt*self.scale))
            self.follow.last=t-dt
            self.follow.previous_pos=self.follow.pan_at(t-dt)
            self.follow.velocity=self.follow.request=clamp(vel[0]*self.scale,-self.follow.max_speed,self.follow.max_speed)
            self.follow.acceleration=clamp((vel[0]-prev_vel[0])*self.scale/dt,-self.follow.max_acceleration,self.follow.max_acceleration)
            self.follow.fraction=pos[0]-self.a.goal[0]
            self.follow.servo_filter.path=pos[0]
        self.phase('notice',t)
        for stamp,key,offset in last:self.follow.see(t,stamp,(key,offset))
        self.timeout=t+self.follow_seconds
        self.c.detected=True
        self.c.best_error=self.c.first_error=abs(last[-1][2])
        return True
    def waking_done(self,t):
        return t-self.c.wake_at>=4.2

    def waiting_pan(self,t):
        return self.a.goal[0]

    def notice_done(self):
        return abs(self.follow.velocity)<1.

    def farewell_available(self):
        return diff(self.a.goal[1:],HIGH[1:])<=25

    def notice_pose(self,t,pan):
        return [pan,*self.a.goal[1:]]

    def returning(self,t):
        a=self.a
        if abs(a.goal[0]-DESK[0])>155:
            self.plan('front',[([LOOK[0],*a.goal[1:]],64)],t)
        else:self.plan('to_read',[(READ,74)],t)
    def arrived(self,t):
        c,a=self.c,self.a
        name=c.phase
        target={'fold':FOLDED,'rise':LOOK,'to_look':LOOK,'to_read':DESK}.get(name)
        if target:guard(diff(a.pos,target)<=22,'end feedback '+name)
        else:guard(abs(a.pos[0]-a.goal[0])<=20 and abs(a.pos[3]-a.goal[3])<=24,'gesture feedback')
        if name=='fold':
            guard(max(a.current_load)<245 and abs(a.goal[2]-a.pos[2])<=24,'fold feedback')
            self.folded=True
            self.lift(t)
        elif name in ('rise','to_look'):
            if self.style=='lift-return':
                self.phase('look_hold',t)
                return
            # Only after all five joints have settled and LOOK was measured.
            self.phase('waking',t)
            c.wake_at=t
        elif name in ('scan','gesture','front'):
            if name=='scan':
                c.show_outcome='no_person'
            elif name=='gesture':
                if self.style=='greet':
                    c.greeted=c.confirmed_nods==2
                else:
                    c.greeted=True
                    self.completed=1
            self.returning(t)
        elif name=='to_read':
            self.phase('read',t)
            c.mode='read'
            self.finished=True
    def advance(self,t,dt,ceiling):
        a=self.a
        guard(t<self.deadline,'path timeout')
        if self.c.phase=='gesture' and self.wrist_nods:
            self.completed=self.c.confirmed_nods=self.wrist_nods.observe(t,self.elapsed,a.goal[3],a.pos[3])
        if self.arrival_speeds:self.arrival_speeds.observe(t,a.goal,a.feedback)
        if self.elapsed>=self.path.duration:
            guard(a.goal==self.path.finish,'unfinished path')
            if any(r[0]!=x or r[5] for r,x in zip(a.feedback,a.goal)):
                self.arrival=None
                return
            if self.arrival is None:self.arrival=t
            if t-self.arrival>=(.81 if self.c.phase=='fold' else .24):self.arrived(t)
            return
        lag=abs(a.pos[2]-a.goal[2])
        # Withhold the NEXT setpoint before an encoder delay can turn
        # into an overload. Freeze the path clock, never catch up by jumping.
        bound=self.elbow_lag_bound()
        if self.c.phase=='rise' and a.pos[2]>=2920:
            if a.pos[2]<=2950:bound=49
            elif a.pos[2]<2960 and a.pos[1]>=1478 and a.pos[3]<=2630:bound=41
            else:bound=34
        slow_joint=(self.c.phase=='rise' and elastic_wait(self.progress,t,a.pos[2],a.goal[2],a.current_load[2]))
        if lag>=bound or slow_joint:
            self.recovery.cruise_duration=None
            if self.lag_since is None:self.lag_since=t
            guard(t-self.lag_since<.46,'elbow did not catch up')
            self.scale=0.
            return
        self.lag_since=None
        want=min(1.,(bound+2-lag)/7.,(484-a.current_load[2])/76.)
        cruise=self.recovery.cruise_step(t,dt,want)
        if cruise is None:
            self.scale=min(ceiling,clamp(self.scale+clamp(want-self.scale,-dt*7.,dt*1.8),0.,1.))
            advance=dt*self.scale
        else:
            self.scale,advance=cruise
        nxt=min(self.path.duration,self.elapsed+advance)
        q=self.path.sample(nxt)
        if self.c.phase=='rise' and q[2]<FOLD[2] and a.goal[2]>=FOLD[2]:
            guard(a.pos[1]>=1200 and a.pos[3]<2650 and a.current_load[2]<200 and lag<=23,'arm not clear')
        changes_target = q != a.goal
        caps=CAPS
        if self.arrival_speeds and changes_target:
            _, velocity=self.path.evaluate(nxt)
            caps=self.arrival_speeds.caps(q,velocity,self.scale,t)
        if self.send(q,caps):
            self.elapsed=nxt
            if changes_target:
                self.recovery.awaiting_write=False
        elif cruise is not None or self.recovery.awaiting_write:
            # The position window withheld the write. Discard this ramp and
            # start the feedback-limited recovery from rest on the held path.
            self.recovery.cruise_duration=None
            self.recovery.cruise_elapsed=0.
            self.recovery.awaiting_write=True
            self.recovery.ramp=t
            self.scale=0.
    def tick(self,t,d):
        if self.blocked or self.finished:return
        try:self.run(t,d)
        except Exception as exc:
            self.stop(exc)
            raise
    def recovery_ceiling(self,t,path):
        a=self.a
        return self.recovery.ceiling(t,a.goal,a.pos,a.current_load,path,self.elapsed)

    def check_voltage_hold(self,t):
        a=self.a
        guard(self.confirm and t-self.review_started<4.,'wrist voltage failed to stabilize')
        guard(a.goal==self.review_goals,'target changed during voltage review')
        if 5 in self.review_axes:
            error=abs(a.pos[4]-a.goal[4])
            guard(error<=self.review_wrist_error+2 and a.feedback[4][5] in (0,1),
                  'wrist moved away from held target')
            self.review_wrist_error=min(self.review_wrist_error,error)

    def run(self,t,d):
        c,a=self.c,self.a
        guard(0<=t-self.last<(.38 if self.confirm else .12) and (self.confirm or t<self.limit),'clock')
        dt=min(.026,t-self.last)
        self.last=t
        self.safety(t)
        if self.confirm:
            self.check_voltage_hold(t)
            guard(min(a.volts)>=5,'unstable during recheck')
            self.confirm-=1
            self.release_clock=t
            if not self.confirm:
                paused=t-self.review_started
                self.limit+=paused
                if self.path:self.deadline+=paused
                # The wrist had no new trajectory setpoints during this hold.
                # Exclude only verified hold time below the stall-error band.
                # A wrist still outside that band keeps its original clock.
                if (c.phase=='notice' and self.axis_time[3]<=self.review_started and
                        abs(self.review_goals[3]-self.a.pos[3])<self.axis_travel_limit(3)):
                    self.axis_time[3]+=paused
            return
        cruise_path=self.path if c.phase in ('rise','fold','to_read','to_look') else None
        ceiling=self.recovery_ceiling(t,cruise_path)
        self.follow.record(t,a.pos[0])
        if c.phase=='notice' and not self.waiting_person and t-self.last_seen>=self.reacquire_after:
            self.waiting_person=True
            self.follow.stop_motion()
            self.seen.clear()
        if c.phase in ('look','scan','notice'):self.observe(t,d)
        if c.phase in ('look','scan'):self.lock(t,dt)
        if self.path:
            self.advance(t,dt,ceiling)
            return
        if c.phase=='look_hold':
            guard(diff(a.pos,LOOK)<=22,'look arrival drift')
            if t-c.arrived>=1.2:self.returning(t)
        elif c.phase=='waking' and self.waking_done(t):
            self.phase('look',t)
        elif c.phase=='look' and t-c.arrived>=self.look_dwell:
            c.search_at=t
            self.plan('scan',[([x,*a.goal[1:]],64) for x in (LEFT,RIGHT,LOOK[0])],t)
        elif c.phase=='notice':
            if self.waiting_person and t<self.timeout and self.confirmed_person(t):
                self.waiting_person=False
                self.pan_resumes+=1
                self.follow.key=None
                self.follow.locked=False
                for stamp,key,offset in self.seen[-3:]:
                    self.follow.see(t,stamp,(key,offset))
            if not self.waiting_person and t<self.timeout:
                self.follow.see(t,d.get('stamp',0),self.measurement(t,d))
            old=a.goal[0]
            if self.waiting_person:
                q=self.waiting_pan(t)
            else:
                self.follow.recentering=False
                q=self.follow.drive(a,t,remaining=self.timeout-t)
            if hasattr(c,'tracker'):
                c.tracker.err=self.follow.err if t-self.last_seen<.28 else None
            pose=self.notice_pose(t,q)
            if pose!=a.goal and self.send(pose) and a.goal[0]!=old:
                self.follow.travel+=abs(a.goal[0]-old)
                c.pan_steps+=1;c.last_pan=t
            if self.follow.raw is not None:c.best_error=min(c.best_error,abs(self.follow.raw))
            if t>=self.timeout and self.notice_done():
                person_present=not self.waiting_person and t-self.last_seen<.28 and len(self.seen)>=3
                c.show_outcome='followed' if person_present else 'lost_person'
                if person_present and abs(self.seen[-1][2])<65 and self.farewell_available():
                    c.greet_at=t
                    self.plan('gesture',expression(a.goal,self.style),t)
                else:self.returning(t)
