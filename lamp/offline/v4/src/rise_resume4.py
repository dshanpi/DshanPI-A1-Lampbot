"""Resume the remaining original assisted cold-rise curve on a held five-axis lamp."""
import time
from collections import deque
from math import ceil,isfinite

from arrival4 import ArrivalSpeeds
from elbow_progress import ElbowProgress
from lamp_arm import clamp,guard,within,pack,load,WRIST5_LOW_ALARM_RAW
from rise_entry4 import held_packet_position,require_lag_recovery,reviewed_wrist_axis
from powerwatch4 import sample
from scene4 import Show,cold_lift_points,elbow_relief_confirmed,health,valid_joint_temperatures
from trajectory4 import CAPS,Curve,DESK,LOOK,READ,diff
from witness4 import WitnessArm,WitnessSession
from unwind4 import measured_stall,relieve


def settled_rise_position(p,source):
    q=source['goals']
    return (held_packet_position(p,source)
            and all(abs(x-y)<=m for x,y,m in zip(p,q,(23,34,60,34,17))))


def verify_rise_hold(h,source,*,review_wrist=False):
    q,p=h['raw_goals'],h['ticks']
    guard(h['goals']==q==source['goals'] and within(p) and within(q)
          and len(source['ticks'])==5 and within(source['start_goals'])
          and source['start_goals'][2]==3080 and source['seq']>0
          and h['torque_on']==h['locked']==[1]*5 and h['actual_caps']==[1000]*5,
          'interrupted rise hold registers')
    guard(settled_rise_position(p,source)
          and len(h['feedback'])==5 and all(len(r)==6 and r[0]==g and not r[1] and not any(r[4:])
                                      for r,g in zip(h['feedback'],q))
          and len(h['temps'])==len(h['load'])==len(h['volts'])==5 and
          all(0<=x<m for x,m in zip(h['load'],(156,265,485,245,145)))
          and (valid_joint_temperatures(h['temps'],True,support_only=source.get('assist_support_temperature_verified') is True
                                        and source.get('assist_next') is True and not source.get('assist_recovered'))
               if source.get('assist_temperature_verified') is True
               else 0<min(h['temps'])<=max(h['temps'])<38)
          and (all(5<=v<=5.9 for v in h['volts']) or review_wrist and
               reviewed_wrist_axis(h['volts'],source.get('assist_elbow'))),
          'interrupted rise hold feedback')
    require_lag_recovery(h,source)
    return True


def locate_curve(source):
    start,q=source['start_goals'],source['goals']
    path=Curve(start,cold_lift_points(start,True),.84)
    if 'curve_time' in source:
        at=source['curve_time']
        guard(type(at) in (float,int) and isfinite(at) and 0<at<path.duration and path.sample(at)==q,
              'recorded original path time disagrees with held targets')
        return path,at
    # Identify the contiguous interval where ALL five rounded targets match
    # the verified terminal write. Refuse an ambiguous or off-curve state.
    nearby=[]
    for i in range(ceil(path.duration/.02)+1):
        if diff(path.sample(i*.02),q)<=1:nearby.append(i)
    matches=[]
    for i in sorted({j for n in nearby for j in range(max(0,n*20-20),n*20+21)}):
        if path.sample(i*.001)==q:matches.append(i)
    guard(matches and matches[-1]-matches[0]+1==len(matches)
          and 0<matches[0] and matches[-1]*.001<path.duration,'cannot uniquely match held target to original rise')
    return path,.0005*(matches[0]+matches[-1])


class ReviewedRiseArm(WitnessArm):
    def check_entry(self,h):
        # The owner has just acquired the full raw frame, after the independent
        # stationary review on this same locked bus. The first new serial scan
        # goes through Session.tick's wrist reviewer *before* any goal write.
        self.torque[:5]=h['torque_on']
        self.active_caps=h['actual_caps'][:]
        self.feedback=[r[:] for r in h['feedback']]
        self.current_load=h['load'][:]
        self.volts=h['volts'][:]
        self.temp=h['temps'][:]


class ShoulderStartup:
    """One measured inward start on the current camera-verified support."""
    def __init__(self,a,receipt):
        guard(receipt.get('verified') is True and receipt.get('encoder_ok') is True
              and receipt.get('optical',{}).get('ok') is True and receipt.get('goals')==a.goal
              and len(receipt.get('end_ticks',[]))==5 and diff(receipt['end_ticks'],a.pos)<=2
              and 2225<=a.pos[2]<=2229 and a.current_load[2]<=300,
              'unverified optical shoulder start')
        if receipt.get('kind')=='supported_inward':
            q=a.goal
            before,end=receipt.get('start_ticks',[]),receipt['end_ticks']
            optical=receipt['optical']
            guard(receipt.get('method')=='pitch_assisted' and optical.get('kind')=='single_stroke'
                  and len(optical.get('samples',()))==3 and all(m.get('ok') is True for m in optical['samples'])
                  and len(before)==5 and 1755<=before[1]<=1759
                  and 4<=before[1]-end[1]<=12 and 4<=before[1]-a.pos[1]<=12
                  and sum(abs(before[k]-end[k]) for k in (0,2,3,4))<=1
                  and max(abs(p[3]-3097) for p in (before,end,a.pos))<=2
                  and q[0]==2037 and q[2]==2195 and q[4]==2588
                  and 1724<=q[1]<1739 and 3088<=q[3]<=3100
                  and 0<=a.pos[1]-q[1]<=32 and a.current_load[1]<265 and (a.feedback[1][3]&32767)<=32
                  and receipt.get('start_goals')==[q[0],1739,q[2],q[3],q[4]],
                  'unverified shoulder motion on the stationary pitched wrist')
        else:
            guard(receipt.get('restored') is True and a.goal==[2037,1739,2195,3146,2588]
                  and 1749<=a.pos[1]<=1753 and abs(a.pos[3]-3146)<=3,
                  'unverified restored shoulder support')
        self.position=a.pos[1]
        self.initial_goal=a.goal[1]
        self.elbow=a.pos[2]
        self.loaded_at=None
        self.samples=0
        self.resolved=False
    def observe(self,a,t):
        if self.resolved:return
        gap=a.pos[1]-a.goal[1]
        current=a.feedback[1][3]&32767
        guard(-2<=gap<=34 and a.current_load[1]<265 and current<=32
              and a.pos[1]<=self.position+2 and a.pos[2]<=self.elbow+2
              and a.current_load[2]<=300,'optical shoulder startup support changed')
        moved=self.position-a.pos[1]>=3 and a.goal[1]<self.initial_goal
        self.samples=self.samples+1 if moved else 0
        if self.samples>=3:
            self.resolved=True
            return
        if gap>=31 or a.current_load[1]>=260 or current>28:
            if self.loaded_at is None:self.loaded_at=t
        if self.loaded_at is not None:
            guard(t-self.loaded_at<=.60,'optical shoulder did not break away on the verified support')
    def allows(self,a,packet):
        # Keep the synchronized path on its last packet while a bounded
        # preload settles. Never add more error to enable an elbow command.
        if self.resolved or packet==a.goal:return True
        if (a.pos[1]-a.goal[1]>=32 or (a.feedback[1][3]&32767)>28) and packet[1]<=a.goal[1]:
            return False
        if packet[1]>=a.goal[1]:return True
        return (a.feedback[1][0]==a.goal[1] and a.pos[1]-packet[1]<=32 and
                a.current_load[1]<=264 and (a.feedback[1][3]&32767)<=28)


class RiseContinuation(Show):
    witnessed_elbow=False
    startup_wrist_used=False
    cleared_elbow_packet=None
    shoulder_start=None

    def __init__(self,c,t,path,offset,recovered_stall=False,assisted=False,offload_origin=None,unload_reference=None,
                 *,style='lift-return',seconds=12,shoulder_receipt=None):
        self.original,self.offset=path,offset
        self.assisted_support=(c.a.goal[:],c.a.pos[:]) if assisted else None
        self.offload_origin=offload_origin if assisted else None
        self.elbow_wait=None
        self.elbow_waits=0
        self.recent_elbow=deque()
        self.recent_shoulder=deque()
        if shoulder_receipt is not None:
            guard(assisted and offset==0.,'camera evidence belongs to the restored entry')
            self.shoulder_start=ShoulderStartup(c.a,shoulder_receipt)
        self.last_loaded_hold=None
        self.wrist_elbow_progress=None
        self.breakaway=None
        self.unloaded_goal=None
        if (assisted and offload_origin is not None and unload_reference is not None and
                elbow_relief_confirmed(offload_origin[2]-c.a.pos[2],c.a.pos[2]-c.a.goal[2],
                                       unload_reference-c.a.current_load[2],c.a.current_load[2])):
            self.note_elbow_relief(c.a.goal[2])
        self.review_elbow_diverged=False
        self.support_wait=None
        self.pace_anchor=(t,c.a.pos[2],.40) if recovered_stall else None
        self.pace_delay=0.
        self.credit_position=c.a.pos[2]
        super().__init__(c,t,style,seconds,False)
        self.progress=ElbowProgress(lambda now:self.breakaway is not None or self.begin_elbow_wait(now,'stalled raising'))

    def rise_clearance(self,pos,goal):
        if super().rise_clearance(pos,goal):return True
        if self.assisted_support is None:return False
        held,measured=self.assisted_support
        # Only the already extended, unloaded posture can carry its verified
        # wrist angle into the lift. The generated path stays inside that
        # support and returns to the taught wrist angle as the elbow opens.
        return (max(held[3],measured[3])>=2700 and held[2]<2920 and measured[2]<2920
                and goal[2]<=held[2] and pos[2]<=measured[2]+2
                and pos[1]>1440 and goal[1]>1440 and goal[3]<=held[3]
                and pos[3]<=max(held[3],measured[3])+2)

    def extended_rise(self):
        return (self.c.phase=='rise' and self.a.pos[2]<2920 and self.elapsed<self.path.duration
                and self.path.evaluate(self.elapsed)[1][2]<0.)

    def recent_progress_anchor(self,t,p,g):
        return next((old_p for at,old_p,old_g in self.recent_elbow
                     if t-.95<=at<=t-.30 and old_p-p>=8 and old_g-g>=6),None)

    def note_elbow_relief(self,goal):
        self.unloaded_goal=goal
        self.witnessed_elbow=True
        self.startup_wrist_used=False

    def restore_progress(self,record,t):
        """Reattach the mechanical observer to its independently verified fixed packet."""
        age=record['active_seconds']
        guard(self.assisted_support is not None and record['goal']==self.a.goal[2] and
              all(type(record[k]) is int and 0<=record[k]<=4095 for k in ('goal','anchor','initial_goal'))
              and type(record['initial_load']) is int and 0<=record['initial_load']<485
              and type(record['frozen']) is bool and (age is None or
              type(age) in (int,float) and isfinite(age) and age>=0),'unverified prior elbow observer')
        progress=self.progress
        progress.anchor=record['anchor']
        progress.goal=record['goal']
        progress.initial_goal=record['initial_goal']
        progress.initial_load=record['initial_load']
        progress.last=t
        progress.since=None if age is None else t-age
        progress.frozen=record['frozen']
        self.witnessed_elbow=True

    def mechanically_clear(self):
        a=self.a
        return (self.extended_rise() and self.assisted_support is not None and
                self.elbow_wait is None and self.support_wait is None
                and not self.progress.latched and 0<=a.pos[2]-a.goal[2]<52 and a.current_load[2]<416)

    def recheck(self,t,axis,volts,samples):
        if not self.confirm:
            self.wrist_elbow_progress=None
            self.review_elbow_diverged=False
            self.review_elbow=(self.a.pos[2],self.a.current_load[2])
            a=self.a
            if (axis in (4,5) and self.mechanically_clear() and
                    (self.witnessed_elbow or self.recent_progress_anchor(t,a.pos[2],a.goal[2]) is not None)):
                self.wrist_elbow_progress=(tuple(a.goal),a.pos[2],a.current_load[2])
        super().recheck(t,axis,volts,samples)

    def begin_elbow_wait(self,t,reason):
        if not self.extended_rise():return False
        if self.elbow_wait is None:
            a=self.a
            self.unloaded_goal=self.breakaway=None
            self.witnessed_elbow=False
            # Some held packets have shown real unloading after 30–50 s.
            # The longer window never issues another write and cannot be
            # renewed without a new target or new measured elbow travel.
            supported=self.assisted_support is not None
            packet=tuple(a.goal)
            if supported and self.last_loaded_hold is not None:
                previous,p=self.last_loaded_hold
                if previous==packet and p-a.pos[2]<8:return False
            window=75. if supported else 2.
            if supported:self.last_loaded_hold=(packet,a.pos[2])
            self.elbow_wait=dict(at=t,goals=a.goal[:],position=a.pos[2],load=a.current_load[2],
                                 last_position=a.pos[2],reason=reason,confirmed=0,paused=0.,
                                 supported=supported,window=window)
            self.elbow_waits+=1
            self.scale=0.
            self.recovery.cruise_duration=None
            self.deadline+=window
            self.limit+=window
        elif reason=='stalled raising':
            self.elbow_wait['reason']=reason
        return True

    def holding_axis_target(self,axis):
        if self.assisted_support is None or self.c.phase!='rise':return False
        q=self.a.goal
        return ((self.elbow_wait is not None and self.elbow_wait['goals']==q)
                or (self.support_wait is not None and self.support_wait['goals']==q)
                or (self.recovery.held is not None and self.recovery.held[1]==tuple(q)))

    def axis_travel_limit(self,axis):
        if axis==1 and self.c.phase=='rise' and self.shoulder_start and not self.shoulder_start.resolved:
            # The entry has its own shorter 0.60 s timer at high preload.
            return 32
        if (axis==1 and self.c.phase=='rise' and getattr(self.path,'delayed_support',False)
                and self.path.support_elbow_origin-self.a.pos[2]>=30 and self.a.goal[1]<self.anchor_goal[1]
                and 0<self.a.pos[1]-self.a.goal[1]<=30 and self.a.current_load[1]<250):
            # The measured loaded shoulder first broke away at a 29-count
            # deflection. The separate 34-count/265-effort limits remain live.
            return 30
        return super().axis_travel_limit(axis)

    def elbow_lag_bound(self):
        return 57 if self.breakaway is not None else super().elbow_lag_bound()

    def update_breakaway(self,t):
        a=self.a
        g,p,L=a.goal[2],a.pos[2],a.current_load[2]
        gap=p-g
        if self.breakaway is None:
            if (self.unloaded_goal is None or self.confirm or self.elbow_wait is not None
                    or self.support_wait is not None or self.recovery.held or self.progress.latched
                    or not 2140<=g<min(2351,self.unloaded_goal) or not self.extended_rise()
                    or not (52<=gap<=53 and 416<=L<456)):
                return
            # The previous fixed packet must already have unloaded. Never
            # start this window on that packet, or an unconfirmed hold.
            self.breakaway=dict(at=t,goal=g,position=p,confirmed=0)
        w=self.breakaway
        if (gap>56 or L>=456 or p>w['position']+1 or self.support_wait is not None
                or not self.extended_rise()):
            guard(self.begin_elbow_wait(t,'stalled raising'),'stalled raising')
            return
        if self.confirm or self.recovery.held:
            # No position command may be emitted during a voltage review.
            # The live mechanical timer continues on its original packet.
            if t-w['at']>=1.5:guard(self.begin_elbow_wait(t,'stalled raising'),'stalled raising')
            return
        if p<=w['position']-3 and g<w['goal']:
            w['confirmed']+=1
        else:w['confirmed']=0
        if w['confirmed']>=3:
            # Three full samples show new inward encoder travel. The next
            # allowance starts from this measured position, never elapsed time.
            self.breakaway=dict(at=t,goal=g,position=p,confirmed=0) if gap>=52 else None
            self.unloaded_goal=g
            return
        if t-w['at']>=1.5:
            guard(self.begin_elbow_wait(t,'stalled raising'),'stalled raising')

    def send(self,q,caps=CAPS):
        requested=q
        if self.c.phase=='rise' and self.shoulder_start and not self.shoulder_start.resolved:
            if self.a.goal[1]-q[1]>1:
                fraction=1/(self.a.goal[1]-q[1])
                q=[start+round((end-start)*fraction) for start,end in zip(self.a.goal,q)]
            if not self.shoulder_start.allows(self.a,q):return False
            caps=type(CAPS)(caps)
            caps[2]=min(caps[2],24)
        w=self.breakaway
        if w is not None:
            elbow=q[2]
            if elbow<w['goal']-4 or self.a.pos[2]-elbow>56:
                return False
        return super().send(q,caps) and q==requested

    def safety(self,t):
        if self.confirm and self.assisted_support is not None:
            p,effort=self.review_elbow
            if self.a.pos[2]>p+1 or self.a.current_load[2]>effort+16:
                self.review_elbow_diverged=True
            self.review_elbow=(min(p,self.a.pos[2]),effort)
        if self.confirm and self.wrist_elbow_progress is not None:
            q,start_pos,start_load=self.wrist_elbow_progress
            a=self.a
            if (not self.mechanically_clear() or self.review_elbow_diverged or tuple(a.goal)!=q or
                    a.pos[2]>start_pos+1 or a.current_load[2]>start_load+8):
                self.wrist_elbow_progress=None
        if self.c.phase=='rise':
            if self.shoulder_start:self.shoulder_start.observe(self.a,t)
            while self.recent_elbow and self.recent_elbow[0][0]<t-.95:
                self.recent_elbow.popleft()
            self.recent_elbow.append((t,self.a.pos[2],self.a.goal[2]))
            if (not self.witnessed_elbow and not self.confirm and self.assisted_support is not None and
                    self.elbow_wait is None and self.recent_progress_anchor(t,self.a.pos[2],self.a.goal[2]) is not None):
                self.witnessed_elbow=True
            if getattr(self.path,'delayed_support',False) or self.shoulder_start:
                while self.recent_shoulder and self.recent_shoulder[0][0]<t-.8:
                    self.recent_shoulder.popleft()
                self.recent_shoulder.append((t,self.a.pos[1],self.a.goal[1]))
            if self.unloaded_goal is not None:self.update_breakaway(t)
        super().safety(t)
        a=self.a
        if self.breakaway is None and self.extended_rise() and a.pos[2]-a.goal[2]>=55:
            guard(self.begin_elbow_wait(t,'elbow did not catch up'),'elbow did not catch up')
        w=self.elbow_wait
        if w is not None:
            # The whole synchronized path stays on one packet while the elbow
            # takes up deflection. A reversal, added effort or timeout latches.
            guard(a.goal==w['goals'] and a.pos[2]<=w['last_position']+2 and
                  a.current_load[2]<=w['load']+20 and t-w['at']<=w['window'],w['reason'])
            w['last_position']=min(w['last_position'],a.pos[2])

    def recovery_ceiling(self,t,path):
        # A wrist recheck may finish during a mechanical hold. Keep its own
        # recovery gate pending until the load-bearing encoder has caught up.
        if self.elbow_wait is not None:return 0.
        a=self.a
        supported=False
        if self.recovery.held and not self.confirm:
            up,held,trigger=self.recovery.held
            if self.wrist_elbow_progress is not None:
                q,start_pos,start_load=self.wrist_elbow_progress
                supported=(up and held==q==tuple(a.goal) and self.mechanically_clear() and
                           not self.review_elbow_diverged and a.pos[2]<=min(trigger,start_pos)+1
                           and a.current_load[2]<=start_load+8)
                if supported:self.startup_wrist_used=True # historical trace field, never an authorization
            if self.cleared_elbow_packet==held==tuple(a.goal):
                supported=True
            self.cleared_elbow_packet=self.wrist_elbow_progress=None
        # A successful wrist review restarts only the path clock. It cannot
        # replace an encoder anchor, erase a mechanical timer or grant travel.
        try:return self.recovery.ceiling(t,a.goal,a.pos,a.current_load,path,self.elapsed,
                                         supported_stationary=supported)
        except RuntimeError as exc:
            if (str(exc)=='loaded elbow stationary after recheck' and self.assisted_support is not None
                    and not self.review_elbow_diverged and self.begin_elbow_wait(t,str(exc))):
                return 0.
            raise

    def support_ceiling(self,t,velocity,ceiling):
        """Let the load-bearing joints catch the fixed packet before retracting support."""
        a=self.a
        w=self.support_wait
        if w is not None:
            k=w['joint']
            e=(a.goal[k]-a.pos[k])*w['sign']
            guard(a.goal==w['goals'] and e<=w['gap']+2 and a.current_load[k]<=w['load']+20 and
                  t-w['at']<=75.,'support joint did not catch up')
            ready=(self.path.support_elbow_origin-a.pos[2]>=30 if w['lead'] else
                   e<=min(27,w['gap']-3) and a.current_load[k]<=w['load']+8)
            w['confirmed']=w['confirmed']+1 if ready else 0
            if w['confirmed']>=3:
                self.support_wait=None
                self.deadline-=75.-(t-w['at'])
                self.limit-=75.-(t-w['at'])
                self.recovery.ramp=t
                if self.arrival_speeds:self.arrival_speeds=ArrivalSpeeds(a.goal,t)
            return 0.
        delayed=getattr(self.path,'delayed_support',False)
        for k,max_load in ((1,265),(3,245)):
            if abs(velocity[k])<.01:continue
            direction=1 if velocity[k]>0 else -1
            gap=direction*(a.goal[k]-a.pos[k])
            lead=(delayed and k==1 and direction<0 and self.path.support_elbow_origin-a.pos[2]<30)
            if gap<=0 and not lead:continue
            # Slow the same five-axis clock as an outward error grows. An
            # initial shoulder command toward the encoder restores support.
            ceiling=min(ceiling,clamp(min((32-gap)/13.,(max_load-a.current_load[k])/40.),.12,1.))
            if k==1 and direction<0 and self.shoulder_start and not self.shoulder_start.resolved and not lead:
                # Old unqualified starts held at 29 counts. The verified
                # stroke needed 32. The packet and high-load timer above
                # bound this one startup, with wrist and elbow guards intact.
                continue
            following=((delayed or self.shoulder_start) and k==1 and direction<0 and any(old_p-a.pos[k]>=2 and
                       old_g-a.goal[k]>=1 and gap<=old_p-old_g+1 for _,old_p,old_g in self.recent_shoulder))
            gap_limit,load_limit=(32,257) if following else (29,max_load-17)
            if lead or gap>=gap_limit or a.current_load[k]>=load_limit and gap>=18:
                self.support_wait=dict(joint=k,goals=a.goal[:],sign=direction,gap=gap,
                                       load=a.current_load[k],at=t,lead=lead,confirmed=0)
                self.deadline+=75.
                self.limit+=75.
                self.scale=0.
                self.recovery.cruise_duration=None
                return 0.
        return ceiling

    def advance(self,t,dt,ceiling):
        a=self.a
        w=self.elbow_wait
        if w is not None:
            w['paused']+=dt
            lag=a.pos[2]-a.goal[2]
            moved=w['position']-a.pos[2]
            unloaded=w['load']-a.current_load[2]
            if w['supported'] or w['reason']=='stalled raising':
                recovered=(elbow_relief_confirmed(moved,lag,unloaded,a.current_load[2]) and
                           (w['supported'] or lag<=44))
            else:
                recovered=moved>=2 and -2<=lag<55 and unloaded>=0
            w['confirmed']=w['confirmed']+1 if recovered else 0
            if w['confirmed']>=3:
                if w['supported']:self.note_elbow_relief(a.goal[2])
                self.pace_anchor=(t,a.pos[2],min(1.,moved/max(.02,t-w['at'])/
                                                   abs(self.path.evaluate(self.elapsed)[1][2])))
                self.elbow_wait=None
                self.credit_position=a.pos[2]
                self.pace_delay=0.
                self.deadline+=w['paused']-w['window']
                self.limit+=w['paused']-w['window']
                self.lag_since=None
                paused=self.recovery.held
                if paused and paused[0] and paused[1]==tuple(w['goals']) and a.pos[2]<=paused[2]+1:
                    # A wrist review on this SAME held packet may have begun
                    # after the measured elbow catch-up. Preserve both facts.
                    self.cleared_elbow_packet=paused[1]
                self.recovery.ramp=t
                if self.arrival_speeds:self.arrival_speeds=ArrivalSpeeds(a.goal,t)
            return
        shoulder_first=(self.shoulder_start and not self.shoulder_start.resolved and
                        self.c.phase=='rise' and self.elapsed<self.path.duration)
        if self.assisted_support is not None and (self.extended_rise() or shoulder_first):
            _,velocity=self.path.evaluate(self.elapsed)
            waiting=self.support_wait is not None
            ceiling=self.support_ceiling(t,velocity,ceiling)
            if waiting or self.support_wait is not None:return
            if ceiling<1.:self.recovery.cruise_duration=None
        if self.pace_anchor is not None and self.extended_rise():
            at,position,ratio=self.pace_anchor
            velocity=abs(self.path.evaluate(self.elapsed)[1][2])
            if t-at>=.20:
                measured=max(0.,position-a.pos[2])/(t-at)
                ratio=.65*ratio+.35*min(1.,measured/velocity)
                self.pace_anchor=(t,a.pos[2],ratio)
            lag=a.pos[2]-a.goal[2]
            # At low headroom, align path speed to measured encoder speed.
            # Leave a slow positive feed for the next breakaway threshold.
            if self.assisted_support is not None:
                # Follow measured encoder speed while retaining a small
                # positive approach rate for breakaway. As the gap grows,
                # reduce the feed before reaching the fixed-target boundary.
                cap=min(1.,max(.18,ratio+.08+clamp((47-lag)*.08,-.50,.42)))
            else:
                cap=min(1.,max(.23,ratio+.10)+max(0,48-lag)*.06)
            if cap<1.:self.recovery.cruise_duration=None
            ceiling=min(ceiling,cap)
            before=self.elapsed
            super().advance(t,dt,ceiling)
            # Credit only measured path slowing paid for by net forward
            # encoder travel. Rechecks and fixed-target waits have own clocks.
            self.pace_delay=min(.25,self.pace_delay+max(0.,dt-(self.elapsed-before)))
            if a.pos[2]<=self.credit_position-2:
                self.deadline+=self.pace_delay
                self.limit+=self.pace_delay
                self.pace_delay=0.
                self.credit_position=a.pos[2]
        else:
            super().advance(t,dt,ceiling)

    def accepts_extra_start(self,a):
        return getattr(a,'witness_verified',False) and self.original.sample(self.offset)==a.goal

    def lift(self,t):
        self.phase('rise',t)
        self.path=self.original
        self.elapsed=self.offset
        self.scale=0.
        budget=1.6*(self.path.duration-self.elapsed)+2.2
        self.deadline=t+budget
        self.limit+=budget
        self.arrival_speeds=ArrivalSpeeds(self.a.goal,t)
        # The assisted elbow already caught up while its target was held.
        # Carry that measured displacement through this first zero-speed ramp.
        # Later wrist reviews take new anchors from their actual trigger frames.
        self.recovery.pause(True,self.a.goal,self.offload_origin or self.a.pos)


def stationary_row(arm,seq,phase,reason=''):
    scan=getattr(arm,'last_sensor_scan',None)
    if not scan or tuple(scan[1])!=(1,2,3,4,5):return None
    words=list(scan[1].values())
    return dict(seq=seq,phase=phase,reason=reason,
                goals=[int.from_bytes(d[2:4],'little') for d in words],
                ticks=[int.from_bytes(d[16:18],'little') for d in words],
                load=[int.from_bytes(d[20:22],'little')&1023 for d in words],
                torque_on=[d[0] for d in words],actual_caps=[int.from_bytes(d[8:10],'little') for d in words])


def fault_at_rise(fd,arm,check,publish,seq,history,reached,io,phase,exc):
    reason=str(exc)
    scan=getattr(arm,'last_sensor_scan',None)
    actual=stationary_row(arm,seq,'fault_hold',reason)
    try:
        frame=sample(fd)
    except Exception:
        frame=None
    report=dict(frame or dict(goals=arm.goal[:],ticks=arm.pos[:],torque_on=[],feedback_valid=False))
    report.update(source_seq=seq,look_reached=reached,last_anomaly=arm.last_anomaly,motion_io=io)
    if scan:
        def raw(record):
            return dict(at=record[0],register=40,complete=tuple(record[1])==(1,2,3,4,5),
                        payloads={i:d.hex() for i,d in record[1].items()})
        report['trigger_scan']=raw(scan)
        prior=getattr(arm,'last_complete_sensor_scan',None)
        if not report['trigger_scan']['complete'] and prior:report['last_complete_scan']=raw(prior)
    publish(report,'fault_hold',reason)
    if reason!='elbow did not catch up' or phase!='rise' or not actual or not frame:return
    # Use the entire stationary suffix, never a later convenient subrange.
    # A measured withdrawal is allowed only at an archived geometry and after
    # a fresh matching full frame, with the same evidence as the usual owner.
    try:
        check()
        original=measured_stall(arm,actual,frame,history+[actual])
    except RuntimeError as gate:
        publish(dict(report,relief_status='not_applicable',relief_detail=str(gate)),'relief_result',reason)
        return
    before=arm.goal[2]
    def sent(target):
        arm.goal[2]=target
        arm.expected[3]=pack(target)+pack(0)+pack(16)
        arm.steps+=1
    try:
        relieve(fd,frame,original,check,publish,sent=sent)
        check()
        latest=sample(fd)
        guard(latest['raw_goals']==arm.goal and latest['torque_on']==[1]*5 and arm.goal[2]==original,
              'unconfirmed relief target')
        publish(dict(latest,relief_status='verified',relief_confirmed_ticks=original-before),
                'relief_result',reason)
    except Exception as err:
        try:latest=sample(fd)
        except Exception:latest=dict(goals=arm.goal[:],torque_on=[],feedback_valid=False)
        publish(dict(latest,relief_status='interrupted',relief_detail=str(err)),'relief_result',reason)

def resume_rise(fd,check,publish,h,source):
    check()
    verify_rise_hold(h,source)
    path,offset=locate_curve(source)
    arm=ReviewedRiseArm(fd,h,check)
    arm.retain_sensor_scan=True
    health(arm)
    live=dict(h,ticks=arm.pos,goals=arm.goal,feedback=arm.feedback,load=arm.current_load,
              volts=arm.volts,temps=arm.temp,torque_on=arm.torque[:5],actual_caps=arm.active_caps)
    verify_rise_hold(live,source)
    return run_rise_path(fd,check,publish,source,arm,path,offset,
                         recovered_stall=source.get('stop_reason')=='stalled raising')


def run_rise_path(fd,check,publish,source,arm,path,offset,*,recovered_stall=False,assisted=False,
                  offload_origin=None,unload_reference=None,shoulder_receipt=None):
    """Run one verified path on the current bus and retain ownership through desk arrival."""
    claim=dict(seq=source['seq'],session='held-rise')
    def current():
        check()
        return claim
    program=source.get('show_after_rise')
    if program is not None:
        guard(isinstance(program,dict) and program.get('style')=='greet'
              and type(program.get('seconds')) is int and 12<=program['seconds']<=60,
              'invalid resumed lamp scene')
    style=program['style'] if program else 'lift-return'
    seconds=program['seconds'] if program else 12
    session=WitnessSession(arm,claim,lambda c,t:RiseContinuation(c,t,path,offset,recovered_stall,assisted,
                                      offload_origin,unload_reference,style=style,seconds=seconds,
                                      shoulder_receipt=shoulder_receipt))
    def vision():
        if not program or session.c.phase not in ('look','scan','notice'):
            return {}
        target=load('target.json')
        guard(0<=session.clock()-target.get('stamp',-1)<.45,'camera timeout')
        return target
    if source.get('assist_startup_wrist_used'):
        proof=source['assist_startup_relief']
        goal,position=proof['goal'],proof['position']
        guard(assisted and elbow_relief_confirmed(proof['before_position']-position,position-goal,
              proof['before_load']-proof['load'],proof['load']) and arm.goal[2]<=goal
              and arm.pos[2]<=position+1 and 0<=arm.pos[2]-arm.goal[2]<52 and arm.current_load[2]<416,
              'unconfirmed startup wrist receipt')
        session.show.unloaded_goal=goal
        session.show.witnessed_elbow=True
        session.show.startup_wrist_used=True
    if source.get('assist_progress_state'):
        guard(source.get('assist_direct_path') and assisted,'mechanical observer has no verified path')
        session.show.restore_progress(source['assist_progress_state'],session.clock())
    reached=False
    stationary=[]
    while not session.finished:
        then=time.monotonic()
        prior_phase=session.c.phase
        try:
            session.tick(current,vision)
        except Exception as exc:
            fault_at_rise(fd,arm,check,publish,source['seq'],stationary,reached,
                          session.motion_io,prior_phase,exc)
            raise
        phase=session.c.phase
        if phase=='rise':
            receipt=stationary_row(arm,source['seq'],'recheck' if session.show.confirm else phase)
            if receipt is None:stationary.clear()
            else:
                if stationary and receipt['ticks'][2]!=stationary[-1]['ticks'][2]:stationary.clear()
                stationary.append(receipt)
        else:stationary.clear()
        if phase=='look_hold' or (phase=='waking' and not reached):
            guard(diff(arm.pos,LOOK)<=22,'look arrival drift')
            reached=True
        row=session.report(time.monotonic())
        row.update(look_reached=reached,source_seq=source['seq'],torque_on=arm.torque[:5],
                   elbow_waits=session.show.elbow_waits,
                   elbow_wait=(session.show.elbow_wait or {}).get('reason'),
                   elbow_breakaway=dict(session.show.breakaway) if session.show.breakaway else None,
                   startup_wrist_used=session.show.startup_wrist_used,
                   support_wait=dict(session.show.support_wait) if session.show.support_wait else None,
                   motion_io=session.motion_io)
        row['assisted_curve_time' if assisted else 'original_curve_time']=session.show.elapsed if phase=='rise' else None
        publish(row,'recheck' if session.show.confirm else phase)
        if not session.finished:time.sleep(max(.001,then+.020-time.monotonic()))
    check()
    health(arm)
    guard(reached and session.c.phase=='read' and arm.goal==READ and diff(arm.pos,DESK)<=22,
          'desktop arrival unverified')
    final=sample(fd)
    guard(final['torque_on']==[1]*5 and final['raw_goals']==READ and diff(final['ticks'],DESK)<=22
          and all(r[0]==g and not r[1] and not any(r[4:]) for r,g in zip(final['feedback'],READ)),
          'desktop final registers')
    report=session.report(time.monotonic())
    if program:
        guard(report.get('show_outcome') in ('no_person','lost_person','followed'),'missing search outcome')
    publish(dict(report,**final,look_reached=True,source_seq=source['seq']),'read')
    return arm
