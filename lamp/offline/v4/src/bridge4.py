"""Owner-side adapter. No daemon, autostart, power or torque writes.
Call from a five-axis owner with the electrical and mechanical clearance
already established. A fault or cancellation invalidates the entire session.
"""
import time,math
from copy import copy
from powerwatch4 import sample
from scene4 import Show,health,wrist_reviewable
from lamp_arm import guard,SupplySample,WRIST5_LOW_ALARM_RAW
from servo import read,word

def sync_words(expected):
    """IDs, target ticks and speed words from the driver's pending SYNC_WRITE."""
    return [[i,word(raw[:2]),word(raw[4:6])] for i,raw in expected.items()]

class Session:
    def __init__(self,c,cmd,*,clock=time.monotonic,sensor=read):
        a=c.a
        now=clock()
        guard(getattr(a,'five_only',False) and tuple(a.ids)==(1,2,3,4,5)
              and c.mode in ('read','pause') and c.phase in ('read','pause')
              and not c.reason and not c.queue and c.routine is None,'unavailable owner')
        guard(cmd['cmd']=='show4' and 0<=now-cmd['stamp']<1 and cmd['seq']>0 and cmd['session'],'stale intent')
        guard(a.runtime_caps==dict.fromkeys(range(1,6),1000 if getattr(a,'stock_verified',False) else 900) and a.coordinated,'unsupported configuration')
        self.command=dict(cmd)
        self.c=c
        self.clock=clock
        self.sensor=sensor
        self.finished=False
        self.motion_io={}
        self.show=Show(c,now,cmd['style'],cmd['seconds'],cmd['fold_first'])
        c.routine=self.show

    def report(self,t):
        c=self.c
        h=c.report(t)
        h.update(nods=c.confirmed_nods,planned_nods=c.planned_nods,show_outcome=c.show_outcome)
        h.update(seq=self.command['seq'],session=self.command['session'],five_only=True,
                 torque_on=c.a.torque[:5],style=self.show.style,controller='V4',gesture_at=c.greet_at)
        h['stock_verified']=bool(getattr(c.a,'stock_verified',False))
        if 'held_supply_review' in self.motion_io:h['held_supply_review']=self.motion_io['held_supply_review']
        if 'pitch_temperature' in self.motion_io:h['pitch_temperature']=self.motion_io['pitch_temperature']
        h['seconds_left']=max(0,math.ceil(self.show.timeout-t)) if c.phase=='notice' else 0
        h['waiting_person']=c.phase=='notice' and self.show.waiting_person
        h['pan_resumes']=self.show.pan_resumes
        if self.show.confirm:
            h.update(phase='recheck',light='dim',tracking=False,following=False)
        elif c.phase in ('fold','rise','to_look'):
            h['light']='dim'
        elif c.phase=='gesture':
            h['light']='greet'
        return h

    def scan_held_axes(self,held,check,scans):
        """Independent read-only evidence during the gap between two short reads."""
        a=self.c.a
        check()
        h=sample(a.fd)
        h['sampled_at']=self.clock()
        scans.append(h)
        check()
        guard(h['raw_goals']==held==a.goal and h['locked']==[1]*5 and
              h['torque_on']==[1]*5 and all(0<=r[5]<=1 for r in h['feedback']),
              'changed joint during held scan')
        # Run the same motion, calibration, load, alarm and supply checks as
        # the following controller tick without modifying the in-flight scan.
        shadow=copy(a)
        shadow.torque,shadow.active_caps=h['torque_on'],h['actual_caps']
        shadow.feedback,shadow.pos=h['feedback'],h['ticks']
        shadow.temp,shadow.volts=h['temps'],h['volts']
        shadow.current_load=h['load']
        shadow.expected={}
        health(shadow)
        return h

    def wrist_review(self,i,raw,t,reader,check,*,trigger_scan=None):
        a=self.c.a
        temp_limit=getattr(a,'desk_temp_limit',38)
        if raw is None:
            # Adapter fallback: the driver exposed decoded feedback only.
            k=i-1
            volts,temp=a.volts[k],a.temp[k]
            feedback=getattr(a,'feedback',None)
            state=feedback[k][4] if feedback else None
        else:
            volts,temp,state=raw[22]/10,raw[23],raw[25]
        x=dict(at=time.time(),id=i,volts=volts,temp=temp,state=state,samples=[],short_frames=[])
        deep_pitch=i==4 and raw is not None and volts==4.6
        if deep_pitch:x['interleaved_pitch']=True
        a.last_anomaly=x
        if raw is not None:x['trigger_payload']=list(raw)
        elif trigger_scan is not None:
            scan_at,frames=trigger_scan
            d=frames[i]
            guard(len(d)==31 and (d[22]/10,d[23],d[25])==(volts,temp,state),'trigger frame mismatch')
            x.update(trigger_at=scan_at,trigger_payload=list(d))
        guard(wrist_reviewable(i,volts,self.show.confirm) and
              0<temp<temp_limit and not state and a.torque[i-1]==1 and
              all(4.9<=v<=5.9 for k,v in enumerate(a.volts,1) if k!=i),'unconfirmed voltage')
        if raw is None:
            check()
            confirm=reader(a.fd,i,40,31)
            x['full_confirmation']=dict(at=time.time(),payload=list(confirm) if confirm else None)
            check()
            guard(confirm and len(confirm)==31 and confirm[0]==1 and
                  0<confirm[23]<temp_limit and not confirm[25] and
                  (WRIST5_LOW_ALARM_RAW+1 if i==5 else 50)<=confirm[22]<=59,'voltage repeated')
            raw=confirm
        held=a.goal[:]
        if i==5:
            guard(word(raw[2:4])==held[4] and abs(word(raw[27:29])-held[4])<=12 and
                  raw[26] in (0,1),'unexpected wrist target')
            wrist_error=abs(word(raw[16:18])-held[4])
            responding=bool(raw[26] or wrist_error)
        repeat_roll=(i==5 and self.show.confirm and self.show.review_axes=={5}
                     and held==self.show.review_goals)
        overlap=(self.c.phase=='notice' and (not self.show.confirm or repeat_roll) and
                 getattr(self.show,'overlap_tracking_scans',False))
        for attempt in range(2):
            readings=x['samples']
            for sample_index in range(3):
                check()
                # At an isolated tracking trigger acquire the first independent
                # reply immediately. Space the second and third replies from
                # their predecessors; a repeat keeps the full retry cadence.
                immediate=(not deep_pitch and attempt==0 and sample_index==0 and self.c.phase=='notice'
                           and getattr(self.show,'immediate_tracking_review',False)
                           and not self.show.confirm)
                if overlap and attempt==0 and sample_index and readings[-1][1]>=5.1:
                    due=self.clock()+.025
                    snapshot=self.scan_held_axes(held,check,x.setdefault('held_scans',[]))
                    if i==5:
                        error=abs(snapshot['ticks'][4]-held[4])
                        guard(error<=wrist_error+2,'wrist moved away from held target')
                        wrist_error=min(error,wrist_error)
                    time.sleep(max(0.,due-self.clock()))
                elif not immediate:
                    time.sleep(.025)
                check()
                short=reader(a.fd,i,62,5)
                ms=round((self.clock()-t)*1000)
                x['short_frames'].append(dict(ms=ms,payload=list(short) if short is not None else None))
                guard(short is not None and len(short)==5,'missing voltage readback')
                readings.append([ms,short[0]/10,short[1],short[3],short[4]])
                check()
                guard(a.goal==held and 0<short[1]<temp_limit and not short[3] and
                      (i!=5 or short[4]==0 or (short[4]==1 and responding)) and
                      (WRIST5_LOW_ALARM_RAW+1 if i==5 else 50)<=short[0]<=59,'unsafe voltage readback')
            low=sum(v<5.0 for _,v,_,_,_ in readings)
            if not low:return x
            guard(i==5 and attempt==0 and low==1,'voltage repeated')
            x['first_pass'],x['samples']=readings,[]

    def held_supply_review(self,i,now,scan,check):
        """Review a single raw 49 on a non-wrist axis during the existing wrist hold."""
        a,r=self.c.a,self.show
        q=tuple(r.review_goals)
        guard(scan and tuple(scan[1])==(1,2,3,4,5),'missing held voltage trigger frame')
        raw=scan[1][i]
        event=dict(at=scan[0],id=i,volts=a.volts[i-1],goals=list(q),trigger_payload=list(raw),
                   short_frames=[],review_started=r.review_started)
        self.motion_io['held_supply_review']=event
        r.check_voltage_hold(now)
        guard(0<=now-r.last<.38,'clock')
        guard(i not in r.review_axes,'repeated borderline supply during recheck')
        guard(len(raw)==31 and raw[22]==49 and raw[0]==1 and raw[25]==0 and raw[26] in (0,1)
              and word(raw[2:4])==q[i-1] and tuple(a.goal)==q,'invalid held voltage trigger')
        r.safety(now)
        temp_limit=(50 if getattr(a,'elbow_support_only',False) else 47) if i==3 else 38
        for _ in range(3):
            check()
            time.sleep(.025)
            check()
            r.check_voltage_hold(self.clock())
            short=self.sensor(a.fd,i,62,5)
            t=self.clock()
            event['short_frames'].append(dict(ms=round((t-now)*1000),
                                              payload=list(short) if short is not None else None))
            check()
            r.check_voltage_hold(t)
            guard(short is not None and len(short)==5 and 50<=short[0]<=59 and
                  0<short[1]<temp_limit and not short[3] and short[4] in (0,1) and
                  t-now<=.25,'unconfirmed borderline supply')
        r.review_axes.add(i)
        r.confirm=12
        r.last=t
        event['confirmed']=True

    def tick(self,current,target):
        # current is a callback. Recheck the stop signal after serial reads.
        if self.finished:return
        c,a,r=self.c,self.c.a,self.show
        self.motion_io={}
        try:
            def check():
                guard(current()==self.command,'cancelled during read')
            check()
            now=self.clock()
            checked_goals=a.goal[:]
            loaded_review=r.confirm and getattr(a,'elbow_support_reviewed',False)
            if loaded_review:a.retain_sensor_scan=True
            prior_scan=getattr(a,'last_sensor_scan',None)
            pending=sync_words(a.expected) if isinstance(a.expected,dict) else []
            try:
                a.active_wrist_review=lambda i,d,t,reader:self.wrist_review(i,d,t,reader,check)
                # The deeper pitch dip keeps all twelve full-bus checks.
                # Collect two inside the existing three short-read waits.
                a.interleave_pitch_review=(c.phase=='notice' and not r.confirm
                                           and getattr(r,'overlap_tracking_scans',False))
                try:a.check()
                finally:
                    del a.active_wrist_review
                    del a.interleave_pitch_review
            except SupplySample:
                x=a.last_anomaly
                check()
                guard(x and 0<=time.time()-x['at']<=.35,'stale sample')
                if loaded_review:guard(all(v>=5.0 for v in a.volts[:3]),'multiple low supplies during recheck')
                r.recheck(now,x['id'],x['volts'],x['samples'])
                return
            self.motion_io=dict(read_begin=now,read_end=self.clock(),feedback_goals=checked_goals,
                                confirmed=pending)
            guard(current()==self.command,'cancelled during read')
            review=getattr(r,'review_pitch_temperature',None)
            if review and review(self,now,prior_scan,check):
                return
            lows=[i for i,v in enumerate(a.volts,1)
                  if v<4.9 or r.confirm and (i in (4,5) or loaded_review) and v<5.0]
            if lows:
                guard(len(lows)==1,'supply')
                i=lows[0]
                scan=getattr(a,'last_sensor_scan',None)
                if loaded_review and i in (1,2,3) and a.volts[i-1]==4.9:
                    guard(scan is not prior_scan,'stale held voltage frame')
                    self.held_supply_review(i,now,scan,check)
                    return
                guard(i in (4,5),'supply')
                x=self.wrist_review(i,None,now,self.sensor,check,trigger_scan=scan if scan is not prior_scan else None)
                r.recheck(now,i,x['volts'],x['samples'])
                return
            if getattr(a,'reviewed_elbow_scan',False):
                # Keep this feedback-only cycle separate from any SYNC_WRITE.
                # The next control period starts from the last accepted setpoint.
                t=self.clock()
                paused=max(0.,t-r.last)
                if r.path:r.deadline+=paused
                r.limit+=paused
                r.last=t
                r.arrival=None
                r.scale=0.
                # Preserve the existing mechanical catch-up evidence while
                # bringing the path rate back up from zero.
                r.recovery.ramp=t
                r.recovery.cruise_duration=None
                r.recovery.awaiting_write=True
                r.follow.stop_motion()
                return
            frame=target()
            guard(current()==self.command,'cancelled during perception')
            r.tick(self.clock(),frame)
            if isinstance(a.expected,dict) and a.expected:
                self.motion_io.update(write_end=self.clock(),issued=sync_words(a.expected))
            if r.finished:
                health(a)
                self.finished=True
        except Exception as exc:
            r.stop(exc)
            self.finished=True
            raise
