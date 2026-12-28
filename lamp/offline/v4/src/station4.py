"""Run within an established single-owner loop, never acquire an occupied port."""
from bridge4 import Session
from scene4 import fold_entry,health,DESK,READ,FOLD,FOLDED,diff
from lamp_arm import guard,SupplySample
from link4 import STYLES
from powerwatch4 import independent

class Station:
    """Command acceptance and camera gating around a five-axis feedback owner."""
    def __init__(self,c,session,current,options,vision,clock):
        guard(c.phase=='read' and c.mode=='read' and not c.reason and not c.queue
              and c.routine is None and c.a.five_only and session,'cannot adopt this state')
        health(c.a)
        self.c=c
        self.session=session
        self.current=current
        self.options=options
        self.vision=vision
        self.clock=clock
        self.last_seq=current()['seq']
        self.run=None
        self.last=None
        self.clean=0
        self.idle_dip={4:-100.,5:-100.}
        self.review_until=-1.
        self.start_refused=''
        self.relief={}
        self.tripped=False
        self.ready=False
    def status(self):
        t=self.clock()
        if self.run:return self.run.report(t)
        h=self.c.report(t)
        h.update(nods=getattr(self.c,'confirmed_nods',0),planned_nods=getattr(self.c,'planned_nods',0),
                 show_outcome=getattr(self.c,'show_outcome',None))
        h.update(self.relief)
        if self.start_refused:h['start_refused']=self.start_refused
        h.update(seconds_left=0,cold_fold=bool(getattr(self.c.a,'inward_complete',False) and fold_entry(self.c.a)),idle_frames=self.clean,controller='V4',session=self.session,seq=self.last_seq,torque_on=self.c.a.torque[:5],
                 stock_verified=getattr(self.c.a,"stock_verified",False),ready4=self.ready and not self.tripped,five_only=True)
        return h
    def trip(self,message):
        if self.run:self.run.show.stop(message)
        self.c.mode='pause'
        self.c.phase='fault_hold'
        self.c.reason=str(message)
        self.ready=False
        self.tripped=True
        self.run=None
        self.c.routine=None
    def idle(self):
        a=self.c.a
        now=self.clock()
        prior={}
        try:a.check()
        except SupplySample:
            x=a.last_anomaly
            guard(x and x['id'] in (4,5) and 4.1<=x['volts']<4.7,'idle voltage')
            prior[x['id']]=[r[1:] for r in x['samples']]
        low=sorted(set(prior)|{i for i,v in enumerate(a.volts,1) if v<5})
        if low:
            self.ready=False
            guard(set(low)<={4,5},'non-wrist voltage')
            # Obtain all confirmations before applying the per-axis recurrence
            # rule. Distinct IDs still restart the quiet period for the group.
            replies={i:prior[i] if i in prior else independent(a.fd,i) for i in low}
            print('idle voltage',round(now,3),a.volts,replies,flush=True)
            for i in low:
                guard(len(replies[i])==3 and all(5<=v<=5.9 and 0<h<38 and not e and not m
                      for v,h,e,m in replies[i]),'confirmed low or active wrist')
                guard(now-self.idle_dip[i]>2.,'repeated wrist voltage')
            if prior or min(a.volts)<4.9 or now-max(self.idle_dip.values())<20.:
                self.last=None
                self.clean=0
            self.review_until=now+12.
            self.idle_dip.update(dict.fromkeys(low,now))
            return
        health(a)
        pose=(diff(a.pos,DESK)<=22 and diff(a.goal,READ)<=18 or
              fold_entry(a))
        guard(pose,'unverified pose')
        stable=(min(a.volts)>=5. and all(r[0]==g and not r[5] for r,g in zip(a.feedback,a.goal)))
        if not stable or self.last is None or not 0<now-self.last<.25:self.clean=0
        if not self.clean:self.begin=now
        self.last=now
        if stable:self.clean+=1
        self.ready=now>=self.review_until and self.clean>=500 and now-self.begin>=60
        if self.ready:self.review_until=-1.

    def cycle(self):
        if self.tripped:return
        try:self.advance()
        except Exception as exc:
            self.trip(exc)
            raise
    def advance(self):
        if self.run:
            def current():
                cmd=self.current()
                cfg=self.options()
                guard(cfg['mode']=='auto' and cfg['intent']=='show4' and cfg.get('show4_token')==cmd['seq'],'stopped')
                return cmd
            def frame():
                if self.run.command['style']=='lift-return':return {}
                d=self.vision()
                if self.c.phase in ('look','scan','notice'):
                    guard(0<=self.clock()-d.get('stamp',-1)<.45,'camera timeout')
                return d
            self.run.tick(current,frame)
            if self.run.finished:
                self.run=None
                self.c.routine=None
                self.clean=0
                self.last=None
                self.ready=False
            return
        self.idle()
        q=self.current()
        if q['seq']==self.last_seq:return
        before=self.last_seq
        self.last_seq=q['seq']
        self.start_refused=''
        if q.get('cmd') in ('dark','stop'):return
        cfg=self.options()
        guard(q['seq']>before and q['session']==self.session and 0<=self.clock()-q['stamp']<1.
              and q['cmd']=='show4' and q['style'] in STYLES and type(q['fold_first'])==bool
              and type(q['seconds'])==int and 12<=q['seconds']<=60 and cfg['mode']=='auto' and cfg['intent']=='show4'
              and cfg.get('show4_token')==q['seq'],'invalid or stale command')
        if q['style']!='lift-return':
            guard(0<=self.clock()-self.vision()['stamp']<.35,'no fresh camera')
        guard(self.current()==q,'request changed')
        if not self.ready and self.review_until>=0:
            # The last published ready sample can precede a cleared wrist dip.
            # Consume this request once, and finish the ordinary quiet dwell.
            self.start_refused='腕部电压已复读，正在观察稳定性。本次演示未启动。'
            return
        guard(self.ready,'invalid or stale command')
        self.run=Session(self.c,q,clock=self.clock)
        self.ready=False
