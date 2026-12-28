"""Measured shoulder-led exit, one finite attempt. Other joints keep their goals."""
import time,signal,json,sys,os
from lamp_arm import Arm,guard,load,store,BASE,pack
from servo import bus
from powerwatch4 import sample,identify,independent,IDS
from trajectory4 import ramp

START=[2050,1064,3116,2768,2626]
CAP=[240,300,300,300,300]
END=[2050,1110,3080,2768,2626]

LAST=[2050,1110,3111,2768,2626]
MID=[2050,1078,3116,2768,2626]
def same_start(p,L,q):
    if q==LAST:return 1098<=p[1]<=1105 and 3119<=p[2]<=3124 and L[1]<=110 and L[2]<=115
    if q==MID:return 1069<=p[1]<=1079 and 3128<=p[2]<=3133 and L[1]<90 and L[2]<=150
    return q==START and 3134<=p[2]<=3139 and 1056<=p[1]<=1065 and L[1]<90 and L[2]<=200
def check(h,q,initial=False):
    p=h['ticks']
    guard(h['locked']==h['torque_on']==[1]*5 and h['actual_caps']==CAP and
          h['raw_goals']==q==h['goals'],'holding state changed')
    guard(0<min(h['temps'])<=max(h['temps'])<38 and max(h['volts'])<=5.9,'temperature/voltage')
    guard(all(abs(p[k]-q[k])<=4 for k in (0,3,4)) and 1055<=p[1]<=q[1]+5 and q[1]-p[1]<=20
          and q[2]-3<=p[2]<=min(3139,q[2]+28),'unexpected travel')
    guard(all(x<=y for x,y in zip(h['load'],[115,180,240,170,110])),'relief load')
    for k,r in enumerate(h['feedback']):
        guard(not r[4] and abs(r[0]-q[k])<=(3 if k in (1,2) else 0),'servo reference/status')
        if initial:guard(r[0]==q[k] and not r[1] and not r[5],'already moving')
    if initial:guard(same_start(p,h['load'],q),'changed start')
def authorize(h,now,seq):
    if h['controller']=='climb4':
        pose=MID if h['moves']==14 else LAST
        guard(h['seq']==seq and h['active'] and h['feedback_valid'] and 0<=now-h['at']<1. and
              h['phase']=='fault_hold' and h['moves'] in (14,37) and h['reason']=='voltage','not a voltage-only interruption')
        check(h,pose,True)
        guard(min(h['volts'])>=5,'start voltage')
        log=BASE/'offline/v4/records'/('climb-'+str(int(seq))+'.jsonl')
        last=json.loads(log.read_text().splitlines()[-1])
        guard(last['seq']==seq and last['raw_goals']==pose and last['phase']=='lift_clear' and
              last['torque_on']==[1]*5 and last['actual_caps']==CAP and min(last['volts'][:4])>=5 and last['volts'][4]==(4.3 if pose==MID else 4.2)
              and len(last['rereads']['5'])==3 and all(5<=v<=5.9 and 0<t<38 and not e and not m
              for v,t,e,m in last['rereads']['5']),'unverified last sample')
        return pose[:]
    guard(h['controller']=='assist4' and h['seq']==seq and h['active'] and h['feedback_valid'] and
          h['phase']=='fault_hold' and h['moves']==29 and h['reason']=='shoulder measured; inspect elbow' and 0<=now-h['at']<1.,'stale start')
    check(h,START,True)
    guard(min(h['volts'])>=5,'start voltage')
    return START[:]
class Link:
    def __init__(self,t,p,origin=START):
        guard(origin in (START,MID,LAST),'unknown start')
        self.origin=origin[1]
        self.start=self.last=self.next=self.tm2=self.tm3=t
        self.shoulder=p[1]
        self.best=p[2]
        self.q=origin[:]
        self.done=0
        self.open=t if origin==LAST else None
        self.elbow_start=origin[2]
        self.prev=p[2]
    def tick(self,t,h):
        guard(0<=t-self.last<.16 and t-self.start<11,'clock gap')
        self.last=t
        p=h['ticks']
        q=self.q
        check(h,q)
        guard(min(h['volts'])>=4.9,'voltage')
        self.best=min(self.best,p[2])
        guard(p[2]<=self.best+2 and p[1]>=self.shoulder-3,'opposing motion')
        if p[1]>self.shoulder:self.shoulder=p[1];self.tm2=t
        if q[1]-p[1]<11:self.tm2=t
        guard(t-self.tm2<.82,'shoulder not following')
        if self.open is None:
            if q[1]<1110:
                dest=self.origin+round((1110-self.origin)*ramp((t-self.start)/(4.3 if self.origin==1064 else 3.2)))
                if dest>q[1] and h['feedback'][1][0]==q[1] and q[1]-p[1]<19:
                    q[1]+=1
                    return 2,q[1]
            elif p[1]>=1096 and p[2]<=3132 and h['load'][2]<=144 and h['feedback'][1][0]==1110:
                self.open=self.tm3=t
                self.prev=p[2]
            guard(t-self.start<5.22,'elbow not unloaded')
            return
        guard(p[1]>=1095,'support drift')
        if p[2]<self.prev or p[2]-q[2]<=13:self.tm3=t
        self.prev=min(self.prev,p[2])
        if q[2]==3080:
            ready=(3077<=p[2]<=3108 and abs(p[1]-q[1])<=12 and max(h['load'])<235 and min(h['volts'])>=5 and
                   all(r[0]==v and not r[5] for r,v in zip(h['feedback'],q)))
            self.done=self.done+1 if ready else 0
            return
        guard(t-self.tm3<.93,'elbow not following')
        dest=self.elbow_start-round((self.elbow_start-3080)*ramp((t-self.open)/4.1))
        if dest<q[2] and t>=self.next and h['feedback'][2][0]==q[2] and 0<=p[2]-q[2]<28 and h['load'][2]<228:
            self.next=t+.055
            q[2]-=1
            return 3,q[2]
class Relief:
    ids=IDS
    def __init__(self,fd,publish,cancel,origin):
        self.fd=fd
        self.publish=publish
        self.cancel=cancel
        self.target=origin[:]
    def do(self,*,handoff_to_shoulder=False):
        stop_at=None
        if handoff_to_shoulder:
            from unweight4 import START as second_assist
            guard(self.target==START,'unverified continuous climb start')
            stop_at=second_assist
        self.cancel()
        identify(self.fd)
        begin=prev=time.monotonic()
        n=quiet=0
        while True:
            now=time.monotonic()
            self.cancel()
            guard(now-begin<190,'unstable before start')
            h=sample(self.fd)
            check(h,self.target)
            guard(same_start(h['ticks'],h['load'],self.target),'changed start')
            quiet=quiet+1 if all(r[0]==v and not r[1] and not r[5] for r,v in zip(h['feedback'],self.target)) else 0
            if now-prev>.24:n=0
            prev=now
            lows=[i for i in IDS if h['volts'][i-1]<5.]
            if lows:
                quiet=0
                if min(h['volts'])<4.9:n=0
                h['rereads']={i:independent(self.fd,i) for i in lows if i in (4,5)}
                self.publish(h,'recheck')
                guard(len(lows)==1 and lows[0] in (4,5) and all(5<=v<=5.9 and 0<t<38 and not e and not m
                    for v,t,e,m in h['rereads'][lows[0]]),'unstable voltage')
            else:
                if not n:since=now
                n+=1
                h.update(clean=n,clean_seconds=round(now-since,2))
                self.publish(h,'recheck')
                if n>=500 and now-since>=60 and quiet>=50:
                    check(h,self.target,True)
                    break
            time.sleep(max(.005,now+.12-time.monotonic()))
        link=Link(time.monotonic(),h['ticks'],self.target)
        while link.done<30:
            now=time.monotonic()
            self.cancel()
            h=sample(self.fd)
            if min(h['volts'])<4.9:
                h['rereads']={i:independent(self.fd,i) for i in (4,5) if h['volts'][i-1]<4.9}
            self.publish(h,'lift_clear')
            cmd=link.tick(now,h)
            if self.target==stop_at:
                # Link.tick has checked opposing motion, feedback, load,
                # voltage and timing. Leave its proposed next write unsent.
                return 'measured climb handover'
            if cmd:
                self.cancel()
                i,dest=cmd
                guard(i==2 and self.target[1]<1110 and self.target[2]==3116 and dest==self.target[1]+1
                   or i==3 and self.target[1]==1110 and self.target[2]>3080 and dest==self.target[2]-1 and h['ticks'][1]>=1095,'direction')
                Arm.put(self,i,41,bytes([2])+pack(dest)+pack(0)+pack(24 if i==2 else 18))
                self.target[i-1]=dest
            time.sleep(max(.002,now+.022-time.monotonic()))
        guard(self.target==END,'alignment')
        return 'lift clearance measured'
def main(token):
    req=load('scene-request.json')
    guard(req['cmd']=='climb4' and req['session']==token and 0<=time.monotonic()-req['stamp']<4,'expired')
    origin=authorize(load('scene-state.json'),time.time(),req['prior'])
    done=False
    def halt(*_):
        nonlocal done
        done=True
    signal.signal(signal.SIGINT,halt)
    signal.signal(signal.SIGTERM,halt)
    def cancel():
        guard(not done and load('scene-request.json')==req and load('options.json')['mode']=='auto','cancelled')
    path=BASE/'offline/v4/records'/('climb-'+str(req['seq'])+'.jsonl')
    with bus() as fd,path.open('x') as out:
        saved=-1
        steps=0
        previous=None
        def publish(h,phase,reason=''):
            nonlocal saved,steps,previous
            meta=dict(active=True,five_only=True,controller='climb4',ids=list(IDS),pid=os.getpid(),
                mode='pause',phase=phase,moves=0,light='sensor',tracking=False,following=False,
                session=token,seq=req['seq'],reason=reason,feedback_valid=True)
            if h['goals']!=previous:
                steps+=int(previous is not None)
                previous=h['goals'][:]
            meta['moves']=steps
            h=dict(h,**meta)
            if phase!='fault_hold':print(json.dumps({k:v for k,v in h.items() if k!='session'},separators=(',',':')),file=out)
            if time.monotonic()-saved>.11:
                store('scene-state.json',h)
                saved=time.monotonic()
                out.flush()
        try:
            cancel()
            reason=Relief(fd,publish,cancel,origin).do()
            out.flush()
        except Exception as exc:
            import traceback
            traceback.print_exc()
            reason=str(exc)
            out.flush()
        while not done:
            try:publish(sample(fd),'fault_hold',reason)
            except Exception:pass
            time.sleep(.14)
if __name__=='__main__':main(sys.argv[1])
