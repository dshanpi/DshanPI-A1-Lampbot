"""Measured shoulder relief, one finite attempt. Other joints keep their goals."""
import time,signal,json,sys,os
from lamp_arm import Arm,guard,load,store,BASE,pack
from servo import bus
from powerwatch4 import sample,identify,independent,IDS
from trajectory4 import ramp

START=[2050,1110,3086,2768,2626]
CAP=[240,300,300,300,300]
def check(h,target,initial=False):
    q=START[:]
    q[1]=target
    p=h['ticks']
    guard(h['locked']==h['torque_on']==[1]*5 and h['actual_caps']==CAP and
          h['raw_goals']==q==h['goals'],'holding state changed')
    guard(0<min(h['temps'])<=max(h['temps'])<38 and max(h['volts'])<=5.9,'temperature/voltage')
    guard(all(abs(p[k]-q[k])<=4 for k in (0,3,4)) and 1104<=p[1]<=target+4 and target-p[1]<=20
          and 3083<=p[2]<=3114,'unexpected travel')
    guard(all(x<=y for x,y in zip(h['load'],[120,180,250,170,110])),'relief load')
    for k,r in enumerate(h['feedback']):
        guard(not r[4] and abs(r[0]-q[k])<=(2 if k==1 else 0),'servo reference/status')
        if initial:guard(r[0]==q[k] and not r[1] and not r[5],'already moving')
    if initial:guard(3108<=p[2]<=3114 and abs(p[1]-1107)<=3 and h['load'][1]<=64,'changed start')
def authorize(h,now,seq):
    guard(h['controller']=='climb4' and h['reason']=='elbow not following' and h['moves']==25 and h['seq']==seq and h['active'] and h['feedback_valid'] and
          h['phase']=='fault_hold' and 0<=now-h['at']<1.,'stale start')
    check(h,1110,True)
    guard(min(h['volts'])>=5,'start voltage')
class Relief:
    ids=IDS
    def __init__(self,fd,publish,cancel):
        self.fd=fd
        self.publish=publish
        self.cancel=cancel
        self.target=1110
    def do(self):
        self.cancel()
        identify(self.fd)
        begin=prev=time.monotonic()
        n=quiet=0
        dip=-100.
        while True:
            now=time.monotonic()
            self.cancel()
            guard(now-begin<190,'unstable before start')
            h=sample(self.fd)
            check(h,1110)
            guard(3108<=h['ticks'][2]<=3114 and abs(h['ticks'][1]-1107)<=3 and h['load'][1]<=64,'changed start')
            quiet=quiet+1 if all(r[0]==v and not r[1] and not r[5] for r,v in zip(h['feedback'],START)) else 0
            if now-prev>.24:n=0
            prev=now
            lows=[i for i in IDS if h['volts'][i-1]<5.]
            if lows:
                if min(h['volts'])<4.7 or now-dip<20:n=0
                quiet=0
                dip=now
                h['rereads']={i:independent(self.fd,i) for i in lows if i in (4,5)}
                self.publish(h,'recheck')
                guard(len(lows)==1 and lows[0] in (4,5) and all(5<=v<=5.9 and 0<t<38 and not e and not m
                    for v,t,e,m in h['rereads'][lows[0]]),'unstable voltage')
            else:
                if not n:since=now
                n+=1
                h.update(clean=n,clean_seconds=round(now-since,2))
                self.publish(h,'recheck')
                if n>=500 and now-since>=60 and quiet>=90:
                    check(h,1110,True)
                    break
            time.sleep(max(.005,now+.12-time.monotonic()))
        start=last=progress=time.monotonic()
        shoulder=h['ticks'][1]
        best=h['ticks'][2]
        while True:
            now=time.monotonic()
            self.cancel()
            guard(now-last<.15 and now-start<6,'clock gap')
            last=now
            h=sample(self.fd)
            check(h,self.target)
            p=h['ticks']
            if min(h['volts'])<4.9:
                h['rereads']={i:independent(self.fd,i) for i in (4,5) if h['volts'][i-1]<4.9}
                self.publish(h,'shoulder')
                raise RuntimeError('interrupted for voltage recheck')
            self.publish(h,'shoulder')
            best=min(best,p[2])
            guard(p[2]<=best+2 and p[1]>=shoulder-2,'opposing motion')
            if p[1]>shoulder:shoulder=p[1];progress=now
            if self.target-p[1]<10:progress=now
            guard(now-progress<.85,'shoulder not following')
            dest=1110+round(30*ramp((now-start)/3.55))
            if self.target>=1132 and p[2]>3112:raise RuntimeError('no unloading')
            if self.target<dest and h['feedback'][1][0]==self.target:
                self.cancel()
                guard(self.target<1140 and self.target-p[1]<20,'shoulder clearance')
                Arm.put(self,2,41,bytes([2])+pack(self.target+1)+pack(0)+pack(16))
                self.target+=1
            if now-start>=4.5 and self.target==1140:
                guard(p[1]>=1128 and h['feedback'][1][0]==1140,'shoulder tracking')
                guard(p[2]<=3108 and h['load'][2]<=188,'elbow still loaded')
                return 'second shoulder measured'
            time.sleep(max(.002,now+.023-time.monotonic()))

def main(token):
    req=load('scene-request.json')
    guard(req['cmd']=='unweight4' and req['session']==token and 0<=time.monotonic()-req['stamp']<4,'expired')
    authorize(load('scene-state.json'),time.time(),req['prior'])
    done=False
    def halt(*_):
        nonlocal done
        done=True
    signal.signal(signal.SIGINT,halt)
    signal.signal(signal.SIGTERM,halt)
    def cancel():
        guard(not done and load('scene-request.json')==req and load('options.json')['mode']=='auto','cancelled')
    path=BASE/'offline/v4/records'/('unweight-'+str(req['seq'])+'.jsonl')
    with bus() as fd,path.open('x') as out:
        saved=-1
        steps=0
        previous=None
        def publish(h,phase,reason=''):
            nonlocal saved,steps,previous
            meta=dict(active=True,five_only=True,controller='unweight4',ids=list(IDS),pid=os.getpid(),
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
            reason=Relief(fd,publish,cancel).do()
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
