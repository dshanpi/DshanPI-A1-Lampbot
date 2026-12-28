"""Adopt a proven shoulder-led fold exit, then serve V4. Never disable torque."""
import os,signal,time,sys,json
from lamp_arm import Arm,guard,load,store,BASE,pack,within
from powerwatch4 import sample,identify,IDS,independent
from owner4 import serve_held,Held
from servo import bus
from scene4 import health,shoulder_entry
from climb4 import CAP
END=[2050,1140,3086,2768,2626]

def confirm(h,cap):
    p=h['ticks']
    guard(h['locked']==h['torque_on']==[1]*5 and h['actual_caps']==cap and h['goals']==h['raw_goals']==END,'invalid targets')
    guard(within(p) and 3083<=p[2]<=3108 and abs(p[1]-1140)<=12 and
          all(abs(p[k]-END[k])<=4 for k in (0,3,4)),'entry drift')
    guard(all(r[0]==v and not any(r[4:]) and not r[1] for r,v in zip(h['feedback'],END))
        and max(h['load'])<=188 and 0<min(h['temps'])<=max(h['temps'])<38 and
        5<=min(h['volts'])<=max(h['volts'])<=5.9,'entry not quiet')
def authorize(h,now,seq):
    guard(h.get('controller')=='unweight4' and h['seq']==seq and h['active'] and h['feedback_valid']
        and 0<=now-h['at']<1. and h['reason']=='second shoulder measured' and h['moves']==30,'unverified lift')
    confirm(h,CAP)
    path=BASE/'offline/v4/records'/('unweight-'+str(int(seq))+'.jsonl')
    with path.open('rb') as stream:
        stream.seek(-32768,2)
        rows=list(map(json.loads,stream.read().splitlines()[1:]))[-15:]
    guard(len(rows)==15 and all(r['seq']==seq and r['phase']=='shoulder' for r in rows),'missing entry log')
    for r in rows:confirm(r,CAP)
class Raised(Held):
    def __init__(self,fd,cancel,publish):
        self.cancel=cancel
        self.publish=publish
        super().__init__(fd)
    def preflight(self):
        verify_raised_hold(self)

def verify_raised_hold(arm):
    identify(arm.fd)
    cap=CAP[:]
    arm.runtime_caps=dict(zip(IDS,cap))
    arm.original=dict.fromkeys(IDS,pack(1000))
    arm.goal=END[:]
    arm.coordinated=True
    arm.elbow_window=80
    def poll():
        arm.cancel()
        h=sample(arm.fd)
        arm.publish(h,'validate')
        confirm(h,cap)
        return h['ticks']
    arm.start=poll()
    for _ in range(90):
        arm.pos=poll()
        time.sleep(.04)
    for i in (1,2,4,5,3):
        poll()
        arm.cancel()
        Arm.put(arm,i,48,pack(1000))
        cap[i-1]=arm.runtime_caps[i]=1000
        for _ in range(6):
            poll()
            time.sleep(.03)
    arm.stock_verified=arm.shoulder_clear=arm.inward_complete=True
    arm.last=time.monotonic()
    arm.check()
    health(arm)
    guard(shoulder_entry(arm),'lift not settled')
def main(token):
    req=load('scene-request.json')
    guard(req['cmd']=='raised4' and req['session']==token and 0<=time.monotonic()-req['stamp']<4,'expired')
    authorize(load('scene-state.json'),time.time(),req['prior'])
    done=False
    def halt(*_):
        nonlocal done
        done=True
    signal.signal(signal.SIGINT,halt)
    signal.signal(signal.SIGTERM,halt)
    def cancel():
        guard(not done and load('scene-request.json')==req and load('options.json')['mode']=='auto','cancelled')
    path=BASE/'offline/v4/records'/('raised-'+str(req['seq'])+'.jsonl')
    with bus() as fd,path.open('x') as out:
        saved=-1
        steps=0
        previous=None
        def publish(h,phase,reason=''):
            nonlocal saved,steps,previous
            meta=dict(active=True,five_only=True,controller='raised4',ids=list(IDS),pid=os.getpid(),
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
            a=Raised(fd,cancel,publish)
            cancel()
            print('entry confirmed',a.pos,a.goal,a.current_load,a.active_caps,flush=True)
            out.flush()
            def trace(t,h):
                row={k:h[k] for k in ('at','seq','phase','ticks','goals','load','torque_on','volts','temps','actual_caps','feedback','moves','reason','person_seen','track_samples','pan_steps','error_px')}
                row['mono']=t
                if h.get('centering'):row['center_error']=h['centering'].get('raw_error')
                print(json.dumps(row,separators=(',',':')),file=out)
                if h['phase'] in ('fault_hold','read'):out.flush()
            serve_held(a,abort=lambda:done,trace=trace)
            return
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
