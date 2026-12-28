"""Read-only STS observer for power transitions, limited to axes 1..5."""
import time,signal,sys,os,json
from pathlib import Path
from lamp_arm import store,load,guard,BASE
from servo import read,word,bus,status,names
from jog_test import plan,pack

IDS=(1,2,3,4,5)
def read_exact(fd,i,address,n):
    guard(i in IDS,'unexpected ID')
    d=read(fd,i,address,n)
    if d is None or len(d)!=n:raise IOError('ID %s missing register %s'%(i,address))
    return d
def identify(fd):
    info=[]
    for i in IDS:
        s=status(fd,i)
        q=plan[names[i]]
        n=q['homing_offset']
        guard(s['id']==i and s['model']==777 and s['lock']==1 and s['min']==q['range_min']
             and s['max']==q['range_max'] and read_exact(fd,i,31,3)==pack(abs(n)+(2048 if n<0 else 0))+bytes(1),
             'identity or calibration '+str(i))
        raw=read_exact(fd,i,13,5)
        guard(raw[:3]==bytes([70,80,40]) and word(raw[3:])==1000,'hardware config')
        info.append([s['id'],s['model'],*raw[:3],word(raw[3:])])
    return info
def sample(fd, *, capture_wrist5=False):
    frames=[]
    for i in IDS:
        d=read_exact(fd,i,40,31)
        frames.append(d)
        time.sleep(.0016)
    ticks=[word(d[16:18]) for d in frames]
    volts=[d[22]/10 for d in frames]
    temps=[d[23] for d in frames]
    torques=[d[0] for d in frames]
    written=[word(d[2:4]) for d in frames]
    feedback=[[word(d[27:29]),word(d[18:20]),word(d[20:22]),word(d[29:31]),d[25],d[26]] for d in frames]
    result=dict(at=time.time(),ticks=ticks,volts=volts,temps=temps,temperature=max(temps),
        load=[r[2]&1023 for r in feedback],feedback=feedback,torque_on=torques,
        actual_caps=[word(d[8:10]) for d in frames],goals=[v if en else p for v,en,p in zip(written,torques,ticks)],
        raw_goals=written,locked=[d[15] for d in frames],pan_degrees=round((ticks[0]-2019)*360/4096,1))
    if capture_wrist5:
        result['wrist5_payload']=frames[4].hex()
    return result
def independent(fd,i,*,immediate=False):
    values=[]
    for n in range(3):
        if n or not immediate:
            time.sleep(.025)
        try:d=read_exact(fd,i,62,5)
        except OSError as exc:
            raise OSError(f'{exc}, completed [V,°C,status,moving]={values}') from exc
        values.append([d[0]/10,d[1],d[3],d[4]])
    return values
def resting_registers(h):
    return (h['locked']==[1]*5 and h['torque_on']==h['load']==[0]*5 and h['actual_caps']==[1000]*5
      and 0<min(h['temps'])<=max(h['temps'])<38
      and all(r[0]==p and not r[1] and not any(r[4:]) for r,p in zip(h['feedback'],h['ticks'])))
def resting(h):
    return resting_registers(h) and 5.0<=min(h['volts'])<=max(h['volts'])<=5.9
def monitor(token):
    done=False
    def halt(*_):
        nonlocal done
        done=True
    signal.signal(signal.SIGTERM,halt)
    signal.signal(signal.SIGINT,halt)
    req=load('scene-request.json')
    guard(req['session']==token and req['cmd']=='observe4','session')
    output=BASE/'offline/v4/records'/('cold-'+str(req['seq'])+'.jsonl')
    common=dict(active=True,five_only=True,controller='observe4',ids=list(IDS),pid=os.getpid(),mode='pause',
            phase='fault_hold',moves=0,light='sensor',tracking=False,following=False,session=token,seq=req['seq'])
    cnt=0
    prev=-1.
    initial=None
    hardware=None
    with bus() as fd,output.open('x',encoding='utf8') as out:
        while not done:
            t=time.monotonic()
            try:
                if not hardware:hardware=identify(fd)
                h=sample(fd)
                h['hardware']=hardware
                h['feedback_valid']=True
                h['rereads']={i:independent(fd,i) for i in (4,5) if h['volts'][i-1]<5}
                if not resting(h) or h['ticks']!=initial or t-prev>.25:cnt=0
                if not cnt:
                    initial=h['ticks'][:]
                    since=t
                if resting(h):cnt+=1
                prev=t
                h.update(clean=cnt,clean_seconds=round(t-since,2))
                h['reason']=('五轴未上力，保持静止监测' if h['torque_on']==[0]*5 else '扭矩状态已变化，未发送动作')
            except Exception as exc:
                hardware=None
                cnt=0
                h=dict(at=time.time(),feedback_valid=False,reason=str(exc),clean=0)
            print(json.dumps(h,separators=(',',':')),file=out,flush=True)
            if h['feedback_valid']:
                store('scene-state.json',dict(common,**h))
            time.sleep(max(.01,t+.121-time.monotonic()))
if __name__=='__main__':monitor(sys.argv[1])
