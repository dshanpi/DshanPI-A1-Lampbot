"""Capture manual range only. No writes to the motor bus."""
from servo import bus, read, word, status
import json,os,time,statistics,sys
from pathlib import Path
d=Path(__file__).resolve().parent/'calibration'
center=d/sys.argv[1]
raw=json.loads(center.read_text())
mids=[int(statistics.median(a)) for a in zip(*raw)]
assert all(max(a)-min(a)<15 for a in list(zip(*raw))[:5])
def snap(fd):
    out=[]
    for i in range(1,7):
        data=read(fd,i,56,2)
        if data is None:raise TimeoutError(i)
        v=word(data)
        if v>4095:raise ValueError((i,v))
        out.append(v)
    return out
name='motion-'+str(int(time.time()))
p=d/(name+'.jsonl')
def publish():
    info={'file':p.name,'center':center.name,'count':count,'errors':errors,'min':lo,'max':hi,'last':last,'time':time.time(),'running':running}
    t=d/'progress.tmp'
    t.write_text(json.dumps(info))
    t.replace(d/'progress.json')
with bus() as fd,p.open('x') as f:
    for i in range(1,7):
        s=status(fd,i)
        assert s['id']==i and s['model']==777 and not s['torque'] and not s['state']
        assert read(fd,i,31,3)==bytes(3)
    count=errors=consecutive=0
    running=True
    last=snap(fd)
    delta=[(v-m+2048)%4096-2048 for m,v in zip(mids,last)]
    lo,hi=delta.copy(),delta.copy()
    t0=time.monotonic()
    try:
        while time.monotonic()-t0<900 and not (d/(name+'.stop')).exists():
            try:
                now=snap(fd)
                step=[(v-old+2048)%4096-2048 for v,old in zip(now,last)]
                if any(abs(x)>800 for x in step[:5]):raise ValueError(step)
            except (IOError, ValueError) as e:
                errors+=1
                consecutive+=1
                if consecutive>=4:raise
                continue
            consecutive=0
            delta=[x+y for x,y in zip(delta,step)]
            last=now
            lo=[min(x,y) for x,y in zip(lo,delta)]
            hi=[max(x,y) for x,y in zip(hi,delta)]
            print(json.dumps([round(time.monotonic()-t0,3),now,delta]),file=f)
            count+=1
            if count%20==1:
                f.flush()
                publish()
            time.sleep(.008)
    finally:
        running=False
        f.flush()
        os.fsync(f.fileno())
        publish()
