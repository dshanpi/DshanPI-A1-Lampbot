"""Passive arm teaching. No writes to registers and no replay."""
import time, json, signal, os
from pathlib import Path
from servo import bus,read,word
root=Path(__file__).resolve().parent
out=root/("teach-path-%d.jsonl"%time.time_ns())
def state(phase,**values):
    tmp=root/'teach-status.tmp'
    tmp.write_text(json.dumps(dict(phase=phase,file=out.name,at=time.time(),pid=os.getpid(),**values),ensure_ascii=False))
    tmp.replace(root/'teach-status.json')
stop=False
def halt(*args):
    global stop
    stop=True
for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,halt)
n=0;start=time.monotonic();last=0
try:
    with bus() as fd,open(out,'x') as f:
        for i in range(1,7):
            if read(fd,i,40,1)!=bytes([0]):raise RuntimeError('torque on')
        while not stop and time.monotonic()-start<1800:
            t=time.monotonic()
            p=[]
            for i in range(1,6):
                d=read(fd,i,40,26)
                if d is None or d[0] or d[25]:raise RuntimeError(('check joint',i))
                p.append(word(d[16:18]))
            n+=1
            print(json.dumps([round(t-start,4),*p],separators=(',',':')),file=f)
            if t-last>=.3:
                f.flush()
                state('recording',frames=n,ticks=p)
                last=t
            time.sleep(max(0,.05-(time.monotonic()-t)))
    state('saved',frames=n)
except Exception as e:
    state('stopped',frames=n,error=str(e))
    raise
