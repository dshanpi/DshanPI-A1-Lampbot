"""Measured relative shoulder relief. Elbow, pan and wrist references stay held."""
import time
from lamp_arm import guard,pack
from trajectory4 import ramp


def relieve(arm,entry,gain):
    p0=entry['ticks'][:]
    q0=entry['raw_goals'][:]
    guard(gain in (29,46,30) and p0==arm.pos and q0==arm.goal and arm.present==set(range(1,6))
          and entry['actual_caps']==[240,300,300,300,300],'invalid loaded shoulder start')
    arm.assist_shoulder=q0[1]
    arm.assist_endpoint=q0[1]+gain
    # Preserve the speed of the measured +29 in 3.55 seconds on each stage.
    duration=3.55*gain/29
    start=last=progress=time.monotonic()
    highest,lowest=p0[1],p0[2]
    settled=None
    try:
        while True:
            arm.cancel()
            h=arm.poll()
            now=time.monotonic()
            guard(0<=now-last<.20 and now-start<duration+2.5,'relative shoulder timing')
            last=now
            p,q=h['ticks'],h['raw_goals']
            arm.publish(h,'shoulder_relief')
            guard(all(q[k]==q0[k] for k in (0,2,3,4)) and q[1]==arm.assist_shoulder
                  and p[1]>=highest-2 and p[2]<=lowest+2 and h['load'][2]<=250,
                  'relative shoulder opposing motion or elbow effort')
            if p[1]>highest or q[1]-p[1]<10:progress=now
            highest,lowest=max(highest,p[1]),min(lowest,p[2])
            guard(now-progress<.85,'relative shoulder did not follow')
            goal=q0[1]+round(gain*ramp((now-start)/duration))
            if goal>q[1] and h['feedback'][1][0]==q[1]:
                arm.write(2,41,bytes([2])+pack(q[1]+1)+pack(0)+pack(16))
                arm.assist_shoulder=arm.goal[1]
                continue
            if q[1]==arm.assist_endpoint:
                actual=(p[1]-p0[1]>=max(12,round(.5*gain)) and p0[2]-p[2]>=3
                        and h['load'][2]<entry['load'][2] and q[1]-p[1]<=12 and
                        all(r[0]==v and not r[1] and not r[4] and not r[5] for r,v in zip(h['feedback'],q)))
                if actual:
                    if settled is None:settled=now
                    if now-settled>=.24:return
                else:settled=None
            time.sleep(max(.002,now+.023-time.monotonic()))
    finally:
        arm.assist_endpoint=None
