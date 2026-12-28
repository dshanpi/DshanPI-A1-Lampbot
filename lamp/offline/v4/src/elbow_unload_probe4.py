"""Measure whether easing the loaded elbow changes shoulder effort at this support."""
import time
from statistics import median

from lamp_arm import guard
from optical_shoulder4 import quiet
from powerwatch4 import read_exact
from servo import sync_positions, word
from support_rebalance4 import read_frame
from trajectory4 import ramp


START=[2037,1739,2195,3089,2588]
ANCHOR=[2039,1757,2227,3098,2590]


def run_probe(fd,initial_frame,publish,check,*,clock=time):
    """On a claimed bus, retain all five torques. Return the last frame and receipt."""
    q=START[:]
    start=initial_frame['ticks'][:]
    guard(initial_frame['goals']==initial_frame['raw_goals']==q and
          initial_frame['locked']==initial_frame['torque_on']==[1]*5 and
          initial_frame['actual_caps']==[1000]*5 and len(start)==5 and
          all(abs(p-r)<=2 for p,r in zip(start,ANCHOR)),
          '肘部减载缺少先前已恢复的肩腕支点')
    origin_load=initial_frame['load'][:]
    receipt=dict(kind='elbow_unload_probe',verified=False,goals_before=q[:],packets=[],
                 baseline=[],after=[])

    def scan(phase,independent=False):
        h=read_frame(fd,check,publish,q,independent_axes=(2,3,4,5) if independent else (),
                     active=True,require_quiet=False)
        p,effort=h['ticks'],h['load']
        check()
        publish(dict(h,elbow_unload_probe=receipt),phase)
        guard(h['goals']==h['raw_goals']==q and h['locked']==h['torque_on']==[1]*5 and
              all(r[5] in (0,1) and r[4]==0 for r in h['feedback']) and
              all(abs(p[i]-start[i])<=v for i,v in ((0,2),(1,3),(3,3),(4,2))) and
              -2<=p[2]-start[2]<=9 and 0<p[2]-q[2]<=35 and
              effort[1]<=min(272,origin_load[1]+32) and effort[2]<=origin_load[2]+24 and
              effort[3]<=origin_load[3]+32 and (h['feedback'][1][3]&32767)<=32 and
              (h['feedback'][3][3]&32767)<=12,
              '肘部减载时支点、驱动或编码器超出实测范围')
        return h

    def window(name):
        phase='elbow_unload_'+name
        deadline=clock.monotonic()+10.
        rows=receipt[name]
        while clock.monotonic()<deadline:
            h=scan(phase,independent=not rows or len(rows)>=8)
            currents=[]
            for axis in (2,3):
                check()
                raw=read_exact(fd,axis,69,2)
                check()
                currents.append(list(raw))
            current=[word(bytes(data))&32767 for data in currents]
            guard(current[0]<=32,'固定肩部的独立原始电流越界')
            stable=quiet(h,q) and (not rows or
                   max(abs(p-r) for p,r in zip(rows[0]['ticks'],h['ticks']))<=1)
            if stable:
                rows.append(dict(at=clock.monotonic(),ticks=h['ticks'][:],load=h['load'][:],
                                 current_raw=currents,current=current))
                if len(rows)>=9 and rows[-1]['at']-rows[0]['at']>=1.25:return h
            else:rows.clear()
            clock.sleep(.09)
        raise RuntimeError('肘部减载未取得连续稳定的五轴实位和独立电流')

    initial=window('baseline')
    guard(initial['ticks'][2]>q[2]+7,'原肘部偏差不足本次放松量')
    began=clock.monotonic()
    for count in range(1,8):
        target=START[2]+count
        while round(7*ramp((clock.monotonic()-began)/1.6))<count:
            check()
            clock.sleep(.025)
        h=scan('elbow_unload_stroke')
        guard(h['feedback'][2][0]==q[2] and q[2]<target<=h['ticks'][2],
              '肘部下一包未朝实位减小偏差')
        check()
        sync_positions(fd,{3:target},{3:24})
        q[2]=target
        deadline=clock.monotonic()+.8
        while True:
            clock.sleep(.035)
            h=scan('elbow_unload_stroke')
            if h['feedback'][2][0]==target:break
            guard(clock.monotonic()<deadline,'肘部减载目标未获回读')
        receipt['packets'].append(dict(goal=target,position=h['ticks'][2],load=h['load'][2]))
    final=window('after')
    before,after=receipt['baseline'],receipt['after']
    def samples(rows,key,axis):return [r[key][axis] for r in rows]
    def change(key,axis):return median(samples(after,key,axis))-median(samples(before,key,axis))
    elbow_travel=change('ticks',2)
    elbow_load=change('load',2)
    shoulder_load=change('load',1)
    shoulder_current=change('current',0)
    # More separation than the observed one-tick encoder spread, and both
    # independent current and drive must support a shoulder load reduction.
    resolved=min(samples(after,'ticks',2))-max(samples(before,'ticks',2))>=2 and elbow_travel>=3
    shoulder_relieved=(shoulder_load<=-8 and shoulder_current<=-2 and
        max(samples(after,'load',1))<=min(samples(before,'load',1)) and
        sum(i<median(samples(before,'current',0)) for i in samples(after,'current',0))>=.75*len(after))
    effect=('coupled_relief' if resolved and shoulder_relieved else 'elbow_motion_only' if resolved else
            'shoulder_effort_only' if shoulder_relieved else 'elbow_drive_only' if elbow_load<0 else 'no_effect')
    receipt.update(verified=bool(resolved and shoulder_relieved),effect=effect,
                   elbow_moved=resolved,shoulder_relieved=shoulder_relieved,
                   encoder_delta=elbow_travel,elbow_load_delta=elbow_load,
                   shoulder_load_delta=shoulder_load,shoulder_current_delta=shoulder_current,
                   goals=q[:],end_ticks=final['ticks'][:],torque_on=final['torque_on'][:])
    publish(dict(final,elbow_unload_probe=receipt),'elbow_unload_complete')
    return final,receipt
