"""Withdraw only the 3 and 9 counts added before the repeated supply dip."""
import json
import os
import time

from lamp_arm import BASE,guard,store,within
from powerwatch4 import sample
from servo import sync_positions
from trajectory4 import diff,ramp

SOURCE=1798293032039252072
Q=[2021,1555,2889,2392,2636]
P=[2025,1580,2923,2394,2631]
END=[2021,1558,2898,2392,2636]
AXES=(1,2)  # zero-based shoulder and elbow


def frame(h,q,origin):
    guard(h['locked']==h['torque_on']==[1]*5 and h['actual_caps']==[1000]*5
          and h['raw_goals']==h['goals']==q,'withdrawal register readback')
    guard(len(h['temps'])==len(h['volts'])==len(h['load'])==len(h['feedback'])==len(h['ticks'])==5
          and 5.0<=min(h['volts'])<=max(h['volts'])<=5.9
          and 0<min(h['temps'])<=max(h['temps'])<38,'withdrawal supply or temperature changed')
    guard(within(q) and within(h['ticks']) and diff(h['ticks'],origin)<=1 and diff(h['ticks'],P)<=2
          and all(0<=v<=m for v,m in zip(h['load'],(60,224,300,56,68))),'withdrawal position or effort changed')
    for k,(feedback,goal) in enumerate(zip(h['feedback'],q)):
        guard(len(feedback)==6 and not feedback[4] and (feedback[2]&1023)==h['load'][k],
              'withdrawal joint feedback changed')
        if k in AXES:
            guard(goal-1<=feedback[0]<=goal and END[k]<h['ticks'][k],'withdrawal supporting margin')
        else:
            guard(feedback[0]==goal and not feedback[1] and not feedback[5],'uncommanded joint moved')


def quiet(h,q):
    return all(r[0]==g and not r[1] and not r[5] for r,g in zip(h['feedback'],q))


def run(fd,claim,check,h):
    check()
    guard(claim.get('cmd')=='witness_withdraw4' and claim.get('mode')=='withdraw'
          and claim.get('witness_seq')==SOURCE,'withdrawal source')
    review=h.get('withdraw_review') or {}
    guard(review.get('seconds',0)>=4 and review.get('rounds',0)>=12
          and 0<=time.monotonic()-review.get('end_mono',-1e9)<=.5
          and len(review.get('minimum_volts',[]))==2 and all(5<=v<=5.9 for v in review['minimum_volts']),
          'withdrawal supply review missing or expired')
    frame(h,Q,P)
    guard(diff(h['ticks'],P)<=1 and quiet(h,Q) and 188<=h['load'][1]<=224 and 256<=h['load'][2]<=300,
          'withdrawal starting load or reference changed')
    origin=h['ticks'][:]
    initial=h['load'][:]
    minimum=initial[:]
    q=Q[:]
    moves=confirmed=0
    path=BASE/'offline/v4/records'/('witness-'+str(claim['seq'])+'.jsonl')
    start=last=time.monotonic()
    settled=None
    last_state=-1.
    latest=h
    write_unknown=False
    with path.open('x',encoding='utf8',buffering=1) as log:
        def record(raw,phase,reason='',valid=True,**extra):
            nonlocal last_state
            now=time.monotonic()
            row=dict(raw,phase=phase,reason=reason,moves=moves,confirmed_moves=confirmed,
                     look_reached=False,feedback_valid=valid,**extra)
            print(json.dumps(row,ensure_ascii=False,separators=(',',':')),file=log)
            if now-last_state>=.12 or phase in ('pause','fault_hold'):
                state=dict(row,controller='witness4',pid=os.getpid(),at=time.time(),active=True,
                           five_only=True,ids=[1,2,3,4,5],mode='pause',ready4=False,light='sensor',
                           following=False,tracking=False,seq=claim['seq'],session=claim['session'])
                if not valid:state['torque_on']=[]
                store('scene-state.json',state)
                last_state=now
        try:
            while True:
                check()
                before=time.monotonic()
                guard(before-last<.25 and before-start<4.5,'withdrawal timing')
                latest=sample(fd)
                check()
                now=time.monotonic()
                guard(now-before<.20,'withdrawal read gap')
                frame(latest,q,origin)
                confirmed=moves  # Full five-axis raw target readback matched the preceding write.
                for k in AXES:
                    guard(latest['load'][k]<=minimum[k]+12,'renewed withdrawal effort')
                    minimum[k]=min(minimum[k],latest['load'][k])
                # Ramp from rest; there is no catch-up after a missing sample.
                fraction=ramp(min(1.,max(0.,(now-start-.12)/1.8)))
                changes={}
                if quiet(latest,q):
                    for k in AXES:
                        planned=Q[k]+round((END[k]-Q[k])*fraction)
                        if q[k]<planned:
                            changes[k+1]=q[k]+1
                record(latest,'withdraw',planned_targets=changes)
                if changes:
                    check()
                    guard(time.monotonic()-before<.20,'withdrawal sample expired before write')
                    write_unknown=True
                    sync_positions(fd,changes,{2:16,3:16})
                    write_unknown=False
                    moves+=1
                    for axis,value in changes.items():q[axis-1]=value
                elif q==END and quiet(latest,q):
                    lower=(all(latest['ticks'][k]-q[k]<origin[k]-Q[k] for k in AXES)
                           and latest['load'][1]<=initial[1]-12 and latest['load'][2]<=initial[2]-40)
                    if lower:
                        if settled is None:settled=now
                        elif now-settled>=.35:
                            check()
                            reason='肩、肘新增偏差已撤回，五轴保持扭矩'
                            record(latest,'pause',reason)
                            return dict(phase='pause',reason=reason,moves=moves,look_reached=False)
                    else:settled=None
                else:settled=None
                last=before
                time.sleep(max(.001,before+.030-time.monotonic()))
        except Exception as exc:
            record(latest,'fault_hold',str(exc),False,write_uncertain=write_unknown)
            return dict(phase='fault_hold',reason=str(exc),moves=moves,look_reached=False,
                        confirmed_moves=confirmed,write_uncertain=write_unknown)
