"""Enter the measured desktop-supported pose with a coordinated pitch-group lift."""
import json
import os
import subprocess
import sys
import time
from pathlib import Path

from lamp_arm import Arm, BASE, guard, load, pack, store, within
from desk_thermal4 import DESK_TRIP_C, valid_desk_temperatures
from powerwatch4 import IDS, identify, independent, resting, sample
from servo import bus, sync_positions
from start4 import REQUEST, STATE, UNIT, off_feedback, restore_observer, retire_observer, unit_occupied
from desk_dispatch4 import dispatch
from trajectory4 import Curve
from contact_rise4 import (clearance, raised_arc, to_look, central_arc, support_transfer,
                           supported_pickup, shoulder_led_lift, pitch_rebalance, balanced_lift, coordinated, unload_excess)

PLANNERS = {2:clearance, 3:raised_arc, 4:to_look, 5:central_arc, 6:support_transfer,
            8:supported_pickup, 9:shoulder_led_lift, 10:pitch_rebalance, 11:balanced_lift}
LOADED = {4,5,6,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25}
DESK_MODES = frozenset(range(12,26))
FLAGS = ('--launch', '--continue-lift', '--coordinated', '--raised-arc', '--to-look',
         '--central-arc', '--support-transfer', '--relieve', '--supported-pickup', '--shoulder-led', '--pitch-rebalance', '--balanced-lift', '--show-from-look', '--resume-show', '--finish-desk', '--desk-demo','--pan-smooth-check','--pitch-smooth-check','--reverse-crawl-check','--to-fold','--wake-check','--fold-rise','--follow-check','--expression-check','--face-motion-check','--short-pitch-check')


def departure(start):
    # This entry was measured with the head resting on the table, forearm clear.
    reference = [1975, 1234, 3059, 2932, 2590]
    guard(within(start) and max(abs(a-b) for a,b in zip(start,reference)) <= 3,
          'outside measured desk-contact entry')
    # Shoulder and elbow follow the previously probed seated lift direction.
    # Wrist flexion lifts the head, pan and roll keep their initial bearings.
    target = [p+d for p,d in zip(start, (0, 28, -24, -32, 0))]
    return Curve(start, [(target, 19)])


def held_departure(h):
    source = departure([1975,1234,3059,2932,2590]).finish
    actual = h['ticks']
    guard(h['torque_on']==[1]*5 and h['actual_caps']==[240,300,300,300,300]
          and h['raw_goals']==source and all(abs(a-b)<=4 for a,b in
          zip(actual,[1975,1260,3048,2917,2590])), 'changed after initial lift')
    return Curve(source, [([source[0],1345,2980,2825,source[4]],25)])


def run(fd, previous, record, resume):
    identify(fd)
    def cancelled():
        guard(load(REQUEST) == previous, 'operator request changed')

    def capture(stage):
        cancelled()
        h = sample(fd, capture_wrist5=True)
        record(stage, h)
        low = [i for i,v in zip(IDS,h['volts']) if v < 4.9]
        if low:
            if resume in DESK_MODES:
                guard(valid_desk_temperatures(h.get('temps')), 'temperature outside demo range')
            guard(len(low)==1 and low[0] in (4,5), 'voltage outside wrist review')
            # During fold-rise, start the independent check on the held goal
            # right away. Keep the same three reads and spacing between reads.
            rows = independent(fd,low[0],immediate=True) if resume==21 else independent(fd,low[0])
            record('voltage_review', {'id':low[0],'samples':rows})
            if resume in DESK_MODES:
                guard(len(rows)==3 and all(0<t<DESK_TRIP_C for _,t,_,_ in rows),
                      'temperature outside demo range')
            guard(all(5 <= v <= 5.9 and not alarm for v,_,alarm,_ in rows), 'persistent wrist voltage or alarm')
            h = sample(fd, capture_wrist5=True)
            record('voltage_confirmation', h)
        if resume in DESK_MODES:
            guard(valid_desk_temperatures(h.get('temps')), 'temperature outside demo range')
        else:
            guard(0 < min(h['temps']) <= max(h['temps']) < 45, 'servo status')
        guard(min(h['volts']) >= 4.9 and max(h['volts']) <= 5.9 and
              h['locked']==[1]*5 and all(not r[4] for r in h['feedback']), 'servo status')
        guard(all((r[3] & 0x7fff) <= (89 if resume in LOADED and k==2 else 64)
                  and (r[2] & 1023) <= (480 if resume in LOADED and k==2 else 404) for k,r in enumerate(h['feedback'])),
              'current or drive limit')
        return h

    if resume==21:
        from contact_show4 import forearm_check
        forearm_check(fd,capture,cancelled,record)
        return
    if resume in (19,20):
        from contact_show4 import fold_rise_check
        fold_rise_check(fd,capture,cancelled,record,ascending=resume==20)
        return
    if resume in (16,17,18):
        from contact_show4 import pan_comparison,pitch_comparison
        if resume==17:pitch_comparison(fd,capture,cancelled,record)
        else:pan_comparison(fd,capture,cancelled,record,reverse=resume==18)
        return
    if resume in (15,22,23,24,25):
        from contact_show4 import daily
        bench=None
        if resume in (22,23,24,25):
            from follow_bench4 import WalkingTarget, ExpressionTarget, MovingFace, ShortPitchFace
            bench={22:WalkingTarget,23:ExpressionTarget,24:MovingFace,25:ShortPitchFace}[resume]()
            record('generated_follow_check',dict(source=bench.source))
        daily(fd,previous,capture,cancelled,record,bench)
        return
    if resume==14:
        from contact_show4 import held_scan_return,recenter_held_scan,return_with_support,steady_light
        h=capture('return_resume')
        if held_scan_return(h,allow_relief=True):
            h=recenter_held_scan(fd,h,capture,cancelled,record)
        else:
            q=h['raw_goals']
            for _ in range(12):
                time.sleep(.10)
                h=capture('return_resume_check')
                guard(h['raw_goals']==q and min(h['volts'])>=5. and
                      all(not r[1] and not r[5] for r in h['feedback']), 'return hold changed')
        return_with_support(fd,h,capture,cancelled,record)
        from trajectory4 import DESK,READ,diff
        final=capture('desk_arrival')
        guard(final['raw_goals']==READ and diff(final['ticks'],DESK)<=22,'desktop positioning')
        steady_light()
        record('desk_verified',final)
        return
    if resume==13:
        from contact_show4 import ready_at_look,run_scene
        for _ in range(6):
            h=capture('look_verified')
            ready_at_look(h)
        run_scene(fd,h,previous,capture,cancelled,record)
        return
    if resume==12:
        from contact_show4 import perform
        perform(fd,previous,capture,cancelled,record)
        return
    if resume==7:
        guard(unload_excess(fd,cancelled,record),'no qualified elbow relief')
        return
    h = capture('entry')
    if resume in PLANNERS:
        planner=PLANNERS[resume]
        for _ in range(6):
            h=capture('held')
            curve=planner(h)
        try:
            coordinated(fd,h,capture,cancelled,record,curve,resume in LOADED,resume==5,resume in (6,9),resume in (8,9,11),59 if resume==11 else 55)
        except RuntimeError as exc:
            if resume in LOADED and str(exc) in ('elbow high-drive window elapsed','elbow failed to break away',
                                          'current or drive limit','excess group tracking error'):
                unload_excess(fd,cancelled,record)
            raise
        return
    if resume:
        curve=held_departure(h)
        for _ in range(6):
            held_departure(capture('held'))
        travel(fd,curve,h['ticks'],capture,cancelled,record,True)
        return
    p = h['ticks']
    curve = departure(p)
    for _ in range(8):
        h = capture('entry')
        guard(resting(h) and h['raw_goals']==[0]*5 and h['ticks']==p, 'cold pose changed')
    arm = Arm.__new__(Arm)
    arm.fd, arm.ids = fd, IDS
    active = set()
    # Engage at the measured position. Each write is read back before any travel.
    for i in (1,2,4,5,3):
        k = i-1
        h = capture('support')
        guard(h['torque_on']==[int(j in active) for j in IDS] and h['ticks'][k]==p[k]
              and max(abs(a-b) for a,b in zip(p,h['ticks']))<=4, 'support shifted')
        Arm.put(arm,i,48,pack(25))
        cancelled()
        Arm.put(arm,i,41,bytes([2])+pack(p[k])+pack(0)+pack(28))
        h = capture('engage')
        guard(h['torque_on'][k]==1 and h['raw_goals'][k]==p[k], 'hold readback')
        Arm.put(arm,i,48,pack(240 if i==1 else 300))
        active.add(i)

    travel(fd,curve,p,capture,cancelled,record,False)


def travel(fd,curve,p,capture,cancelled,record,resume):
    q = curve.start[:]
    t0 = time.monotonic()
    stable = 0
    while True:
        t = time.monotonic()
        h = capture('lift')
        guard(h['torque_on']==[1]*5 and h['raw_goals']==q and h['actual_caps']==[240,300,300,300,300],
              'group hold or goal changed')
        pos = h['ticks']
        guard(all(abs(pos[k]-p[k]) <= 6 for k in (0,4)), 'pan or roll drift')
        guard(all((pos[k]-p[k])*sign >= -4 for k,sign in ((1,1),(2,-1),(3,-1))),
              'joint moved opposite lift')
        gap = max(abs(a-b) for a,b in zip(pos,q))
        guard(gap <= (26 if resume else 22), 'group tracking lag')
        elapsed = t-t0
        target = curve.sample(elapsed)
        if target != q:
            guard(max(abs(a-b) for a,b in zip(q,target)) <= 3, 'control interval missed')
            cancelled()
            sync_positions(fd,{j:target[j-1] for j in (2,3,4)}, {2:32,3:32,4:36})
            q = target
        if elapsed >= curve.duration:
            # In a loaded hold the encoder retains a static following error.
            # Require measured progress from each joint before accepting it.
            arrived = gap <= (21 if resume else 8) and all(not r[5] for r in h['feedback'])
            if resume:
                arrived = arrived and all((pos[k]-p[k])*sign>=.65*abs(q[k]-curve.start[k])
                                          for k,sign in ((1,1),(2,-1),(3,-1)))
            stable = stable+1 if arrived else 0
            if stable>=8:
                record('arrived',h)
                return
            guard(elapsed < curve.duration+1.2, 'group did not settle')
        time.sleep(max(.001,t+.040-time.monotonic()))


def launch(resume):
    with dispatch():
        h = load(STATE)
        previous = load(REQUEST)
        guard(h.get('controller')=='cold-observer4' and h.get('feedback_valid') and
              (resume or off_feedback(h))
              and 0 <= time.time()-h['at'] < 1.5 and h['session']==previous['session'], 'passive handoff')
        if resume in DESK_MODES:
            guard(valid_desk_temperatures(h.get('temps')), 'temperature outside demo range')
        if resume in (20,21):
            from contact_show4 import at_fold
            at_fold(h)
        elif resume==19:
            from contact_show4 import fold_entry
            fold_entry(h)
        elif resume in (16,17,18):
            from contact_show4 import at_desk
            at_desk(h,0 if resume==17 else 75)
        elif resume in (15,22,23,24,25):
            from contact_show4 import daily_start
            daily_start(h)
        elif resume==14:
            from contact_show4 import desk_return,held_scan_return
            if not held_scan_return(h,allow_relief=True):
                desk_return(h)
        elif resume==13:
            from contact_show4 import ready_at_look
            ready_at_look(h)
        elif resume==12:
            from contact_show4 import look_entry
            look_entry(h)
        elif resume==7:
            guard(h['torque_on']==[1]*5 and h['actual_caps'][2]==480 and
                  34<h['ticks'][2]-h['raw_goals'][2]<=61,'no excess elbow demand')
        elif resume in PLANNERS:
            PLANNERS[resume](h)
        elif resume:
            held_departure(h)
        else:
            departure(h['ticks'])
        retire_observer(h)
        try:
            deadline=time.monotonic()+4
            while unit_occupied():
                guard(time.monotonic()<deadline,'observer handoff timeout')
                time.sleep(.05)
            script=Path(__file__).resolve()
            # A delayed service must not begin motion after the launcher times out.
            expires=time.monotonic()+5.
            subprocess.run(['systemd-run','--user','--collect','--quiet','--unit='+UNIT,
                            '--working-directory='+str(BASE),'--property=Restart=no',
                            '--setenv=PYTHONPATH='+str(script.parent)+os.pathsep+str(BASE),
                            sys.executable,str(script),'--run',json.dumps(previous),str(int(resume)),
                            str(expires)], check=True,timeout=6)
        except Exception:
            if not unit_occupied():
                restore_observer()
            raise


def worker(previous,resume,expires):
    path=BASE/'offline/v4/records'/('desk-contact-'+str(time.time_ns())+'.jsonl')
    try:
        with path.open('x') as log:
            def record(stage, data):
                print(json.dumps(dict(stage=stage,at=time.time(),data=data)),file=log,flush=True)
                if 'ticks' in data:
                    store(STATE,dict(data,controller=data.get('controller','desk-contact4'),
                        phase=stage,mode=data.get('mode','lift'),active=True,feedback_valid=True,
                        light=data.get('light','full'),
                        ready4=False,tracking=data.get('tracking',False),following=data.get('following',False),
                        five_only=True,ids=list(IDS),pid=os.getpid(),seq=previous['seq'],session=previous['session']))
            try:
                guard(time.monotonic()<expires,'expired desk start')
                with bus() as fd:
                    try:
                        run(fd,previous,record,resume)
                    finally:
                        record('final_readback',sample(fd,capture_wrist5=True))
            except Exception as exc:
                record('stopped',{'reason':str(exc)})
    finally:
        os.execv(sys.executable,[sys.executable,str(Path(__file__).with_name('start4.py')),'--observe'])


if __name__ == '__main__':
    if sys.argv[1:2]==['--run']:
        worker(json.loads(sys.argv[2]),int(sys.argv[3]),float(sys.argv[4]))
    elif len(sys.argv)==2 and sys.argv[1] in FLAGS:
        launch(FLAGS.index(sys.argv[1]))
