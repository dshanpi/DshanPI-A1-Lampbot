"""Verify reversible lamp-head motion with the camera on one held shoulder packet."""
import time
from concurrent.futures import ThreadPoolExecutor, wait

from lamp_arm import guard
from servo import sync_positions
from support_rebalance4 import read_frame
from trajectory4 import ramp
from watch_shoulder4 import SUPPORT

# Each endpoint must have three stationary encoder scans whose spread is at
# most one tick, plus an independent confirmation. Four ticks clears both
# endpoints' quantization while the optical round trip is checked separately.
RESOLVED_TRAVEL=4


def quiet(f,q):
    return (all(row[0]==g and not row[1] and not row[5] for row,g in zip(f['feedback'],q)) and
            all(not row[3] for groups in f.get('independent_support',{}).values() for row in groups[-1]))


def capture_while_held(capture,check,held):
    # All serial work stays on the owner. The worker only captures images.
    worker=ThreadPoolExecutor(max_workers=1,thread_name_prefix='lamp-camera')
    try:
        result=worker.submit(capture)
        while not wait([result],timeout=.16).done:
            check()
            held()
        return result.result()
    finally:
        worker.shutdown(wait=False,cancel_futures=True)


def verify(fd, check, publish, frame, source):
    import optic_witness4 as optics

    resumed=source.get('optical_return')
    outer=SUPPORT[:]
    outer[1]+=12
    q=(outer if resumed else SUPPORT)[:]
    guard(source.get('optical_shoulder') is True and frame['goals']==frame['raw_goals']==q,
          '肩部相机观察缺少当前支撑目标')
    if resumed:
        guard(resumed['home_goals']==SUPPORT and resumed['outer_goals']==q and
              resumed['packets']==list(range(SUPPORT[1],outer[1]+1)) and
              1749<=resumed['start_ticks'][1]<=1753 and
              6<=resumed['outward_ticks'][1]-resumed['start_ticks'][1]<=12 and
              max(abs(x-y) for x,y in zip(frame['ticks'],resumed['outward_ticks']))<=2,
              '外侧接续缺少原始去程回读或实位')
    initial = read_frame(fd, check, publish, q, independent_axes=(2,3,4,5), active=True,require_quiet=False)
    start = initial['ticks'][:]
    guard(max(abs(p-s) for p,s in zip(start,frame['ticks'])) <= 2 and
          (resumed or 1749 <= start[1] <= 1753) and 2225 <= start[2] <= 2229 and
          abs(start[3]-3146) <= 3, '肩部相机观察起点变化')
    load = initial['load'][:]
    guard(load[1] <= 144 and load[2] <= 300 and load[3] <= 64, '初始支点驱动与保持记录不符')
    # On a resume, returning to 1739 can restore the original 20-tick
    # deflection previously read at that packet. Extra inward travel, if
    # needed, is limited separately to the actual 1726 breakaway record.
    maximum_error = 21 if resumed else start[1]-q[1]+3
    shoulder_limit = 176 if resumed else load[1]+40
    minimum_goal = SUPPORT[1]
    furthest = outer[1] if resumed else min(start[1], SUPPORT[1]+12)
    history = [q[1]]
    receipt = dict(verified=False, start_ticks=start[:], goals=SUPPORT[:], packets=history)

    def scan(phase, *, independent=False):
        # Preserve the original wrist supply/thermal re-read on the same held packet.
        f = read_frame(fd, check, publish, q, independent_axes=(2,3,4,5) if independent else (),
                       active=True, require_quiet=False)
        p, effort, shoulder = f['ticks'], f['load'], f['feedback'][1]
        publish(dict(f, optical_shoulder=dict(receipt, current_packet=q[1])), phase)
        guard(all(row[5] in (0,1) for row in f['feedback']) and
              all(abs(p[i]-start[i]) <= limit for i,limit in ((0,2),(2,3),(3,3),(4,2))) and
              (min(start[1],resumed['start_ticks'][1]) if resumed else start[1])-3 <= p[1] <= start[1]+16 and
              abs(p[1]-q[1]) <= maximum_error and effort[1] <= shoulder_limit and
              effort[2] <= load[2]+32 and effort[3] <= load[3]+32 and
              (shoulder[3]&32767) <= 32 and (shoulder[1]&32767) <= 180,
              '肩部相机观察时实位、驱动或承重变化')
        return f

    def settled(phase):
        # Settle the physical encoder as well as the interpolator before imaging.
        deadline = time.monotonic()+1.8
        positions = []
        while time.monotonic() < deadline:
            f = scan(phase)
            positions = (positions+[f['ticks'][:]])[-3:] if quiet(f,q) else []
            if len(positions)==3 and all(max(axis)-min(axis)<=1 for axis in zip(*positions)):
                fresh=scan(phase,independent=True)
                if quiet(fresh,q) and max(abs(p-v) for p,v in zip(positions[-1],fresh['ticks']))<=1:
                    return fresh
                positions.clear()
            time.sleep(.045)
        raise RuntimeError('相机取证时支点尚未停稳')

    def move(target, phase):
        # Echo each original one-axis packet before recording or retracing it.
        f = scan(phase)
        guard(abs(target-q[1])==1 and minimum_goal<=target<=furthest, '肩部取证位置包不在原始行程内')
        deadline = time.monotonic()+.7
        while abs(f['ticks'][1]-target)>maximum_error:
            guard(time.monotonic()<deadline, '回程会额外拉紧肩部支点')
            time.sleep(.045)
            f=scan(phase)
        guard(f['feedback'][1][0]==q[1], '肩部上个位置包尚未确认')
        check()
        sync_positions(fd, {2:target}, {2:24})
        q[1] = target
        deadline = time.monotonic()+.8
        while time.monotonic()<deadline:
            time.sleep(.035)
            f = scan(phase)
            if f['feedback'][1][0]==target:
                return f
        raise RuntimeError('相机观察期间肩部内部参考未确认')

    def image_pair(phase, capture):
        before = settled(phase)
        check()
        # Only camera I/O runs in the worker. The bus and the owner heartbeat
        # stay on this thread, including while the lens settles after opening.
        def held():
            live=scan(phase)
            guard(all(abs(x-y)<=1 for x,y in zip(before['ticks'],live['ticks'])),
                  '相机采样时编码器位置发生变化')
        value=capture_while_held(capture,check,held)
        check()
        after = settled(phase)
        guard(all(abs(x-y)<=1 for x,y in zip(before['ticks'],after['ticks'])),
              '相机采样时编码器位置发生变化')
        return after, value

    def baseline():
        try:
            return optics.baseline()
        except (OSError, RuntimeError, ValueError) as exc:
            raise RuntimeError('肩部相机静止画面读取失败: '+str(exc)) from exc

    initial, (reference, quality) = image_pair('optical_shoulder_baseline', baseline)
    receipt.update(baseline=quality, start_ticks=initial['ticks'][:])
    publish(dict(initial,optical_shoulder=receipt),'optical_shoulder_baseline')
    if quality.get('ok') is not True:
        publish(dict(initial,optical_shoulder=dict(receipt,current_packet=q[1])),'optical_shoulder_baseline')
    guard(quality.get('ok') is True and abs(initial['ticks'][1]-start[1])<=1,
          '静止画面未能建立肩部观察基准')
    def stroke(targets, phase):
        started=time.monotonic()
        for index,target in enumerate(targets,1):
            while round(len(targets)*ramp((time.monotonic()-started)/1.5))<index:
                check()
                time.sleep(.025)
            move(target,phase)
            if phase=='optical_shoulder_relax':
                history.append(target)

    # If the camera fails here we can still return on the confirmed packets
    # while the electrical/encoder checks, cancellation and load limits pass.
    # A servo or cancellation error never enters this imaging-only fallback.
    def capture(label):
        try:
            return optics.observe(label)
        except (OSError, RuntimeError, ValueError) as exc:
            receipt['image_error']=str(exc)
            return None
    if resumed:
        # The earlier process's image is gone. Acquire both ends of a new
        # reversible observation, then end on the original lighting support.
        original = resumed['start_ticks']
        phase = 'optical_shoulder_retrace'
        accepted = resumed['packets']

        def inward():
            nonlocal maximum_error, shoulder_limit, minimum_goal
            stroke(accepted[-2::-1],phase)
            here=settled(phase)
            if initial['ticks'][1]-here['ticks'][1]>=RESOLVED_TRAVEL and abs(here['ticks'][1]-original[1])<=2:
                return
            # On the archived 1759/1739 support, the first measured inward
            # motion was at q=1726, PWM=264 then 236, current=27 then 26.
            # The two following archived packets, 1725 and 1724, also echoed
            # with raw current <=27. The next packet exceeded 32. Leave that
            # packet out and limit dwell from the first high-deflection sample.
            minimum_goal,maximum_error,shoulder_limit = 1724,33,272
            used=[q[1]]
            loaded_since=None
            for target in range(q[1]-1,minimum_goal-1,-1):
                if here['ticks'][1]-q[1]>=31 or here['load'][1]>=260:
                    if loaded_since is None:loaded_since=time.monotonic()
                if (here['ticks'][1]-target>33 or here['load'][1]>264 or
                        loaded_since is not None and time.monotonic()-loaded_since>=.60 or
                        (here['feedback'][1][3]&32767)>28):
                    break
                here=move(target,phase)
                used.append(target)
                if (initial['ticks'][1]-here['ticks'][1]>=RESOLVED_TRAVEL and
                        here['ticks'][1]<=original[1]+2):break
                time.sleep(.04)
            if len(used)>1:
                receipt.setdefault('inward_trials',[]).append(dict(packets=used[:],ticks=here['ticks'][:],
                               duty=here['load'][1],current=here['feedback'][1][3]))
                stroke(used[-2::-1],phase)
            settled(phase)
            minimum_goal,maximum_error,shoulder_limit=SUPPORT[1],21,176

        inward()
        first,inner=image_pair(phase,lambda:capture('inner'))
        reached=(initial['ticks'][1]-first['ticks'][1]>=RESOLVED_TRAVEL and
                 max(abs(p-s) for p,s in zip(first['ticks'],original))<=2)
        optical={'ok':False,'reason':'缺少新拍摄的双向位移'}
        final=first
        encoder_ok=False
        if inner is not None and reached:
            stroke(accepted[1:],'optical_shoulder_relax')
            second,again=image_pair('optical_shoulder_outward',lambda:capture('outward'))
            inward()
            final,restored=image_pair('optical_shoulder_restored',lambda:capture('restored'))
            frames=[h['ticks'] for h in (initial,first,second,final)]
            isolated=all(sum(abs(a[i]-b[i]) for i in (0,2,3,4))<=1 for a,b in zip(frames,frames[1:]))
            encoder_ok=(isolated and second['ticks'][1]-max(first['ticks'][1],final['ticks'][1])>=RESOLVED_TRAVEL and
                        max(abs(p-e) for p,e in zip(second['ticks'],initial['ticks']))<=2 and
                        max(abs(p-e) for p,e in zip(final['ticks'],original))<=2)
            if again is not None and restored is not None:
                out_in_out=optics.evidence(reference,inner,again)
                in_out_in=optics.evidence(inner,again,restored)
                optical=dict(ok=out_in_out['ok'] and in_out_in['ok'],outer_cycle=out_in_out,inner_cycle=in_out_in)
            receipt['new_encoder_frames']=frames
        check()
        h=settled('optical_shoulder_restored')
        guard(h['raw_goals']==h['goals']==SUPPORT and h['torque_on']==[1]*5 and
              max(abs(p-e) for p,e in zip(h['ticks'],final['ticks']))<=1,'外侧光学校准回程保持异常')
        receipt.update(restored=True,verified=bool(encoder_ok and optical['ok']),encoder_ok=encoder_ok,
                       optical=optical,inner_ticks=first['ticks'],end_ticks=h['ticks'])
        publish(dict(h,optical_shoulder=receipt),'optical_shoulder_result')
        return h,receipt

    stroke(range(q[1]+1,furthest+1), 'optical_shoulder_relax')
    outside, outward = image_pair('optical_shoulder_outward', lambda:capture('outward'))
    receipt['outward_ticks']=outside['ticks'][:]
    stroke(history[-2::-1], 'optical_shoulder_retrace')
    final, back = image_pair('optical_shoulder_restored',lambda:capture('restored'))
    guard(final['goals']==final['raw_goals']==q==SUPPORT and final['torque_on']==[1]*5,
          '肩部相机观察回程缺少五轴保持反馈')
    before,mid,end=initial['ticks'],outside['ticks'],final['ticks']
    outward_travel,return_travel=mid[1]-before[1],mid[1]-end[1]
    other=(0,2,3,4)
    # At most one tick of total movement on other axes in either leg so a
    # change of camera angle cannot be credited to the elbow or wrist.
    isolated=all(sum(abs(a[i]-b[i]) for i in other)<=1 for a,b in ((before,mid),(mid,end)))
    encoder_ok=isolated and min(outward_travel,return_travel)>=RESOLVED_TRAVEL and abs(end[1]-before[1])<=2
    optical={'ok':False,'reason':receipt.get('image_error','相机观测不完整')}
    if outward is not None and back is not None:
        check()
        optical = optics.evidence(reference,outward,back)
    check()
    final = settled('optical_shoulder_restored')
    guard(max(abs(p-e) for p,e in zip(final['ticks'],end))<=1,'图像复核后支点发生变化')
    receipt.update(end_ticks=final['ticks'][:], outward_travel=outward_travel, return_travel=return_travel,
                   isolated=isolated, encoder_ok=encoder_ok, optical=optical, restored=True,
                   verified=bool(encoder_ok and optical.get('ok') is True))
    publish(dict(final,optical_shoulder=receipt),'optical_shoulder_result')
    return final, receipt
