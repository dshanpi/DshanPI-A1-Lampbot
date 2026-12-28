"""Read-only evidence and feedback checks for an interrupted inward sweep."""
import hashlib
import json

from lamp_arm import BASE,guard
from observe_held import classify


REASON='moving joint or reference change during voltage review'
CAPS=[240,300,300,300,300]


def held(frame,goals,position):
    feedback=frame.get('feedback') or []
    guard(frame.get('goals')==frame.get('raw_goals')==goals and frame.get('torque_on')==frame.get('locked')==[1]*5
          and frame.get('actual_caps')==CAPS and len(frame['ticks'])==len(feedback)==5
          and all(abs(p-q)<=2 for p,q in zip(frame['ticks'],position))
          and all(len(r)==6 and r[0]==g and not r[1] and not any(r[4:]) for r,g in zip(feedback,goals))
          and len(frame['temps'])==len(frame['load'])==len(frame['volts'])==5
          and 0<min(frame['temps'])<=max(frame['temps'])<38 and 5<=min(frame['volts'])<=max(frame['volts'])<=5.9
          and all(0<=v<=cap for v,cap in zip(frame['load'],(140,180,270,180,140))),
          '退限持位的五轴位置、目标、扭矩、上限或反馈已变化')


def evidence(h,receipt,directory=None):
    seq=h.get('seq')
    guard(type(seq) is int and seq>0 and h.get('phase')=='fault_hold' and h.get('mode')=='pause' and
          h.get('controller')=='cold-start4' and h.get('feedback_valid') and h.get('active') and
          h.get('five_only') and h.get('ids')==[1,2,3,4,5] and h.get('reason')==REASON and
          h.get('cold_origin')==h['session']==receipt.get('session') and receipt.get('error')==REASON,
          '原正式起身的停止原因或监测状态不符')
    directory=directory if directory is not None else BASE/'offline/v4/records'
    data=(directory/f'start4-{seq}.jsonl').read_bytes()
    rows=[json.loads(line) for line in data.splitlines()]
    guard(len(rows)>=4,'缺少退限记录')
    hot,normal,review,stop=rows[-4:]
    d=review.get('voltage_review') or {}
    before,after=d.get('trigger') or {},d.get('confirmation') or {}
    goals=stop['raw_goals']
    ticks=stop['ticks']
    guard([r.get('phase') for r in (hot,normal,review,stop)]==['inward','inward','recheck','fault_hold']
          and all(r.get('pid')==h['pid'] and r.get('seq')==seq and r.get('moves')==h['moves'] for r in rows[-4:])
          and stop['reason']==d.get('error')==REASON and d.get('result')=='stopped' and d.get('axes')==[5]
          and 0<after['at']-before['at']<.2 and 4.5<=before['volts'][4]<5
          and all(5<=v<=5.9 for v in before['volts'][:4])
          and all(before[k]==hot[k] and after[k]==normal[k] for k in ('volts','feedback','ticks','raw_goals'))
          and all(before[k]==after[k] for k in ('ticks','goals','raw_goals','locked','actual_caps','torque_on'))
          and before['ticks']==ticks and before['goals']==goals and before['torque_on']==before['locked']==[1]*5
          and before['actual_caps']==CAPS and len(before['feedback'])==5
          and all(r[0]==g and not r[1] and not r[4] and r[5]==int(k==2)
                  for k,(r,g) in enumerate(zip(before['feedback'],goals))),
          '原始读数没有证实肘部到位标志从1变0')
    short=d.get('short') or []
    guard(classify([r.get('values') for r in short])=='recovered' and
          all(before['at']<=r['start']<=r['at']<=after['at'] for r in short),'缺少恢复正常的三次独立短读')
    for frame in (normal,review,stop,h):held(frame,goals,ticks)
    inward=[r for r in rows if r['phase']=='inward']
    off=[r for r in inward if r['torque_on']==r['raw_goals']==[0]*5]
    guard(off and inward[-2]==hot and inward[-1]==normal and
          all(min(r['volts'])>=5 for r in inward[:-2]),'退限中存在其他电压异常或缺少初始读数')
    # Every axis is enabled once and remains enabled throughout the sweep.
    for a,b in zip(inward,inward[1:]):
        guard(all(x<=y for x,y in zip(a['torque_on'],b['torque_on'])),'退限期间舵机扭矩曾关闭')
    return dict(seq=seq,session=h['session'],pid=h['pid'],ticks=ticks,goals=goals,
                start=off[-1]['ticks'],moves=h['moves'],receipt=receipt,sha256=hashlib.sha256(data).hexdigest())


def single_wrist5_low(rows):
    from lamp_arm import WRIST5_LOW_ALARM_RAW
    return len(rows)==3 and all(len(r)==4 and WRIST5_LOW_ALARM_RAW<r[0]*10<=59 and
                                0<r[1]<38 and not r[2] and not r[3] for r in rows) and sum(r[0]<5 for r in rows)==1


def single_wrist4_low(rows):
    """Only a single in-band voltage dip in an otherwise quiet pitch wrist."""
    return (len(rows)==3 and all(len(r)==4 and 4.5<=r[0]<=5.9 and 0<r[1]<38
                                and r[2:]==[0,0] for r in rows) and sum(r[0]<5 for r in rows)==1)


def review_held_wrist5(fd,frame,check,clock):
    """Read the same wrist independently, keeping the original long and all short packets."""
    from powerwatch4 import read_exact
    from witness_direct4 import short_group
    raw=bytes.fromhex(frame['wrist5_payload'])
    guard(len(raw)==31 and raw[0]==raw[15]==1 and raw[22]/10==frame['volts'][4] and
          raw[23]==frame['temps'][4] and 0<raw[23]<38 and not any(raw[25:27]) and
          int.from_bytes(raw[2:4],'little')==int.from_bytes(raw[27:29],'little')==frame['raw_goals'][4],
          '5号原始触发帧与固定目标不符')
    groups=frame['paired_wrist5_short_frames']=[]
    for attempt in range(2):
        group=short_group(fd,5,check,clock,read_exact)
        groups.append(group)
        check()
        values=[r.get('values') for r in group]
        result=classify(values)
        if result=='recovered':return
        guard(attempt==0 and result=='repeat_low' and single_wrist5_low(values),
              f'5号独立组三读未恢复 {result}')


def qualify_fresh_wrist4(fd,source,check,publish,clock,snapshot,reread,verify,initial=None,review=None):
    """Start a new stationary observation after a prior independent group actually failed."""
    from rise_entry4 import reviewed_wrist_axis,stable_held_sample
    first=None
    anchor=None
    previous=None
    count=0
    paired=bool(source.get('pair_handoff_review'))
    duration,min_groups=(4.,12) if paired else (8.,24)
    label='肩腕接管复核失败' if paired else '4号重新复核失败'
    support_only=paired and source.get('assist_support_temperature_verified') is True and source.get('assist_next') is True
    prior_thermal=source.get('neutral_thermal_retry')
    wrist4_short_reviewed=False
    warmest=0
    initial_temp=None
    started=clock.monotonic()
    deadline=started+13. if paired else None
    # Before ownership transfer the same sampler may already have seen a low.
    # Review that exact payload, without counting a pre-transfer normal sample.
    pending=initial if paired and initial is not None and min(initial['volts'])<5 else None

    def reviewed_and_restarted(candidate):
        nonlocal first,previous,count,anchor,initial_temp,warmest
        if not paired or reviewed_wrist_axis(candidate['volts'],True)!=5:return False
        if review is None:
            from rise_resume4 import verify_rise_hold
            verify_rise_hold(candidate,source,review_wrist=True)
        else:review(candidate,source)
        if anchor is None:anchor=candidate['ticks'][:]
        guard(stable_held_sample(candidate['ticks'],anchor,source),'固定包姿势改变')
        if support_only:
            if initial_temp is None:initial_temp=candidate['temps'][2]
            guard(abs(candidate['temps'][2]-initial_temp)<=1,'固定肘部温度变化超出原减载范围')
            warmest=max(warmest,candidate['temps'][2])
        check()
        review_held_wrist5(fd,candidate,check,clock)
        fresh=candidate['paired_wrist5_confirmation']=dict(snapshot(fd))
        check()
        guard(all(5<=v<=5.9 for v in fresh['volts']),'5号独立复读后五轴全帧电压未恢复')
        verify(fresh,source)
        guard(stable_held_sample(fresh['ticks'],anchor,source),'独立复读后的全帧位置改变')
        if support_only:
            guard(abs(fresh['temps'][2]-candidate['temps'][2])<=1 and
                  abs(fresh['temps'][2]-initial_temp)<=1,'固定肘部温度变化超出原减载范围')
            warmest=max(warmest,fresh['temps'][2])
        guard(clock.monotonic()<=deadline,'肩腕接管连续复核超时')
        first=previous=None
        count=0
        candidate.update(fresh_wrist4_seconds=0.,fresh_wrist4_rounds=0)
        return True

    while True:
        check()
        try:
            frame=pending if pending is not None else snapshot(fd)
            pending=None
        except Exception as exc:
            why=f'{label}，无法读取新的五轴完整帧，{exc}'
            if initial is not None:
                publish(dict(initial,fresh_wrist4_read_error=str(exc),fresh_wrist4_source=source['seq']),'recheck',why)
            raise RuntimeError(why) from exc
        initial=frame
        frame['fresh_wrist4_source']=source['seq']
        if source.get('neutral_wrist_precheck'):frame['neutral_wrist_precheck']=source['neutral_wrist_precheck']
        if prior_thermal:frame['neutral_thermal_retry']=prior_thermal
        if paired:frame['pair_handoff_origin']=source['pair_handoff_review']
        else:frame['prior_failed_wrist4']=source['fresh_wrist4_review']
        try:
            guard(deadline is None or clock.monotonic()<=deadline,'肩腕接管连续复核超时')
            if reviewed_and_restarted(frame):
                publish(frame,'recheck')
                continue
            guard(all(5<=v<=5.9 for v in frame['volts']),'五轴完整电压读数异常')
            verify(frame,source)
            if anchor is None:anchor=frame['ticks'][:]
            guard(stable_held_sample(frame['ticks'],anchor,source),'固定包姿势改变')
            short=frame['fresh_wrist4_samples']=reread(fd,4)
            check()
            if single_wrist4_low(short):
                guard(not wrist4_short_reviewed,'4号独立复核期间再次出现低电压')
                wrist4_short_reviewed=True
                extra=frame['wrist4_short_confirmation']=reread(fd,4)
                check()
                guard(classify(extra)=='recovered','4号短帧低电压后的独立组三读未恢复')
                first=previous=None
                count=0
                frame.update(fresh_wrist4_seconds=0.,fresh_wrist4_rounds=0)
                publish(frame,'recheck')
                clock.sleep(.10)
                continue
            guard(len(short)==3 and all(len(r)==4 and 5<=r[0]<=5.9 and 0<r[1]<38 and r[2:]==[0,0]
                  for r in short),'4号独立组三读未全部恢复')
            if paired:
                frame['pair_handoff_short']={4:short}
                for axis in (2,5):
                    group=frame['pair_handoff_short'][axis]=reread(fd,axis)
                    check()
                    guard(len(group)==3 and all(len(r)==4 and 5<=r[0]<=5.9 and 0<r[1]<38 and r[2:]==[0,0]
                          for r in group),f'{axis}号独立组三读未全部恢复')
            elbow=frame['elbow_short_review']=reread(fd,3)
            check()
            ceiling=50 if support_only else 47
            guard(len(elbow)==3 and 0<frame['temps'][2]<ceiling and all(len(r)==4 and 5<=r[0]<=5.9 and 0<r[1]<ceiling and
                  abs(r[1]-frame['temps'][2])<=1 and r[2:]==[0,0] for r in elbow),'肘部独立组三读未恢复')
            readings=[frame['temps'][2],*[s[1] for s in elbow]]
            if initial_temp is None:initial_temp=frame['temps'][2]
            guard(not support_only or max(readings)-min(readings)<=1 and
                  all(abs(t-initial_temp)<=1 for t in readings),'固定肘部温度变化超出原减载范围')
            warmest=max(warmest,*readings)
            now=clock.monotonic()
            if first is None:first=now
            guard(previous is None or 0<now-previous<=.85,'采样间隔过长')
            previous=now
            count+=1
            frame.update(fresh_wrist4_seconds=now-first,fresh_wrist4_rounds=count)
            if now-first>=duration and count>=min_groups:
                check()
                final=dict(snapshot(fd))
                frame['fresh_wrist4_final']=final
                if reviewed_and_restarted(final):
                    publish(frame,'recheck')
                    continue
                guard(all(5<=v<=5.9 for v in final['volts']),'最终五轴电压异常')
                verify(final,source)
                guard(stable_held_sample(final['ticks'],anchor,source),'最终姿势改变')
                if support_only:
                    guard(abs(final['temps'][2]-initial_temp)<=1 and 0<final['temps'][2]<50,'固定肘部最终温度变化')
                restore_only=bool(support_only and (max(warmest,final['temps'][2])>47 or
                                  final['temps'][2]>=47 and final['temps'][2]>initial_temp))
                guard(deadline is None or clock.monotonic()<=deadline,'肩腕接管连续复核超时')
                frame['support_retrace_only']=restore_only
                publish(frame,'recheck')
                return dict(final,fresh_wrist4_seconds=now-first,fresh_wrist4_rounds=count,
                            fresh_wrist4_source=source['seq'],pair_handoff_passed=paired,support_retrace_only=restore_only)
        except Exception as exc:
            why=f'{label}，{exc}'
            publish(frame,'recheck',why)
            if (source.get('assist_neutral_shoulder') and support_only and not prior_thermal and count>=1 and
                str(exc) in ('肘部独立组三读未恢复','固定肘部温度变化超出原减载范围')):
                short=frame.get('elbow_short_review') or []
                t=frame['temps'][2]
                if (0<t<50 and abs(t-initial_temp)<=1 and len(short)==3 and
                    all(len(row)==4 and 5<=row[0]<=5.9 and 0<row[1]<50 and row[2:]==[0,0] for row in short) and
                    sorted(abs(row[1]-t) for row in short) in ([0,0,2],[0,1,2],[1,1,2])):
                    prior_thermal=dict(seq=source['seq'],raw=short,temps=frame['temps'][:])
                    first=previous=initial_temp=None
                    count=warmest=0
                    clock.sleep(.10)
                    continue
            raise RuntimeError(why) from exc
        publish(frame,'recheck')
        clock.sleep(.10)


def qualify(fd,source,check,publish,clock,snapshot,reread,verify=None,*,initial=None,review=None):
    from rise_entry4 import stable_held_sample
    if source.get('fresh_wrist4_review') or source.get('pair_handoff_review'):
        return qualify_fresh_wrist4(fd,source,check,publish,clock,snapshot,reread,verify,initial,review)
    if verify is None:
        from cold4 import verify_resume_source
        def verify(frame,src):
            held(frame,src['goals'],src['ticks'])
            verify_resume_source(frame,src['start'])
    start=clock.monotonic()
    last=start
    count=0
    anchor=None
    while True:
        check()
        frame=initial if initial is not None else snapshot(fd)
        initial=None
        frame['rereads']={}
        try:
            low=review is not None and min(frame['volts'])<5
            if low:review(frame,source)
            else:verify(frame,source)
            if anchor is None:anchor=frame['ticks'][:]
            guard(stable_held_sample(frame['ticks'],anchor,source),'退限接管时位置未稳定')
            for axis in (4,5):
                check()
                replies=frame['rereads'][axis]=reread(fd,axis)
                result=classify(replies)
                if source.get('assist_elbow') and axis==5 and result=='repeat_low' and single_wrist5_low(replies):
                    check()
                    second=frame['additional_wrist5']=reread(fd,axis)
                    result=classify(second)
                    check()
                    guard(result=='recovered',f'5 号追加独立复读 {result} {second}')
                guard(result=='recovered',f'{axis} 号独立复读 {result} {replies}')
            if low:
                check()
                fresh=frame['confirmation']=snapshot(fd)
                verify(fresh,source)
                guard(stable_held_sample(fresh['ticks'],anchor,source),'独立复读后的全帧位置改变')
            now=clock.monotonic()
            guard(now-last<=.8 and now-start<=7,'退限接管复测超时')
            last=now
        except Exception as exc:
            publish(frame,'recheck',str(exc))
            raise
        count+=1
        publish(frame,'recheck',resume_seq=source['seq'],rounds=count)
        if now-start>=4 and count>=12:
            check()
            frame=frame['confirmation'] if low else snapshot(fd)
            if review is not None and min(frame['volts'])<5:
                initial=frame
                continue
            verify(frame,source)
            guard(stable_held_sample(frame['ticks'],anchor,source),'退限接管前最后一帧位置改变')
            return frame
        clock.sleep(.10)
