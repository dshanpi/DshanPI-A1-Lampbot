"""Shift the lamp head on wrist pitch, then observe one supported shoulder stroke."""
import time
from statistics import median

from lamp_arm import guard
from optical_shoulder4 import RESOLVED_TRAVEL, capture_while_held, quiet
from powerwatch4 import read_exact
from servo import sync_positions, word
from support_rebalance4 import read_frame
from trajectory4 import ramp
from watch_shoulder4 import SUPPORT


def relieve(fd,check,publish,frame,source):
    """Undo only the acknowledged shoulder offsets while keeping the pitch support."""
    proof=source['relieve_pitch']
    q=proof['held_goals'][:]
    end=proof['end_goals']
    packets=proof['packets']
    guard(q==frame['goals']==frame['raw_goals']==[2037,1725,2195,3089,2588] and
          end==[2037,1739,2195,3089,2588] and packets==list(range(1739,1724,-1)) and
          proof['trigger_current']==34 and len(proof['ticks'])==5 and
          max(abs(x-y) for x,y in zip(frame['ticks'],proof['ticks']))<=2,
          '肩部回撤与原记录的五轴支撑或包链不符')
    start=frame['ticks'][:]
    guard(1755<=start[1]<=1759 and abs(start[2]-2227)<=2 and abs(start[3]-3098)<=2,
          '肩部回撤支点已变化')
    result=dict(restored=False, source_seq=proof['seq'],entry_goals=q[:],entry_ticks=start,
                confirmed_packets=[],current_review=[])

    def scan(phase, *, independent=False):
        h=read_frame(fd,check,publish,q,independent_axes=(2,3,4,5) if independent else (),
                     active=True,require_quiet=False)
        current=h['feedback'][1][3]&32767
        publish(dict(h,shoulder_relief=result),phase)
        guard(h['torque_on']==h['locked']==[1]*5 and h['raw_goals']==h['goals']==q and
              all(not row[4] and row[5] in (0,1) for row in h['feedback']) and
              all(abs(h['ticks'][i]-start[i])<=limit for i,limit in ((0,2),(1,4),(2,3),(3,3),(4,2))) and
              abs(h['ticks'][1]-q[1])<=34 and h['load'][1]<=272 and
              h['load'][2]<=frame['load'][2]+32 and h['load'][3]<=frame['load'][3]+32,
              '肩部回撤承重、扭矩或邻轴反馈变化')
        if phase!='pitch_relief_preflight':
            guard(current<=32,'肩部回撤期间原始电流再次超界')
        return h

    def stationary(phase, dwell):
        # Require continuous quiet, independent register 69 current replies
        # and full five-axis readbacks on the same goal, including the final
        # packet. A disputed reading clears the observation window.
        deadline=time.monotonic()+8.
        anchor=None
        samples=[]
        while time.monotonic()<deadline:
            h=scan(phase,independent=anchor is None or len(samples)>=5)
            check()
            raw=read_exact(fd,2,69,2)
            check()
            direct=word(raw)&32767
            full=h['feedback'][1][3]&32767
            now=time.monotonic()
            result['current_review'].append(dict(target=q[1],at=now,full=full,raw=list(raw),current=direct))
            if phase!='pitch_relief_preflight':guard(direct<=32,'回撤终点肩部独立电流仍超界')
            if quiet(h,q) and max(full,direct)<=32 and (anchor is None or
                    max(abs(p-e) for p,e in zip(anchor,h['ticks']))<=1):
                if anchor is None:
                    anchor=h['ticks'][:]
                    began=now
                samples.append(direct)
                if len(samples)>=6 and now-began>=dwell and max(samples)-min(samples)<=6:
                    return h
                if max(samples)-min(samples)>6:
                    anchor=None;samples.clear()
            else:
                anchor=None;samples.clear()
            time.sleep(.055)
        raise RuntimeError('肩部独立电流或五轴实位未形成连续稳定读数，保持现有目标')

    before=stationary('pitch_relief_preflight',1.2)
    result['before_load']=before['load'][:]
    result['before_current']=before['feedback'][1][3]&32767
    began=time.monotonic()
    for index,target in enumerate(packets[-2::-1],1):
        while round(14*ramp((time.monotonic()-began)/2.4))<index:
            check()
            time.sleep(.035)
        h=scan('pitch_relief_retrace')
        actual=h['ticks'][1]
        guard(h['feedback'][1][0]==q[1] and target==q[1]+1 and
              abs(actual-target)<abs(actual-q[1]),'下一肩部包不能降低当前实位偏差')
        check()
        sync_positions(fd,{2:target},{2:24})
        q[1]=target
        deadline=time.monotonic()+.8
        while True:
            time.sleep(.035)
            h=scan('pitch_relief_retrace')
            if h['feedback'][1][0]==target:break
            guard(time.monotonic()<deadline,'肩部回撤包未获得内部参考回读')
        result['confirmed_packets'].append(dict(goal=target,actual=h['ticks'][1],load=h['load'][1],
                                               current=h['feedback'][1][3]&32767))
    final=stationary('pitch_relief_settle',.5)
    guard(q==end and final['load'][1]<=before['load'][1] and
          abs(final['ticks'][1]-q[1])<abs(start[1]-packets[-1]),'撤回终点未证实减小肩部偏差')
    result.update(restored=True,goals=q[:],end_ticks=final['ticks'][:],end_load=final['load'][:],
                  end_current=final['feedback'][1][3]&32767)
    publish(dict(final,shoulder_relief=result),'pitch_relief_complete')
    return final,result


def verify(fd,check,publish,frame,source):
    import optic_witness4 as optics
    prior=source['pitch_assisted_shoulder']
    q=SUPPORT[:]
    guard(prior['goals']==frame['goals']==frame['raw_goals']==q and
          max(abs(x-y) for x,y in zip(frame['ticks'],prior['ticks']))<=2 and
          prior['minimum_shoulder_goal']<=1727 and prior['peak_shoulder_current']>=29,
          '肩腕联动缺少已复核的原始肩部试验')
    start=frame['ticks'][:]
    load=frame['load'][:]
    guard(1755<=start[1]<=1759 and 2225<=start[2]<=2229 and abs(start[3]-3146)<=2,
          '肩腕联动支撑姿势已变化')
    receipt=dict(kind='supported_inward',method='pitch_assisted',verified=False,encoder_ok=False,
                 entry_ticks=start,entry_goals=q[:],current_reviews=[])
    shoulder_packets=[q[1]]
    phase='pitch_assist_entry'

    def scan(independent=False):
        f=read_frame(fd,check,publish,q,independent_axes=(2,3,4,5) if independent else (),
                     active=True,require_quiet=False)
        p,effort=f['ticks'],f['load']
        publish(dict(f,pitch_assisted_shoulder=receipt),phase)
        guard(all(r[5] in (0,1) for r in f['feedback']) and
              abs(p[0]-start[0])<=2 and abs(p[4]-start[4])<=2 and start[2]-3<=p[2]<=start[2]+2 and
              start[1]-12<=p[1]<=start[1]+2 and abs(q[1]-p[1])<=34 and
              abs(q[3]-p[3])<=16 and 3094<=p[3]<=start[3]+2 and
              effort[1]<=272 and effort[2]<=load[2]+32 and effort[3]<=144 and
              (f['feedback'][1][3]&32767)<=32 and (f['feedback'][3][3]&32767)<=12,
              '肩腕联动承重、位置或电流变化')
        return f

    def settled():
        deadline=time.monotonic()+2.5
        rows=[]
        while time.monotonic()<deadline:
            f=scan()
            rows=(rows+[f])[-3:] if quiet(f,q) else []
            if len(rows)==3 and all(max(col)-min(col)<=1 for col in zip(*(r['ticks'] for r in rows))):
                f=scan(True)
                if quiet(f,q) and max(abs(a-b) for a,b in zip(rows[-1]['ticks'],f['ticks']))<=1:
                    return f
                rows.clear()
            time.sleep(.045)
        raise RuntimeError('肩腕联动原位复读未停稳')

    def sample_at_rest():
        rows=[]
        for _ in range(5):
            h=settled()
            rows.append(dict(ticks=h['ticks'][:],load=h['load'][1:4],
                             current=[r[3]&32767 for r in h['feedback'][1:4]]))
        return h,rows

    def move(axis,target):
        old=q[axis-1]
        guard(axis in (2,4) and abs(target-old)==1 and
              (1724<=target<=1739 if axis==2 else 3088<=target<=3146), '联动包超出已实测行程')
        check()
        sync_positions(fd,{axis:target},{axis:24 if axis==2 else 34})
        q[axis-1]=target
        deadline=time.monotonic()+.8
        while time.monotonic()<deadline:
            time.sleep(.025)
            f=scan()
            if f['feedback'][axis-1][0]==target:
                if axis==2 and target<old:shoulder_packets.append(target)
                return f
        raise RuntimeError('肩腕联动目标未获内部参考回读')

    def imaging(capture):
        anchor=settled()['ticks']
        def held():
            f=scan()
            guard(max(abs(a-b) for a,b in zip(f['ticks'],anchor))<=1,'肩腕相机采集期间实位变化')
        value=capture_while_held(capture,check,held)
        latest=settled()
        guard(max(abs(a-b) for a,b in zip(latest['ticks'],anchor))<=1,'肩腕相机采集后实位变化')
        return latest,value

    def finish(h,reason):
        receipt.update(goals=q[:],end_ticks=h['ticks'][:],reason=reason)
        publish(dict(h,pitch_assisted_shoulder=receipt),'pitch_assist_result')
        return h,receipt

    def withdraw(reason):
        nonlocal phase
        phase='pitch_assist_shoulder_retrace'
        h=settled()
        receipt['before_retrace']=dict(ticks=h['ticks'][:],load=h['load'][:],target=q[1])
        targets=shoulder_packets[-2::-1]
        began=time.monotonic()
        for index,target in enumerate(targets,1):
            while round(len(targets)*ramp((time.monotonic()-began)/1.8))<index:
                check()
                time.sleep(.035)
            guard(abs(h['ticks'][1]-target)<=abs(h['ticks'][1]-q[1]),
                  '撤回肩部附加偏差会拉紧关节')
            h=move(2,target)
        h=settled()
        receipt['restored_shoulder']=q[1]==SUPPORT[1]
        receipt['after_retrace']=dict(ticks=h['ticks'][:],load=h['load'][:],target=q[1])
        return finish(h,reason)

    initial,original=sample_at_rest()
    receipt['before_pitch']=original
    phase='pitch_assist_wrist'
    started=time.monotonic()
    h=initial
    while q[3]>3088 and h['ticks'][3]>3099:
        due=3146-round(58*ramp((time.monotonic()-started)/4.))
        if due<q[3]:
            h=move(4,q[3]-1)
        else:
            time.sleep(.03)
            h=scan()
        guard(abs(h['ticks'][1]-start[1])<=3 and h['load'][1]<=load[1]+32,
              '固定肩肘时支撑发生变化')
    wrist,after=sample_at_rest()
    receipt['after_pitch']=after
    receipt['drive_change']={k:[median(x[k][i] for x in after)-median(x[k][i] for x in original)
                                for i in range(3)] for k in ('load','current')}
    if not (abs(wrist['ticks'][3]-3097)<=2 and 3088<=q[3]<=3100):
        return finish(wrist,'腕部未到实测减载位')
    phase='pitch_assist_baseline'
    before,(ref,quality)=imaging(optics.baseline)
    receipt.update(start_goals=q[:],start_ticks=before['ticks'][:],baseline=quality)
    publish(dict(before,pitch_assisted_shoulder=receipt),phase)
    if not quality.get('ok'):return finish(before,'新腕位的静止背景无法核实')

    phase='pitch_assist_shoulder'
    h=before
    started=time.monotonic()
    while q[1]>1724 and before['ticks'][1]-h['ticks'][1]<RESOLVED_TRAVEL:
        if (h['feedback'][1][3]&32767)>28 or h['load'][1]>264:
            # Retain this exact packet while reading register 69 directly.
            # Neither a single sample of 31 nor the position echo is evidence
            # of breakaway. Record the independent raw current and encoder.
            observed=[]
            for _ in range(3):
                check()
                raw=read_exact(fd,2,69,2)
                check()
                value=word(raw)&32767
                observed.append(dict(raw=list(raw),current=value))
                receipt['last_current_review']=observed
                guard(value<=32,'肩部独立原始电流超出历史实测上界')
                time.sleep(.055)
                h=scan()
                observed[-1].update(position=h['ticks'][1],duty=h['load'][1])
            receipt['current_reviews'].append(dict(target=q[1],samples=observed))
            if before['ticks'][1]-h['ticks'][1]>=RESOLVED_TRAVEL:break
            if (median(v['current'] for v in observed)>28 or observed[-1]['current']>28 or
                    h['load'][1]>264):
                return withdraw('肩部独立复读持续有负载，恢复原肩支点')
        if (h['ticks'][1]-(q[1]-1)>32 or
                q[1]<=1726 and (h['load'][1]>256 or (h['feedback'][1][3]&32767)>27)):
            break
        due=1739-round(15*ramp((time.monotonic()-started)/2.2))
        if due<q[1]:
            h=move(2,q[1]-1)
        else:
            time.sleep(.03)
            h=scan()
    def observe():
        try:return optics.observe('supported shoulder inward')
        except (OSError,RuntimeError,ValueError) as exc:
            receipt['image_error']=str(exc)
            return None
    final,image=imaging(observe)
    travel=before['ticks'][1]-final['ticks'][1]
    isolated=sum(abs(final['ticks'][i]-before['ticks'][i]) for i in (0,2,3,4))<=1
    receipt.update(inward_travel=travel,encoder_ok=isolated and RESOLVED_TRAVEL<=travel<=12,
                   optical=optics.inward_evidence(ref,image,quality) if image is not None else
                   dict(ok=False,reason=receipt.get('image_error')))
    h=settled()
    receipt['verified']=bool(receipt['encoder_ok'] and receipt['optical']['ok'] and
                             max(abs(a-b) for a,b in zip(final['ticks'],h['ticks']))<=1)
    if not receipt['verified']:return withdraw('未测得一致的肩部和图像位移，恢复原肩支点')
    return finish(h,'肩部实际内收，腕部和肘部保持')
