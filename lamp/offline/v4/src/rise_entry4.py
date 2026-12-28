"""Identify the interrupted lifting segment and recheck its physical hold."""
import hashlib
import json
from pathlib import Path

from lamp_arm import BASE,WRIST5_LOW_ALARM_RAW,guard
from observe_held import classify

REASON='unconfirmed voltage'
STALL='stalled raising'
LAG='elbow did not catch up'
WRIST_PAUSE='loaded elbow stationary after recheck'
WRIST_WINDOW='unstable during recheck'
RECURRING='recurring voltage'
ELBOW_HOLD_FAULT='肘部持位期间电压、温度或负载异常'
KNOWN_HELD_STOPS=('肩腕减载期间肘温或负载未改善','elbow did not catch up at the verified shoulder/wrist support')
PAIR_WARM_ENTRY='肩腕接管复核失败，肘部独立组三读未恢复'
PAIR_SUPPLY_ENTRY='肩腕接管复核失败，五轴完整电压读数异常'
NEUTRAL_UNUSED='neutral shoulder review held; no movement issued'
SPLICE_BASELINE='assisted elbow did not close the measured gap and unload'
COOL_TIMEOUT='elbow thermal hold did not cool'


def temperature_trip(reason):
    return isinstance(reason,str) and reason.startswith("('承重肘部温度变化待复核', ")


def wrist4_failed_group(reason):
    from ast import literal_eval
    if not isinstance(reason,str) or not reason.startswith("('复读仍异常', 4,"):return None
    try:
        tag,axis,samples=literal_eval(reason)
        if (tag=='复读仍异常' and axis==4 and len(samples)==3 and 0<samples[0][0]<samples[1][0]<samples[2][0]<=200
                and all(len(r)==5 and 4.5<=r[1]<=5.9 and 0<r[2]<38 and r[3:]==[0,0] for r in samples)
                and sum(r[1]<5 for r in samples)==1):
            return samples
    except (SyntaxError,ValueError,TypeError,IndexError):pass
    return None


def held_relief(h,starting_position,goal,starting_load):
    from scene4 import elbow_relief_confirmed
    p,L=h['ticks'][2],h['load'][2]
    return elbow_relief_confirmed(starting_position-p,p-goal,starting_load-L,L)


def require_lag_recovery(h,source):
    """Require encoder catch-up AND unload at unchanged targets after a stall."""
    if source.get('assist_direct_path'):
        base=source.get('assist_wait_receipt')
        guard(h['goals']==source['goals'] and -2<=h['ticks'][2]-h['goals'][2]<55 and
              h['ticks'][2]<=source['ticks'][2]+2 and h['load'][2]<416 and
              (base or h['load'][2]<=source['recheck_load']+8),'腕复读后肘部承重或位置发生变化')
        if base:
            guard(held_relief(h,base['ticks'][2],h['goals'][2],base['load']),'原机械等待尚未解除')
        restored=source.get('restored_wait')
        if restored:
            guard(held_relief(h,restored['ticks'][2],h['goals'][2],restored['load']) and
                  0<h['temps'][2]<47 and len(h['feedback'])==5 and
                  h['load']==[f[2]&1023 for f in h['feedback']],'撤回后原位尚未同时追近、减载并冷却')
        if source.get('assist_startup_relief'):
            proof=source['assist_startup_relief']
            guard(h['ticks'][2]<=proof['position']+1 and 0<=h['ticks'][2]-h['goals'][2]<52 and
                  h['load'][2]<416 and (source.get('assist_progress_state') or h['load'][2]<=proof['load']+64)
                  and 0<h['temps'][2]<47,
                  '已减载起步的肘部位置、负载或温度发生变化')
        return
    if source.get('assist_recovered'):
        rec=source['assist_recovered']
        guard(h['goals']==rec['goals'] and held_relief(h,rec['initial_ticks'][2],rec['goals'][2],rec['initial_load'][2]),
              '已确认的肘部减载状态已改变')
        if source.get('assist_known_recovered'):
            prior=source['assist_known_initial']
            guard(0<h['temps'][2]<47 and held_relief(h,prior['position'],rec['goals'][2],prior['load']),
                  '相邻支点的独立温度或减载复核不通过')
        return
    if source.get('assist_next'):return  # shoulder/wrist positioning only
    if source.get('stop_reason')!=STALL:return
    goal=source['goals'][2]
    guard(h['goals']==source['goals'] and h.get('raw_goals',h['goals'])==source['goals']
          and held_relief(h,source['ticks'][2],goal,source['stall_load']),
          '肘部尚未在原目标上追近并卸载，保持当前目标')


def reviewed_wrist_axis(volts,assist_elbow=False):
    if len(volts)!=5 or max(volts)>5.9:return None
    low=[i for i,v in enumerate(volts,1) if v<5]
    if low==[5] and WRIST5_LOW_ALARM_RAW<volts[4]*10:return 5
    if assist_elbow and low==[4] and 4.5<=volts[3]:return 4
    return None


def held_packet_position(ticks,source):
    q=source['goals']
    post=source['ticks']
    trigger=source.get('trigger_ticks',post)
    witness=source.get('support_witness')
    margins=(4,6,2,5,4) if witness else (2,)*5
    if not len(ticks)==len(q)==len(post)==len(trigger)==5:return False
    if witness and (len(witness)!=5 or not (source.get('assist_direct_path') and source.get('assist_wait_receipt')
                    or source.get('assist_known_recovered') and source.get('assist_recovered'))
                    or any(abs(ticks[i]-witness[i])>2 for i in (0,1,3,4))):
        return False
    return all(min(a,b,g)-margin<=v<=max(a,b,g)+margin for a,b,g,margin,v in zip(post,trigger,q,margins,ticks))


def stable_held_sample(ticks,anchor,source,default=1):
    margins=(2,2,1,2,2) if source.get('support_witness') else (default,)*5
    return len(ticks)==len(anchor)==5 and all(abs(v-p)<=m for v,p,m in zip(ticks,anchor,margins))


def display_hold(h,source):
    controller=source.get('controller','V4')
    guard(h.get('controller')==controller and h.get('phase')==source.get('stop_phase','fault_hold') and h.get('reason')==source.get('stop_reason',REASON)
          and h.get('mode')=='pause' and h.get('seq')==source['seq'] and h.get('pid')==source['pid']
          and h.get('session')==source['session'] and h.get('cold_origin')==source['owner_session']
          and h.get('five_only') and h.get('ids')==[1,2,3,4,5] and (controller=='cold-start4' or h.get('stock_verified'))
          and h.get('goals')==source['goals']
          and h.get('moves')==source['moves'] and len(h.get('ticks',[]))==5
          and held_packet_position(h['ticks'],source),
          'V4 停位与上次记录不符')
    if h.get('active'):
        require_lag_recovery(h,source)
        guard(h.get('feedback_valid') and h.get('torque_on')==[1]*5 and h.get('actual_caps')==[1000]*5
              and all(len(f)==6 and f[0]==q and not f[1] and not any(f[4:]) for f,q in zip(h['feedback'],source['goals']))
              and len(h['feedback'])==len(h['volts'])==5 and (all(5<=v<=5.9 for v in h['volts'])
                  or reviewed_wrist_axis(h['volts'],source.get('assist_elbow'))),
              'V4 当前停位没有完整稳定的反馈')
    else:
        # owner4 publishes exactly this shutdown acknowledgement in finally.
        guard(h.get('active') is False and h.get('feedback_valid') is False and h.get('torque_on')==[],
              '旧 V4 退出状态不符')


def verify_archive(source,directory=None):
    path=Path(directory or BASE/'offline/v4/records')/source['artifact']
    guard(path.name==source['artifact'] and path.name.startswith(('show-','start4-')) and
          hashlib.sha256(path.read_bytes()).hexdigest()==source['sha256'],'原抬头轨迹在交接期间发生变化')


def confirmed_anomaly(a,*,paired=False):
    group=a.get('samples') or []
    axis=a.get('id')
    raw=a.get('trigger_payload') or []
    borderline=(axis==4 and a.get('volts')==4.9 and len(raw)==31 and raw[22]==49 and not any(raw[25:27]))
    return (type(a.get('volts')) in (float,int) and
            (axis==5 and WRIST5_LOW_ALARM_RAW<a['volts']*10<50 or paired and axis==4 and
             (4.5<=a['volts']<4.9 or borderline))
            and a.get('state')==0 and len(group)==3 and all(len(r)==5 for r in group)
            and 0<group[0][0]<group[1][0]<group[2][0]<=200 and classify([r[1:] for r in group])=='recovered')


def continued_evidence(h,request,receipt,legacy_cleanup,directory,assist_elbow=False,assist_shoulder=False,watch_shoulder=False,shoulder_observed=False,optical_shoulder=False,relieve_pitch=False):
    from rebalance_entry4 import LATE_ELBOW,RECOVERABLE,OPTICAL_OUTER_STOP,PITCH_LOADED,optical_retry_reason
    seq=h['seq']
    reason=h.get('reason')
    if relieve_pitch:
        guard(assist_elbow and not (watch_shoulder or optical_shoulder or shoulder_observed or assist_shoulder) and
              reason==PITCH_LOADED and h['phase']=='fault_hold','缺少肩腕联动原包的受阻记录')
    if watch_shoulder:
        guard(assist_elbow and not assist_shoulder and h.get('phase')=='fault_hold'
              and not (shoulder_observed and optical_shoulder)
              and (reason==('ID 4 repeated low supply' if shoulder_observed or optical_shoulder else LATE_ELBOW)
                   or optical_shoulder and (optical_retry_reason(reason) or reason==OPTICAL_OUTER_STOP)),
              '现场肩部观察需要已完成减偏差的肘部持位')
    if h.get('phase')=='support_restored':
        guard(assist_elbow and not reason and h.get('active') and h.get('feedback_valid') and
              request.get('cmd')=='cold-start4' and request.get('seq')==seq and
              h['session']==request.get('session')==h.get('cold_origin') and receipt and
              receipt.get('session')==h['session'] and receipt.get('seq')==seq and
              receipt.get('completed')=='support-restored' and receipt.get('goals')==h.get('goals') and
              not receipt.get('error') and not receipt.get('cleanup_stop'),'撤回持位的请求或完成回执不符')
        path=directory/f'start4-{seq}.jsonl'
        data=path.read_bytes()
        rows=[json.loads(line) for line in data.splitlines()]
        extra={'assist_shoulder':True} if assist_shoulder else {}
        return preflight_evidence(h,rows,rows[0]['source'],directory,path,data,after_pair=True,**extra)
    thermal_preflight=reason in (PAIR_WARM_ENTRY,'肩腕接管复核失败，固定肘部温度变化超出原减载范围') and h.get('moves')==0
    pending_wrist=assist_shoulder and reason==PAIR_SUPPLY_ENTRY and h.get('moves')==0
    rebalance=relieve_pitch or watch_shoulder or assist_shoulder and reason in RECOVERABLE and h.get('phase')=='fault_hold'
    guard(not assist_shoulder or rebalance or h.get('moves')==0 and (reason==NEUTRAL_UNUSED or thermal_preflight or pending_wrist),
          '肩部靠近实位试验需要已完成撤回的原位保持回执')
    thermal=assist_elbow and temperature_trip(reason)
    failed=wrist4_failed_group(reason) if assist_elbow else None
    guard(not (isinstance(reason,str) and reason.startswith('4号重新复核失败')),'本次新的4号复核已失败，保持原目标')
    guard(not (isinstance(reason,str) and reason.startswith('肩腕接管复核失败')) or
          thermal_preflight or pending_wrist,'本次肩腕接管复核未通过，保持原目标')
    expected_reason=(thermal or failed or reason in KNOWN_HELD_STOPS or reason in ('recurring voltage','axis 2 not following',SPLICE_BASELINE,STALL,LAG,COOL_TIMEOUT,WRIST_PAUSE,WRIST_WINDOW,ELBOW_HOLD_FAULT) or h.get('moves')==0) if assist_elbow else reason in (REASON,STALL)
    guard(h.get('active') and h.get('feedback_valid') and request.get('session')==h['session']==h.get('cold_origin')
          and (expected_reason or rebalance)
          and receipt and receipt.get('session')==h['session'] and receipt.get('error')==reason,
          '上次续行没有匹配的停止回执')
    if request.get('cmd')=='stop':
        known=receipt.get('cleanup_stop')
        if known is not None:guard(known==request and request.get('cleanup_of')==seq and request['seq']>seq,
                                   '上次清理后又收到停止请求')
        else:
            guard(type(legacy_cleanup) is int and request['seq']==legacy_cleanup>seq and
                  tuple(request)==('cmd','session','seq','stamp') and 0<=legacy_cleanup/1e9-receipt['at']<=1.5,
                  '无法匹配已确认的旧前台清理请求')
    else:guard(request.get('cmd')=='cold-start4' and request['seq']==seq and not receipt.get('cleanup_stop'),
               '上次续行后的请求已改变')
    path=directory/f'start4-{seq}.jsonl'
    data=path.read_bytes()
    rows=[json.loads(line) for line in data.splitlines()]
    head,tail=rows[0],rows[-1]
    origin=head.get('source') or {}
    if rebalance:
        if relieve_pitch:return preflight_evidence(h,rows,origin,directory,path,data,relieve_pitch=True)
        if watch_shoulder:
            extra={'shoulder_observed':True} if shoulder_observed else {}
            if optical_shoulder:extra['optical_shoulder']=True
            return preflight_evidence(h,rows,origin,directory,path,data,watch_shoulder=True,**extra)
        return preflight_evidence(h,rows,origin,directory,path,data,assist_shoulder=True)
    if assist_elbow and reason==NEUTRAL_UNUSED and h.get('moves')==0:
        return preflight_evidence(h,rows,origin,directory,path,data,after_pair=True,assist_shoulder=assist_shoulder)
    if assist_shoulder and (thermal_preflight or pending_wrist):
        return preflight_evidence(h,rows,origin,directory,path,data,assist_shoulder=True)
    if assist_elbow and h.get('moves')==0:
        return preflight_evidence(h,rows,origin,directory,path,data)
    if assist_elbow and (failed or reason in KNOWN_HELD_STOPS or reason in ('axis 2 not following',SPLICE_BASELINE,STALL,LAG,COOL_TIMEOUT,WRIST_PAUSE,WRIST_WINDOW,ELBOW_HOLD_FAULT) or thermal
                         or reason==RECURRING and any(r['phase']=='assist_splice' for r in rows)):
        return preflight_evidence(h,rows,origin,directory,path,data,after_pair=True)
    guard(head['phase']=='resume_source' and len(origin.get('start_goals',[]))==5 and origin['seq']<seq and
          len(origin['sha256'])==64 and tail.get('phase')=='fault_hold' and tail.get('reason')==reason and
          tail.get('seq')==seq and tail.get('source_seq')==origin['seq'] and tail.get('pid')==h['pid']
          and tail.get('feedback_valid') and tail.get('look_reached') is False and
          tail.get('goals')==tail.get('raw_goals') and tail.get('torque_on')==tail.get('locked')==[1]*5 and
          tail.get('actual_caps')==[1000]*5 and 5<=min(tail['volts'])<=max(tail['volts'])<=5.9,
          '上次续行的起止证据不符')
    rises=[r for r in rows[1:-1] if r['phase']=='rise']
    guard(rises and rises[0]['goals']==origin['goals'] and rises[-1]['goals']==tail['goals']
          and rises[-1]['moves']==tail['moves']>0 and all(r['phase'] in ('rise','recheck') and
          r.get('pid')==h['pid'] and r.get('seq')==seq and r.get('feedback_valid') and
          r.get('torque_on')==[1]*5 and r.get('actual_caps')==[1000]*5 and
          all(not f[4] for f in r['feedback']) and all(5<=v<=5.9 for v in r['volts'][:4]) and
          WRIST5_LOW_ALARM_RAW<r['volts'][4]*10<=59 for r in rows[1:-1]),
          '保持目标改变或上次续行有其他故障')
    events={r['last_anomaly']['at']:r['last_anomaly'] for r in rows[1:] if r.get('last_anomaly')}
    guard(all(confirmed_anomaly(a,paired=assist_elbow) for a in events.values()),'上次续行的独立复读有异常')
    src=dict(kind='rise',controller='cold-start4',seq=seq,owner_seq=seq,session=h['session'],owner_session=h['cold_origin'],
             pid=h['pid'],start_goals=origin['start_goals'],goals=tail['goals'],ticks=tail['ticks'],moves=tail['moves'],
             sha256=hashlib.sha256(data).hexdigest(),artifact=path.name,parent_seq=origin['seq'],
             parent_sha256=origin['sha256'],curve_time=rises[-1]['original_curve_time'],stop_reason=reason)
    if reason==STALL:
        p,q=tail['ticks'][2],tail['goals'][2]
        # Replay the signature of ElbowProgress' loaded inward stall: over
        # half a second, demand advanced without a comparable encoder change.
        onset=next((r for r in reversed(rises) if tail['at']-r['at']>=.50 and r['goals'][2]>=q+9 and
                    abs(r['ticks'][2]-p)<=1 and tail['load'][2]-r['load'][2]>=60),None)
        guard(onset and p-q>=52 and tail['load'][2]>=416 and all(len(f)==6 and not f[4] for f in tail['feedback'])
              and len(tail['feedback'])==5 and all(r['ticks'][2] in range(p-1,p+2) and r['goals'][2]>=q
              for r in rises if r['at']>=onset['at']), '原始记录未确认负载升高时发生退限滞后')
        src.update(stall_load=tail['load'][2])
        from rise_resume4 import locate_curve
        locate_curve(src)
    else:
        anomaly=tail['last_anomaly']
        scan=tail['trigger_scan']
        guard(events and scan['register']==40 and scan['complete'] and 0<=anomaly['at']-scan['at']<=.12 and
              0<=tail['at']-anomaly['at']<=.35 and set(scan['payloads'])=={'1','2','3','4','5'},
              '上次续行的长帧或独立短读不完整')
        trigger_ticks=[]
        for i,g in enumerate(tail['goals'],1):
            d=bytes.fromhex(scan['payloads'][str(i)])
            guard(len(d)==31 and d[0]==d[15]==1 and int.from_bytes(d[2:4],'little')==g and
                  int.from_bytes(d[8:10],'little')==1000 and d[25]==0 and 0<d[23]<38 and
                  (d[22]==round(anomaly['volts']*10) if i==anomaly['id'] else 50<=d[22]<=59),'触发帧有其他异常')
            trigger_ticks.append(int.from_bytes(d[16:18],'little'))
        src.update(anomaly=anomaly,trigger_ticks=trigger_ticks)
    if assist_elbow:
        # Accept the original loaded position explicitly for a shoulder/wrist
        # assist. It has not met the encoder evidence for advancing the elbow.
        guard({a['id'] for a in events.values()}=={4,5} and
              tail['ticks'][2]-tail['goals'][2]>=8 and tail['load'][2]>0,
              '缺少原腕部复读或带载肘部保持记录')
        src.update(assist_elbow=True,stall_load=tail['load'][2])
        from rise_resume4 import locate_curve
        locate_curve(src)
    display_hold(h,src)
    return src


def preflight_evidence(h,rows,origin,directory,path,data,after_pair=False,assist_shoulder=False,watch_shoulder=False,shoulder_observed=False,optical_shoulder=False,relieve_pitch=False):
    """Inherit the original assisted rise from the verifiable running owner."""
    import os
    from start4 import proc_start
    pid=h['pid']
    born=proc_start(pid)
    args=Path(f'/proc/{pid}/cmdline').read_bytes().split(b'\0')
    guard(born and len(args)==4 and not args[-1] and Path(os.fsdecode(args[1])).name=='start4.py',
          '无法核对正在保持的进程')
    job=json.loads(args[2])
    previous=job['retired_observer']['resume']
    return confirm_preflight_parent(h,rows,origin,directory,path,data,previous,job['claim'],born,proc_start(pid),
                                    after_pair,assist_shoulder,watch_shoulder,shoulder_observed,optical_shoulder,relieve_pitch)


def confirm_preflight_parent(h,rows,origin,directory,path,data,previous,claim,born,now_born,after_pair=False,assist_shoulder=False,watch_shoulder=False,shoulder_observed=False,optical_shoulder=False,relieve_pitch=False):
    q=origin['goals']
    seq=h['seq']
    reason=h['reason']
    restored=after_pair and h.get('phase')=='support_restored'
    on_rise=temperature_trip(reason) and rows[-2]['phase']=='rise'
    failed=wrist4_failed_group(reason)
    if after_pair and reason==LAG and rows[-1]['phase']=='relief_result':
        rows=without_unapplied_relief(rows)
    guard(born and born==now_born and claim.get('cmd')=='cold-start4' and claim.get('seq')==seq
          and claim.get('session')==h['session'] and previous.get('assist_elbow') is True and
          all(origin.get(k)==previous[k] for k in ('seq','sha256','start_goals','goals','ticks','moves')) and
          previous['seq']<seq and rows[0]['phase']=='resume_source' and
          len(rows)>=3 and rows[-1]['phase']==('support_restored' if restored else 'fault_hold') and rows[-1]['reason']==reason and
          (not after_pair or rows[-2]['reason']==reason or reason==SPLICE_BASELINE and rows[-2].get('elbow_caught_up') is True
           or reason in (STALL,LAG) and rows[-2].get('elbow_wait')==reason
           or reason==WRIST_PAUSE and rows[-2]['phase']=='rise'
           or reason==WRIST_WINDOW and rows[-2]['phase']=='recheck'
           or reason==ELBOW_HOLD_FAULT and rows[-2]['phase']=='recheck'
           or reason==RECURRING and rows[-2]['phase'] in ('rise','recheck')
           or on_rise
           or failed and rows[-2]['phase']=='rise'
           or reason==COOL_TIMEOUT and rows[-2]['phase']=='assist_cooling' or restored),
          '无法验证原肩腕控制请求')
    verify_archive(previous,directory)
    src=dict(previous,controller='cold-start4',seq=seq,owner_seq=seq,session=h['session'],owner_session=h['cold_origin'],
             pid=h['pid'],moves=h['moves'],parent_seq=previous['seq'],parent_sha256=previous['sha256'],artifact=path.name,
             sha256=hashlib.sha256(data).hexdigest(),stop_reason=reason,stop_phase=rows[-1]['phase'])
    if relieve_pitch:
        from rebalance_entry4 import pitch_relief_entry
        guard(previous.get('pitch_assisted_shoulder') and not (watch_shoulder or after_pair),'肩部撤回来源不是已记录的肩腕联动')
        return pitch_relief_entry(previous,h,rows,src)
    if watch_shoulder:
        from rebalance_entry4 import late_elbow_entry,observed_shoulder_entry
        if optical_shoulder and previous.get('watch_shoulder_optical'):
            from rebalance_entry4 import OPTICAL_OUTER_STOP,OPTICAL_NO_FOLLOW,optical_outward_entry,optical_retry_entry,pitch_assist_entry
            guard(not (assist_shoulder or after_pair or shoulder_observed),'相机重试仅适用于同一支点')
            if reason==OPTICAL_OUTER_STOP:return optical_outward_entry(previous,h,rows,src)
            if previous.get('optical_return') and reason==OPTICAL_NO_FOLLOW:return pitch_assist_entry(previous,h,rows,src)
            return optical_retry_entry(previous,h,rows,src)
        if shoulder_observed or optical_shoulder:
            guard(not assist_shoulder and not after_pair and previous.get('watch_shoulder') is True and
                  not (shoulder_observed and optical_shoulder) and not previous.get('watch_shoulder_confirmed')
                  and not previous.get('watch_shoulder_optical'),'缺少尚未接入联动的肩部观察记录')
            return observed_shoulder_entry(previous,h,rows,src,optical=optical_shoulder)
        guard(not assist_shoulder and not after_pair and previous.get('support_rebalance') and
              previous.get('elbow_balance') and not previous.get('watch_shoulder'),'肩部观察接管来源不符')
        return late_elbow_entry(previous,h,rows,src,watch_shoulder=True)
    if assist_shoulder and previous.get('support_rebalance') and not after_pair:
        from rebalance_entry4 import LATE_ELBOW, PAIR_NO_FOLLOW, elbow_balance_entry, late_elbow_entry, resume_evidence
        if reason == LATE_ELBOW:
            return late_elbow_entry(previous,h,rows,src)
        if reason == PAIR_NO_FOLLOW:
            return elbow_balance_entry(previous,h,rows,src,directory)
        return resume_evidence(previous,h,rows,src)
    if after_pair:
        src.pop('restored_wait',None)
        if restored or reason==NEUTRAL_UNUSED:
            fixed=previous.get('assist_fixed_wrist_reverse') or {}
            recovered_fixed=(fixed and held_relief(h,fixed['initial_ticks'][2],q[2],fixed['initial_load'][2]) and
                             held_relief(h,rows[-1]['ticks'][2],q[2],rows[-1]['load'][2]) and 0<h['temps'][2]<47)
            if restored and assist_shoulder and fixed and src.get('kind')=='rise' and not recovered_fixed:
                from rebalance_entry4 import build
                return build(h,rows,origin,directory,path,data,previous=previous,source=src)
            verified=restored_pair_recovery(rows,h,previous,assist_shoulder=assist_shoulder,directory=directory)
            for key in tuple(src):
                if key.startswith('assist_') and not key.endswith('_stops') and key!='assist_elbow':
                    src.pop(key)
            src.pop('fresh_wrist4_review',None)
            src.pop('wrist_handoff_axis',None)
            src.update(verified)
        elif reason in KNOWN_HELD_STOPS:
            certified=natural_support_recovery(rows,h,previous)
            for k in ('assist_next','assist_shoulder_inward','assist_known_support','assist_support_temperature_verified',
                      'assist_direct_path','assist_cooling_sweep','assist_elbow_credit','assist_wait_receipt'):
                src.pop(k,None)
            src.update(certified)
        elif reason==WRIST_WINDOW and rows[-2]['phase']=='offload_hold':
            certified=pair_window_return(rows,h,previous,directory)
            for k in ('assist_direct_path','assist_curve_pair','assist_startup_relief','assist_startup_wrist_used',
                      'assist_progress_state','assist_wait_receipt','wrist_handoff_axis','support_witness','fresh_wrist4_review'):
                src.pop(k,None)
            src.update(certified)
        elif reason==COOL_TIMEOUT:
            updated=cooling_evidence(rows,h,previous)
            for key in ('assist_next','assist_recovered','assist_cooling_sweep','assist_support_temperature_verified',
                        'assist_pair_return','pair_handoff_review'):
                src.pop(key,None)
            src.update(updated)
        elif reason in (STALL,LAG,WRIST_PAUSE,WRIST_WINDOW,RECURRING,ELBOW_HOLD_FAULT) or on_rise or failed:
            for k in ('assist_next','assist_path','assist_recovered','assist_forward','assist_support','assist_cooling_sweep',
                      'assist_cooling_origin','assist_cooling_receipt','assist_path_goals','assist_direct_path',
                      'assist_elbow_credit','recheck_load','assist_wait_receipt','assist_support_temperature_verified',
                      'wrist_handoff_axis','assist_shoulder_inward','support_witness','assist_known_support',
                      'assist_known_recovered','assist_known_initial','elbow_supply_review','fresh_wrist4_review',
                      'assist_curve_pair','assist_pair_return','pair_handoff_review','assist_progress_state','spent_breakaway'):
                src.pop(k,None)
            updated=next_assist(rows,h,previous,directory)
            if updated.get('assist_next') or updated.get('assist_wait_receipt') or updated.get('assist_recovered'):
                src.pop('assist_startup_wrist_used',None)
                src.pop('assist_startup_relief',None)
            src.update(updated)
            if src.get('assist_direct_path') and src.get('assist_wait_receipt'):
                src['support_witness']=h['ticks'][:]
        elif reason==SPLICE_BASELINE:
            src.update(recovered_assist(rows,h,previous))
            src.pop('assist_next',None)
            src.pop('assist_support_temperature_verified',None)
        else:src.update(shoulder_return_evidence(rows,h,previous) if reason=='axis 2 not following'
                        else forward_temperature_evidence(rows,h,previous))
    else:
        verify_zero_writes(rows,h,previous)
        if assist_shoulder:
            fresh=(neutral_wrist_retry(rows,h,previous,directory) if reason==PAIR_SUPPLY_ENTRY else
                   neutral_thermal_retry(rows,h,previous,directory))
            if fresh.get('assist_direct_path'):
                for k in ('assist_next','assist_neutral_shoulder','assist_support_temperature_verified','assist_path'):
                    src.pop(k,None)
            src.update(fresh)
        elif reason==PAIR_WARM_ENTRY:verify_warm_pair_preflight(rows,h,previous)
    display_hold(h,src)
    return src


def verify_warm_pair_preflight(rows,h,source):
    """Only a verified thermal-only, zero-write result can reuse the original return request."""
    failed=rows[-2]
    end=rows[-1]
    short=failed.get('elbow_short_review') or []
    other=failed.get('pair_handoff_short') or {}
    guard(source.get('assist_pair_return') and source.get('assist_next') and source.get('pair_handoff_review') and
          failed.get('pair_handoff_origin')==source['pair_handoff_review'] and
          failed['reason']==end['reason']==PAIR_WARM_ENTRY and
          all(r['phase']=='recheck' for r in rows[1:-1]) and len(short)==3 and
          all(len(s)==4 and 5<=s[0]<=5.9 and 0<s[1]<50 and s[2:]==[0,0] for s in short) and
          max(s[1] for s in short)>=47 and max(s[1] for s in short)-min(s[1] for s in short)<=1 and
          all(abs(s[1]-failed['temps'][2])<=1 for s in short) and
          all(len(other.get(str(k),[]))==3 and all(5<=s[0]<=5.9 and 0<s[1]<38 and s[2:]==[0,0]
              for s in other[str(k)]) for k in (2,4,5)) and
          all(all(5<=v<=5.9 for v in r['volts']) and all(0<t<(50 if i==2 else 38) for i,t in enumerate(r['temps'])) and
              all(0<=v<m for v,m in zip(r['load'],(156,265,485,245,145))) for r in [failed,end,h]),
          '接管预检不能确认为零写、仅承重肘温偏高且四轴独立供电正常')


def without_unapplied_relief(rows):
    fault,result=rows[-2:]
    guard(fault['phase']=='fault_hold' and fault['reason']==result['reason']==LAG and
          result['phase']=='relief_result' and result.get('relief_status')=='not_applicable' and
          not result.get('relief_confirmed') and 0<=result['at']-fault['at']<=.5 and
          all(result.get(key)==fault.get(key) for key in ('seq','source_seq','pid','moves','ticks','goals',
              'raw_goals','feedback','load','locked','torque_on','actual_caps','temps','volts','motion_io')) and
          not any((result.get('motion_io') or {}).get(tag) for tag in ('issued','confirmed')),
          '原肘部停止之后存在未核实的撤回动作')
    return rows[:-1]


def next_assist(rows,h,previous,directory=None):
    """Prove progress and a later fixed-command elbow hold on the spliced path."""
    from assist_splice4 import select_late_support,splice_descriptor
    from itertools import takewhile
    last=rows[-1]
    q,p=last['goals'],last['ticks']
    spl=[r for r in rows if r['phase']=='assist_splice']
    motion=[r for r in rows if r['phase']=='rise']
    frames=rows[1:]
    reason=last['reason']
    thermal=temperature_trip(reason)
    failed=wrist4_failed_group(reason)
    after_window=bool(previous.get('assist_exhausted_window') and previous.get('assist_direct_path')
                      and reason in (STALL,LAG) and spl and 0<=spl[0]['ticks'][2]-p[2]<8)
    guard(len(spl)==1 and motion and h['reason']==reason and (reason in (STALL,LAG,WRIST_PAUSE,WRIST_WINDOW,RECURRING,ELBOW_HOLD_FAULT) or thermal or failed) and h['moves']==last['moves']>0 and
          spl[0]['goals']==motion[0]['goals'] and motion[-1]['goals']==last['raw_goals']==q==h['goals'] and
          (spl[0]['ticks'][2]-p[2]>=8 or reason in (WRIST_PAUSE,ELBOW_HOLD_FAULT) or after_window) and
          (spl[0]['goals'][2]-q[2]>=8 or reason==WRIST_PAUSE and rows[-2].get('elbow_wait')==reason
           and spl[0]['goals'][2]>q[2]) and
          (thermal or reason in (WRIST_PAUSE,WRIST_WINDOW,RECURRING) or p[2]-q[2]>=(55 if reason==LAG else 44)) and last['load'][2]<485 and
          all(r['pid']==h['pid'] and
              r['seq']==h['seq'] and r['feedback_valid'] and r['torque_on']==[1]*5 and r['actual_caps']==[1000]*5
              and len(r['feedback'])==5 and all(not f[4] for f in r['feedback']) for r in frames),
          '缺少拼接升肘的实际进展或反馈')
    i=frames.index(spl[0])
    if previous.get('fresh_wrist4_review'):
        checked=[r for r in frames[:i] if 'fresh_wrist4_rounds' in r]
        guard(len(checked)>=24 and checked[-1]['fresh_wrist4_seconds']>=8. and
              [r['fresh_wrist4_rounds'] for r in checked]==list(range(1,len(checked)+1)) and
              all(r['fresh_wrist4_source']==rows[0]['source']['seq'] and r['raw_goals']==previous['goals'] and
                  r['prior_failed_wrist4']==previous['fresh_wrist4_review'] and len(r['fresh_wrist4_samples'])==3 and
                  len(r['elbow_short_review'])==3 and all(5<=v<=5.9 for v in r['volts']) and
                  all(5<=s[0]<=5.9 and 0<s[1]<lim and s[2:]==[0,0] for lim,samples in (
                    (38,r['fresh_wrist4_samples']),(47,r['elbow_short_review'])) for s in samples) for r in checked) and
              all(5<=v<=5.9 for v in checked[-1]['fresh_wrist4_final']['volts']),
              '上段原8秒复核记录和原始异常不符')
    guard(all(r['phase'] in ('recheck','offload_pair','assist_cooling') and
              all(r['goals'][k]==previous['goals'][k] for k in (0,2,4)) and
              all(len(w)==3 and w[0] in (2,4) for tag in ('issued','confirmed')
                  for w in (r.get('motion_io') or {}).get(tag) or []) for r in frames[:i]) and
          all(r['phase']=='rise' or r['phase']=='recheck' and not any((r.get('motion_io') or {}).get(tag)
              for tag in ('issued','confirmed')) for r in frames[i+1:-1]) and last['phase']=='fault_hold',
          '拼接前后存在未知阶段或未授权的支撑运动')
    at=motion[-1]['assisted_curve_time']
    path,description=splice_descriptor(previous,spl[0]['goals'],at)
    guard(path.points==spl[0]['path_points'] and path.sample(at)==q and
          path.sample(spl[0].get('path_offset',0.))==spl[0]['goals'] and
          spl[0].get('path_revision')==description.get('revision') and
          spl[0].get('path_generation')==description.get('generation') and
          ('path_rates' not in spl[0] or spl[0]['path_rates']==description['rates'] and
           spl[0]['path_width']==description['width']),'上次拼接路径和实测停止目标不符')
    if reason==WRIST_PAUSE:
        if rows[-2].get('elbow_wait')==WRIST_PAUSE:
            return startup_wrist_resume(rows,h,description,i+1,previous)
        return select_late_support(direct_wrist_resume(rows,h,description,i+1,previous),h)
    if reason in (WRIST_WINDOW,RECURRING):
        return select_late_support(window_rise_resume(rows,h,description,previous),h)
    if reason==ELBOW_HOLD_FAULT:return elbow_voltage_hold(rows,h,description,previous,spl[0])
    if failed:return failed_wrist4_admission(rows,h,description,failed)
    if thermal:return select_late_support(thermal_rise_resume(rows,h,description,i+1),h)
    held=list(takewhile(lambda r:r.get('elbow_wait')==reason and r['goals']==q,reversed(motion)))
    guard(len(held)>=12 and last['at']-held[-1]['at']>=1.8 and
          all(abs(r['ticks'][2]-p[2])<=2 and not (r.get('motion_io') or {}).get('issued') for r in held) and
          all(last['locked'][i]==1 and f[0]==g and not f[1] and not any(f[4:]) for i,(g,f) in enumerate(zip(q,last['feedback']))) and
          all(0<=v<cap for v,cap in zip(last['load'],(156,265,485,245,145))),
          '未确认固定目标后的肘部停滞')
    if after_window and not held_relief(h,p[2],q[2],last['load'][2]):
        return fixed_wrist_resume(rows,h,previous,description,held[-1],directory)
    return select_late_support(held_elbow_resume(last,h,description,previous,held[-1]),h)


def fixed_wrist_resume(rows,h,previous,description,onset,directory):
    """With a spent drive window, only attempt a proved shoulder reversal at fixed elbow."""
    from scene4 import valid_joint_temperatures
    end=rows[-1]
    q,p,L=h['goals'],h['ticks'],h['load']
    origin=previous['goals']
    tried=previous.get('fixed_wrist_stops',[])
    guard(directory and q[2] not in tried and 8<=origin[2]-q[2]<=16 and
          0<p[2]-q[2]<=56 and 0<=end['ticks'][2]-p[2]<=6 and L[2]<=end['load'][2]+8 and
          16<=p[1]-q[1]<=24 and 0<L[1]<=200 and all(5<=v<=5.9 for v in h['volts']) and
          valid_joint_temperatures(h['temps'],True) and 0<h['temps'][2]<47 and
          h['locked']==h['torque_on']==[1]*5 and h['actual_caps']==[1000]*5 and h['raw_goals']==q and
          len(h['feedback'])==5 and all(f[0]==g and not f[1] and not any(f[4:]) for g,f in zip(q,h['feedback'])) and
          end['at']-onset['at']>=2 and not any(r.get('elbow_breakaway') for r in rows),
          '新机械停位没有可核实的单次固定腕支撑范围')
    verify_archive(previous,directory)
    earlier=[json.loads(l) for l in (directory/previous['artifact']).read_bytes().splitlines()]
    neutral=[r for r in earlier if r['phase']=='offload_pair' and r.get('neutral_shoulder_goal')==origin[2]]
    guard(neutral and earlier[-1]['phase']=='support_restored' and earlier[-1]['raw_goals']==origin and
          earlier[-2].get('support_stage')=='neutral_restored' and
          neutral[-1]['shoulder_outward']>=3 and neutral[-1]['wrist_travel']>=6 and
          all(r['goals'][::2]==origin[::2] for r in neutral),'前次真实肩腕运动未验证')
    reference=earlier[0]['source']
    while reference:
        path=directory/f"start4-{reference['seq']}.jsonl"
        if not path.is_file():break
        data=path.read_bytes()
        guard(hashlib.sha256(data).hexdigest()==reference['sha256'],'肩部固定腕实证的档案有变化')
        old=[json.loads(l) for l in data.splitlines()]
        candidates=[r for r in old if r.get('support_stage')=='inward_probe' and r['phase']=='offload_pair']
        if candidates:
            wrist=candidates[0]['goals'][3]
            fixed=all(r['goals'][::2]==candidates[0]['goals'][::2] and r['goals'][3]==wrist and
                      r['torque_on']==[1]*5 and r['feedback_valid'] and all(not f[4] for f in r['feedback']) and
                      all(w[0]==2 for k in ('issued','confirmed') for w in (r.get('motion_io') or {}).get(k,[]))
                      for r in candidates)
            if (fixed and 0<wrist-q[3]<=24 and candidates[0]['ticks'][1]-min(r['ticks'][1] for r in candidates)>=6 and
                candidates[0]['goals'][1]-candidates[-1]['goals'][1]>=6 and
                abs(candidates[0]['ticks'][1]-p[1])<=8 and abs(candidates[0]['goals'][2]-q[2])<=80):
                witness=dict(seq=reference['seq'],sha256=reference['sha256'],wrist=wrist,
                             neutral_seq=previous['seq'],neutral_shoulder=max(r['ticks'][1] for r in neutral),
                             neutral_wrist=max(r['ticks'][3] for r in neutral))
                target=q[:];target[3]=wrist
                return dict(goals=q,ticks=p,trigger_ticks=onset['ticks'],stall_load=L[2],assist_next=True,
                            assist_path=description,assist_path_goals=q,elbow_supply_review=True,
                            fixed_wrist_stops=[*tried,q[2]],pair_handoff_review=dict(seq=end['seq'],goals=q),
                            assist_fixed_wrist_reverse=dict(origin=q,initial_ticks=p,initial_load=L,wrist_target=target,
                                                            witness=witness))
        parent=old[0].get('source') or {}
        if not parent or not 0<parent['seq']<reference['seq']:break
        reference=parent
    raise RuntimeError('没有找到同一条轨迹上固定手腕时肩部确实反向的实证')


def failed_wrist4_admission(rows,h,description,failed):
    """Keep the failed group as evidence. Only a new full stationary review may supersede it."""
    from itertools import takewhile
    end=rows[-1]
    q,p,L=end['goals'],end['ticks'],end['load'][2]
    scan=end.get('trigger_scan') or {}
    guard(scan.get('complete') and scan.get('register')==40 and set(scan['payloads'])=={'1','2','3','4','5'} and
          0<=end['at']-scan['at']<=.35 and end['raw_goals']==q and end['locked']==[1]*5 and
          all(5<=v<=5.9 for v in end['volts']) and h['goals']==q and
          all(5<=v<=5.9 for v in h['volts']) and 0<h['temps'][2]<47 and
          held_relief(h,p[2],q[2],L),'4号复读失败后尚未确认原目标稳定、自然减载与冷却')
    for n,g in enumerate(q,1):
        d=bytes.fromhex(scan['payloads'][str(n)])
        guard(len(d)==31 and d[0]==d[15]==1 and int.from_bytes(d[2:4],'little')==int.from_bytes(d[27:29],'little')==g
              and int.from_bytes(d[8:10],'little')==1000 and not any(d[25:27]) and
              (45<=d[22]<50 if n==4 else 50<=d[22]<=59) and 0<d[23]<(47 if n==3 else 38) and
              abs(int.from_bytes(d[16:18],'little')-p[n-1])<=2,'4号失败前的全帧包含其他异常')
    held=list(takewhile(lambda r:r['phase'] in ('rise','recheck') and r['goals']==q and
                        r.get('elbow_wait') in (STALL,LAG),reversed(rows[:-1])))
    guard(len(held)>=12 and end['at']-held[-1]['at']>=2. and all(abs(r['ticks'][2]-p[2])<=2 and
          not (r.get('motion_io') or {}).get('issued') for r in held),'4号失败前的机械等待或原目标不符')
    src=dict(assist_direct_path=description,goals=q,ticks=p,trigger_ticks=held[-1]['ticks'],assist_elbow_credit=p,
             assist_wait_receipt=dict(ticks=p,load=L),recheck_load=h['load'][2],elbow_supply_review=True,
             fresh_wrist4_review=dict(failed_group=failed,trigger_at=scan['at'],raw=scan['payloads']['4']))
    require_lag_recovery(h,src)
    return src


def startup_wrist_resume(rows,h,description,i,previous):
    """One already-unloaded short startup interrupted solely by a reviewed wrist voltage."""
    splice,end=rows[i],rows[-1]
    q=end['goals']
    recovered=previous.get('assist_recovered') or {}
    receipt=previous.get('assist_wait_receipt') or {}
    ticks=recovered.get('initial_ticks') or receipt.get('ticks')
    before_load=recovered['initial_load'][2] if recovered else receipt.get('load')
    motion=rows[i+1:-1]
    if any(r.get('elbow_breakaway') for r in motion):
        return interrupted_breakaway(motion,end,h,description,previous)
    old=previous.get('assist_startup_relief')
    if previous.get('assist_startup_wrist_used'):
        ticks=previous.get('assist_elbow_credit')
        guard(old and ticks and ticks[2]==old['before_position'] and previous.get('assist_progress_state') and
              splice['ticks'][2]-h['ticks'][2]>=2,'此前起步的进度状态或后续真实编码器进展未证实')
    else:
        guard(ticks and before_load is not None and held_relief(splice,ticks[2],splice['goals'][2],before_load),
              '没有可用的原起步减载收据')
        old=dict(goal=splice['goals'][2],position=splice['ticks'][2],load=splice['load'][2],
                 before_position=ticks[2],before_load=before_load)
    guard(splice['goals']==previous['goals'] and splice['goals'][2]>q[2] and
          (splice['goals'][2]-q[2]<=10 or splice['ticks'][2]-h['ticks'][2]>=2),
          '腕复查前缺少原位签收和当前行程的真实进展')
    onset=next((j for j,r in enumerate(motion) if r.get('elbow_wait')==WRIST_PAUSE),None)
    guard(onset is not None and onset>1 and motion[onset-1]['phase']=='rise' and
          not any(r.get('elbow_wait') for r in motion[:onset]) and
          end['at']-motion[onset]['at']>=2. and end['locked']==[1]*5 and
          all(0<=r['ticks'][2]-r['goals'][2]<52 and r['load'][2]<416 and
              not r.get('support_wait')
              and r['ticks'][2]<=splice['ticks'][2]+1 and r['goals'][2]>=q[2] for r in motion) and
          all(r['goals']==q and r['moves']==end['moves'] and r['elbow_wait']==WRIST_PAUSE and
              not (r.get('motion_io') or {}).get('issued') and r['assisted_curve_time']==description['start_time']
              for r in motion[onset:]),'原起步存在机械等待、位置逆行或额外负载')
    from itertools import takewhile
    reviews=list(reversed(list(takewhile(lambda r:r['phase']=='recheck',reversed(motion[:onset-1])))))
    guard(len(reviews)>=8 and reviews[-1]['at']-reviews[0]['at']>=.18 and
          all(r['goals']==q and not (r.get('motion_io') or {}).get('issued') for r in reviews),
          '起步电气复核未保持原目标')
    anomaly=reviews[0].get('last_anomaly') or {}
    guard(confirmed_anomaly(anomaly,paired=True) and abs(reviews[0]['at']-anomaly['at'])<=.15 and
          all(r['last_anomaly']==anomaly and all(5<=v<=5.9 for v in r['volts']) for r in reviews[1:]) and
          end['raw_goals']==q and all(5<=v<=5.9 for v in end['volts']) and
          all(f[0]==g and not f[1] and not any(f[4:]) for f,g in zip(end['feedback'],q)),
          '腕部起步复查的连续读数或停止全帧不符')
    events={a['at']:a for r in motion[onset:] if (a:=r.get('last_anomaly'))}
    for a in events.values():
        if a['id'] in (4,5):
            guard(confirmed_anomaly(a,paired=True),'起步持位期间腕部复读仍有异常')
        else:
            samples=a.get('samples') or []
            guard(a['id']==3 and a['state']==0 and 5<=a['volts']<=5.9 and 0<a['temp']<=48 and len(samples)==3 and
                  all(len(v)==5 and 5<=v[1]<=5.9 and 0<v[2]<47 and v[3:]==[0,0] for v in samples) and
                  0<samples[0][0]<samples[1][0]<samples[2][0]<=200,'起步持位期间肘部温度、电压或状态复读异常')
    src=dict(goals=q,ticks=end['ticks'],trigger_ticks=motion[onset]['ticks'],assist_direct_path=description,
             assist_elbow_credit=ticks,recheck_load=end['load'][2],elbow_supply_review=True,
             wrist_handoff_axis=anomaly['id'],assist_startup_wrist_used=True,assist_startup_relief=old,
             assist_progress_state=carried_progress(motion,previous.get('assist_progress_state')))
    for r in (end,h):require_lag_recovery(r,src)
    return src


def carried_progress(motion,prior):
    """Recreate the loaded travel accumulator using register feedback preceding each position packet."""
    from elbow_progress import ElbowProgress
    progress=ElbowProgress()
    first=motion[0]['at']
    if prior:
        progress.anchor=prior['anchor']
        progress.initial_goal=prior['initial_goal']
        progress.initial_load=prior['initial_load']
        progress.goal=prior['goal']
        progress.last=first-.001
        span=prior['active_seconds']
        progress.since=None if span is None else progress.last-span
        progress.frozen=bool(prior['frozen'])
    for r in motion:
        q=r['feedback'][2][0]
        p=r['ticks'][2]
        L=r['load'][2]
        guard(progress.observe(r['at'],p,q,L),'复查期间真实升肘进展保护已触发')
    span=None if progress.since is None else max(0.,progress.last-progress.since)
    return dict(anchor=progress.anchor,initial_goal=progress.initial_goal,initial_load=progress.initial_load,
                goal=progress.goal,active_seconds=span,frozen=progress.frozen)


def interrupted_breakaway(motion,end,h,description,previous):
    """A voltage review cannot erase an active command/load anchor or restart its timer."""
    q=end['goals']
    starts=[j for j,r in enumerate(motion) if r.get('elbow_breakaway')]
    stop=starts[-1]
    w=motion[stop]['elbow_breakaway']
    start=next(j for j in starts if motion[j]['elbow_breakaway']['at']==w['at'])
    first=motion[start]
    wait=motion[start:]
    guard(first['goals']==q and first['ticks'][2]==w['position'] and w['goal']==q[2] and
          52<=w['position']-w['goal']<=56 and first['load'][2]>=416 and
          abs(w['at']-first['motion_io']['read_end'])<=.05 and
          any(r['phase']=='recheck' for r in wait) and end['at']-first['at']>1.5 and
          all(r['goals']==q and not (r.get('motion_io') or {}).get('issued') and
              r.get('elbow_wait') in (None,WRIST_PAUSE) and r['moves']==end['moves'] for r in wait) and
          end['raw_goals']==q and end['locked']==[1]*5 and all(f[0]==g and not f[1] and not any(f[4:])
              for f,g in zip(end['feedback'],q)), '复检之前的机械等待基准或固定目标发生变化')
    ref,L=first['ticks'],first['load'][2]
    reviews={a['at']:a for r in wait if r['phase']=='recheck' and (a:=r.get('last_anomaly')) and a.get('id') in (4,5)}
    guard(reviews and all(confirmed_anomaly(a,paired=True) for a in reviews.values()),
          '机械窗口后的腕部复核没有独立恢复证据')
    common=dict(goals=q,ticks=end['ticks'],trigger_ticks=ref,elbow_supply_review=True,
             wrist_handoff_axis=next(iter(reviews.values()))['id'],
             spent_breakaway=dict(goal=w['goal'],position=w['position'],load=L,seconds=end['at']-first['at']))
    guard(common['wrist_handoff_axis'] in (4,5) and all(5<=v<=5.9 for v in h['volts']) and
          0<h['temps'][2]<47,'已用机械窗口缺少有效腕复核、供电或温度读数')
    if held_relief(h,ref[2],q[2],L):
        src=dict(common,assist_direct_path=description,assist_elbow_credit=ref,assist_wait_receipt=dict(ticks=ref,load=L),
                 recheck_load=h['load'][2])
        require_lag_recovery(h,src)
        return src
    from trajectory4 import Curve
    tried=previous.get('curve_pair_stops') or []
    d=description
    path=Curve(d['points'][0],list(zip(d['points'][1:],d['rates'])),d['width'])
    following=next((point for time,point in zip(path.knots[1:],path.points[1:])
                    if time>d['start_time'] and point[1]<q[1] and point[3]<q[3]),None)
    guard(following and q[2] not in tried and previous['goals'][2]-q[2]>=8 and
          ref[2]-h['ticks'][2]>=2 and 0<h['ticks'][2]-q[2]<52 and h['load'][2]<416 and
          all(0<=v<cap for v,cap in zip(h['load'],(156,265,485,245,145))),
          '原肘部目标继续保持，已试过该肩腕方向或无符合示教的联动')
    src=dict(common,assist_curve_pair=True,assist_next=True,assist_path=d,stall_load=end['load'][2],
             curve_pair_stops=[*tried,q[2]])
    return src


def held_elbow_resume(end,h,description,previous,onset):
    """Continue actual catch-up first, then choose one remaining shoulder/wrist support direction."""
    from trajectory4 import DESK
    q,p,L=end['goals'],end['ticks'],end['load'][2]
    common=dict(goals=q,ticks=p,trigger_ticks=onset['ticks'])
    if held_relief(h,p[2],q[2],L):
        src=dict(common,assist_direct_path=description,assist_elbow_credit=p,
                 assist_wait_receipt=dict(ticks=p,load=L),recheck_load=h['load'][2])
        require_lag_recovery(h,src)
        return src
    stops=previous.get('assist_support_stops') or []
    guard(q[2] not in stops and q[2]<=previous['goals'][2]-8 and h['ticks'][2]<=p[2]+2 and
          -2<=h['ticks'][2]-q[2]<=60 and h['load'][2]<=L+20 and
          all(0<=v<m for v,m in zip(h['load'],(156,265,485,245,145))),'本次停位没有新的可核对的减载行程')
    src=dict(common,assist_next=True,assist_path=description,stall_load=L,assist_support_stops=[*stops,q[2]])
    if DESK[1]-q[1]<8 and DESK[3]-q[3]<16:
        inward=previous.get('assist_inward_stops') or []
        guard(q[2] not in inward and end['at']-onset['at']>=2. and
              -2<=DESK[1]-q[1]<8 and -2<=DESK[3]-q[3]<16 and
              abs(q[1]-h['ticks'][1])<=12 and abs(q[3]-h['ticks'][3])<=12,
              '当前肩腕支撑行程已用尽或同一肘目标已尝试肩部内向调整')
        src.update(assist_shoulder_inward=True,assist_inward_stops=[*inward,q[2]])
    return src


def elbow_voltage_hold(rows,h,description,previous,splice):
    """Verify the actual low byte in a thermal hold and its last proven supporting posture."""
    from itertools import takewhile
    last=rows[-1]
    q,p,L=last['goals'],last['ticks'],last['load'][2]
    scan=last.get('trigger_scan') or {}
    guard(scan.get('complete') and scan.get('register')==40 and set(scan['payloads'])=={'1','2','3','4','5'} and
          0<=last['at']-scan['at']<=.2 and last['locked']==[1]*5 and last['raw_goals']==q and
          all(5<=v<=5.9 for v in last['volts']) and
          all(f[0]==g and not f[1] and not any(f[4:]) for g,f in zip(q,last['feedback'])),
          '肘部持位电压触发未由完整正常帧确认')
    for i,g in enumerate(q,1):
        d=bytes.fromhex(scan['payloads'][str(i)])
        guard(len(d)==31 and d[0]==d[15]==1 and int.from_bytes(d[2:4],'little')==int.from_bytes(d[27:29],'little')==g
              and int.from_bytes(d[8:10],'little')==1000 and not any(d[25:27]) and
              (d[22]==49 if i==3 else 50<=d[22]<=59) and 0<d[23]<(47 if i==3 else 38)
              and abs(int.from_bytes(d[16:18],'little')-p[i-1])<=2 and
              abs((int.from_bytes(d[20:22],'little')&1023)-last['load'][i-1])<=8,
              '肘部4.9V触发帧包含其他供电、温度、姿势或负载异常')
    held=list(takewhile(lambda r:r['phase'] in ('rise','recheck') and r['goals']==q and
                        r.get('elbow_wait') in (LAG,STALL),reversed(rows[:-1])))
    guard(len(held)>=12 and last['at']-held[-1]['at']>=2. and rows[-2]['phase']=='recheck' and
          all(abs(r['ticks'][2]-p[2])<=2 and abs(r['load'][2]-L)<=12 and
              not (r.get('motion_io') or {}).get('issued') and r.get('assisted_curve_time')==description['start_time']
              for r in held),'肘部电压复核前缺少同一包机械等待')
    common=dict(goals=q,ticks=p,trigger_ticks=held[-1]['ticks'],elbow_supply_review=True)
    if held_relief(h,p[2],q[2],L):
        guard(h['temps'][2]<47,'肘部已减载，等待主动温度恢复')
        src=dict(common,assist_direct_path=description,assist_elbow_credit=p,
                 assist_wait_receipt=dict(ticks=p,load=L),recheck_load=h['load'][2])
        require_lag_recovery(h,src)
        return src
    off=[r for r in rows[:rows.index(splice)] if r['phase']=='offload_pair']
    guard(len(off)>=12 and off[-1].get('elbow_caught_up') and off[-1]['initial_ticks']==previous['ticks'] and
          off[-1]['initial_load'][2]==previous['stall_load'] and
          all(r['goals']==splice['goals'] and held_relief(r,off[-1]['initial_ticks'][2],r['goals'][2],
              off[-1]['initial_load'][2]) for r in off[-12:]),'前段实测支撑位置和减载增益不完整')
    target=q[:]
    for k in (1,3):target[k]=splice['goals'][k]
    tried=previous.get('known_support_stops') or []
    guard(q[2] not in tried and 0<=target[1]-q[1]<=12 and 0<=target[3]-q[3]<=24 and target!=q and
          h['ticks'][2]<=p[2]+2 and -2<=h['ticks'][2]-q[2]<=60 and h['load'][2]<=L+20 and
          0<h['temps'][2]<50 and all(0<=v<m for v,m in zip(h['load'],(156,265,485,245,145))),
          '新肘目标没有可复用的相邻支点或该支点已验证')
    return dict(common,assist_next=True,assist_path=description,stall_load=L,
                assist_known_support=dict(goals=target,prior_goals=splice['goals'],prior_ticks=splice['ticks'],
                                          prior_load=splice['load']),known_support_stops=[*tried,q[2]])


def direct_wrist_resume(rows,h,description,splice_index,previous):
    """Replay the same segment only after independent wrist review and actual forward motion."""
    from itertools import groupby,takewhile
    latest=rows[-1]
    q,p,L=latest['goals'],latest['ticks'],latest['load'][2]
    at=description['start_time']
    last=rows[-2]
    held=list(reversed(list(takewhile(lambda r:r['phase']=='recheck',reversed(rows[splice_index+1:-2])))))
    guard(last['phase']=='rise' and 8<=len(held) and held[-1]['at']-held[0]['at']>=.18 and
          0<=latest['at']-held[-1]['at']<=.15 and
          all(r['goals']==q and r.get('assisted_curve_time')==at and
              abs(r['ticks'][2]-p[2])<=2 and abs(r['load'][2]-L)<=8 and not r.get('elbow_wait') and
              not (r.get('motion_io') or {}).get('issued') and
              all(f[0]==g and not f[4] and (r is held[0] or not f[1] and not f[5]) for g,f in zip(q,r['feedback']))
              for r in [*held,last]) and latest['locked']==[1]*5 and latest['raw_goals']==q,
          '腕复检未确认同一目标包稳定保持')
    for _,group in groupby(held,lambda r:r['last_anomaly']['at']):
        segment=list(group)
        anomaly=segment[0]['last_anomaly']
        guard(confirmed_anomaly(anomaly,paired=True) and abs(segment[0]['at']-anomaly['at'])<=.15 and
              len(segment)>=8 and all(r['last_anomaly']==anomaly and all(5<=v<=5.9 for v in r['volts'])
                                      for r in segment[1:]),'腕部异常缺少连续独立恢复证据')
    guard(latest['last_anomaly']==held[-1]['last_anomaly'] and all(5<=v<=5.9 for v in latest['volts']) and
          0<latest['temps'][2]<47,'腕部复核结束后的全帧反馈不符')
    common=dict(goals=q,ticks=p,trigger_ticks=last['ticks'])
    if held_relief(h,p[2],q[2],L):
        src=dict(common,assist_direct_path=description,assist_elbow_credit=p,
                 assist_wait_receipt=dict(ticks=p,load=L),recheck_load=h['load'][2])
        require_lag_recovery(h,src)
        return src
    credit=next((r for r in reversed(rows[splice_index+1:]) if r['phase']=='rise' and
                 .0<held[0]['at']-r['at']<=1.8 and r['ticks'][2]-p[2]>=8 and r['goals'][2]-q[2]>=8),None)
    if credit is None or L>=416:
        start=rows[splice_index]
        stops=previous.get('assist_support_stops') or []
        guard(q[2] not in stops and q[2]<=start['goals'][2]-8 and
              any(abs(p[k]-start['ticks'][k])>=6 and
                  (p[k]-start['ticks'][k])*(q[k]-start['goals'][k])>0 for k in (1,3)) and
              -2<=h['ticks'][2]-q[2]<=60 and h['ticks'][2]<=p[2]+2 and h['load'][2]<=L+20 and
              all(0<=v<m for v,m in zip(h['load'],(156,265,485,245,145))),
              '腕复核后没有新的带载肩腕行程或已在该肘目标试过减载')
        return dict(common,assist_next=True,assist_path=description,stall_load=L,
                    assist_support_stops=[*stops,q[2]])
    guard(all(r['ticks'][2]>=p[2]-2 and not r.get('elbow_wait')
          for r in rows[rows.index(credit):-1]),'腕复检之前肘部缺少持续正向实测进展')
    src=dict(assist_direct_path=description,assist_elbow_credit=credit['ticks'],recheck_load=L,
             goals=q,ticks=p,trigger_ticks=last['ticks'])
    for frame in (latest,h):require_lag_recovery(frame,src)
    return src


def thermal_rise_resume(rows,h,description,splice_index):
    """Review the raw temperature fault without clearing any pending physical hold."""
    from itertools import takewhile
    end,last=rows[-1],rows[-2]
    a=end.get('last_anomaly') or {}
    scan=end.get('trigger_scan') or {}
    raw=bytes.fromhex((scan.get('payloads') or {}).get('3',''))
    q,p,L=end['goals'],end['ticks'],end['load'][2]
    samples=a.get('samples') or []
    guard(a.get('id')==3 and a.get('state')==0 and len(raw)==31 and scan.get('complete') and scan['register']==40 and
          set(scan['payloads'])=={'1','2','3','4','5'} and 0<=a['at']-scan['at']<=.1 and
          0<=end['at']-a['at']<=.3 and raw[0]==raw[15]==1 and
          int.from_bytes(raw[2:4],'little')==int.from_bytes(raw[27:29],'little')==q[2] and
          int.from_bytes(raw[8:10],'little')==1000 and not any(raw[25:27]) and 50<=raw[22]<=59 and
          a.get('temp')==raw[23] and end['reason']==str(('承重肘部温度变化待复核',last['temps'][2],raw[23])) and
          len(samples)==3 and all(len(row)==5 and 5<=row[1]<=5.9 and 0<row[2]<47 and row[3:]==[0,0] for row in samples)
          and 0<samples[0][0]<samples[1][0]<samples[2][0]<=200 and
          0<end['temps'][2]<47 and all(abs(row[2]-end['temps'][2])<=1 for row in samples) and
          0<raw[23]<47 and abs(raw[23]-end['temps'][2])<=2 and end['raw_goals']==end['goals']==last['goals'] and
          end['locked']==[1]*5 and all(f[0]==g and not f[1] and not any(f[4:]) for g,f in zip(q,end['feedback'])),
          '升肘温度触发帧、独立复读或固定目标不符')
    common=dict(goals=q,ticks=p,trigger_ticks=last['ticks'])
    if last.get('elbow_wait') in (STALL,LAG):
        held=list(takewhile(lambda r:r['phase']=='rise' and r.get('elbow_wait')==last['elbow_wait'] and
                            r['goals']==q,reversed(rows[:-1])))
        onset=held[-1]
        guard(len(held)>=3 and all(abs(r['ticks'][2]-p[2])<=2 and
              not (r.get('motion_io') or {}).get('issued') for r in held),'热复读之前存在未完成的目标变动')
        baseline=dict(ticks=onset['ticks'],load=onset['load'][2])
        recovered=held_relief(h,baseline['ticks'][2],q[2],baseline['load'])
        if not recovered:
            guard(h['ticks'][2]<=p[2]+2 and -2<=h['ticks'][2]-q[2]<=60 and h['load'][2]<=L+20 and
                  0<h['temps'][2]<50,'机械等待期间姿势、温度或负载不符')
            return dict(common,assist_next=True,assist_path=description,stall_load=L)
        return dict(common,assist_direct_path=description,assist_elbow_credit=onset['ticks'],
                    assist_wait_receipt=baseline,recheck_load=h['load'][2])
    anchor=next((r for r in reversed(rows[splice_index:-1]) if r['phase']=='rise' and
                 0<end['at']-r['at']<=1.8 and r['ticks'][2]-p[2]>=8 and r['goals'][2]-q[2]>=8),None)
    guard(anchor is not None and not any(r.get('elbow_wait') for r in rows[rows.index(anchor):-1]),
          '温度复核之前缺少近期持续的升肘反馈')
    src=dict(common,assist_direct_path=description,assist_elbow_credit=anchor['ticks'],recheck_load=L)
    for r in (end,h):require_lag_recovery(r,src)
    return src


def window_rise_resume(rows,h,description,previous):
    """A recovered first trip plus a new raw borderline read needs another live wrist review."""
    from itertools import takewhile
    end=rows[-1]
    q=end['goals']
    a=end['last_anomaly']
    axis=a.get('id')
    recurring=end['reason']==RECURRING
    scan=end.get('trigger_scan') or {}
    guard(confirmed_anomaly(a,paired=True) and scan.get('complete') and scan['register']==40 and
          set(scan['payloads'])=={'1','2','3','4','5'} and 0<=end['at']-scan['at']<=.25 and
          (0<=a['at']-scan['at']<=.1 if recurring else 0<=scan['at']-a['at']<=1.) and end['raw_goals']==q==h['goals'] and
          end['torque_on']==end['locked']==[1]*5 and all(5<=v<=5.9 for v in end['volts']) and
          all(f[0]==g and not f[1] and not any(f[4:]) for f,g in zip(end['feedback'],q)),
          '腕部复核异常缺少原始报警与后续完整读回')
    for n,g in enumerate(q,1):
        d=bytes.fromhex(scan['payloads'][str(n)])
        guard(len(d)==31 and d[0]==d[15]==1 and int.from_bytes(d[2:4],'little')==int.from_bytes(d[27:29],'little')==g and
              int.from_bytes(d[8:10],'little')==1000 and not any(d[25:27]) and abs(int.from_bytes(d[16:18],'little')-end['ticks'][n-1])<=2 and
              (d[22]==round(10*a['volts']) if recurring and n==axis else d[22]==49 if n==axis else 50<=d[22]<=59)
              and 0<d[23]<(47 if n==3 else 38),
              '腕部复核触发包含其他电压、状态或姿势异常')
    held=list(takewhile(lambda r:r['phase'] in ('recheck','rise') and r['goals']==q and
                        r.get('elbow_wait')==rows[-2].get('elbow_wait'),reversed(rows[:-1])))
    guard(len(held)>=3 and rows[-2].get('elbow_wait') in (LAG,STALL) and
          all(not (r.get('motion_io') or {}).get('issued') and abs(r['ticks'][2]-end['ticks'][2])<=2 and
              r.get('assisted_curve_time')==description['start_time'] for r in held),
          '腕复核之前的机械等待或固定目标证据不足')
    if recurring:
        events={e['at']:e for row in [*reversed(held),end] if (e:=row.get('last_anomaly')) and
                0<=a['at']-e['at']<=5.}
        same=[e for e in events.values() if e['id']==axis]
        guard(len(same)>=3 and same[-1]==a and all(confirmed_anomaly(e,paired=True) for e in events.values()),
              '重复电压异常未全部得到独立确认')
        for old in same[-3:-1]:
            raw=old.get('trigger_payload') or []
            full=(old.get('full_confirmation') or {}).get('payload') or []
            guard(len(raw)==len(full)==31 and raw[22]==round(10*old['volts']) and 50<=full[22]<=59 and
                  all(d[0]==d[15]==1 and d[25:27]==[0,0] and int.from_bytes(d[2:4],'little')==q[axis-1]
                      for d in [raw,full]),'重复异常缺少原始和恢复全帧')
    else:
        trigger=next((r for r in held if r.get('last_anomaly')==a and r['volts'][axis-1]==a['volts']),None)
        guard(trigger is not None and 0<=trigger['at']-a['at']<=.2,'缺少首张异常全帧')
    return dict(held_elbow_resume(end,h,description,previous,held[-1]),wrist_handoff_axis=axis)


def verify_zero_writes(rows,h,previous):
    """Only a fully identified stationary transaction can reuse its old command."""
    q=previous['goals']
    seq,pid=h['seq'],h['pid']
    frames=rows[1:]
    phases={r['phase'] for r in frames}
    bounded=previous.get('assist_next') is True and not previous.get('assist_recovered') and 'offload_pair' in phases
    def captured(r):
        if r.get('feedback_valid'):return r.get('locked',[1]*5)==r.get('torque_on')==[1]*5
        return bounded and r is rows[-2] and r['phase']=='offload_hold' and r.get('torque_on')==[]
    guard(all(r.get('seq')==seq and r.get('pid')==pid and r.get('moves')==0 and captured(r)
              and r.get('raw_goals',q)==r.get('goals')==q
              and r.get('actual_caps')==[1000]*5 and len(r['feedback'])==5
              and all(f[0]==g and not any(f[4:]) and not f[1] for g,f in zip(q,r['feedback']))
              and not any((r.get('motion_io') or {}).get(tag) for tag in ('issued','confirmed'))
              for r in frames),'保持位、内部目标或动作写入记录已变化')
    if bounded:
        verify_fixed_elbow_stop(rows,previous)
        return
    if phases<={'recheck','fault_hold'}:
        guard(rows[-2]['phase']=='recheck' and rows[-2]['reason']==h['reason'] and
              all(r.get('raw_goals')==q and r.get('locked')==[1]*5 for r in frames),'预检故障缺少完整目标回读')
        return
    guard(previous.get('assist_recovered') and phases<={'recheck','assist_splice','rise','fault_hold'} and
          'assist_splice' in phases and rows[-2]['phase']=='rise','上次动作阶段不属于已签收的静止拼接')
    last=rows[-1]
    scan=last.get('trigger_scan') or {}
    guard(scan.get('complete') and scan.get('register')==40 and 0<=last['at']-scan['at']<=.35 and
          set(scan['payloads'])=={'1','2','3','4','5'} and last['raw_goals']==q and last['locked']==[1]*5,
          '缺少故障前后独立寄存器读数')
    before=rows[-2]['temps'][2]
    for i,g in enumerate(q,1):
        d=bytes.fromhex(scan['payloads'][str(i)])
        guard(len(d)==31 and d[0]==d[15]==1 and int.from_bytes(d[2:4],'little')==int.from_bytes(d[27:29],'little')==g
              and int.from_bytes(d[8:10],'little')==1000 and not any(d[25:27]) and 50<=d[22]<=59 and
              not int.from_bytes(d[18:20],'little') and abs(int.from_bytes(d[16:18],'little')-last['ticks'][i-1])<=2,
              '停下时寄存器、报警位或电压不符合原位保持')
        if i==3:
            guard(last['reason']==str(('承重肘部温度',d[23])) and 0<d[23]-before<=2 and 0<before<47<=d[23] and
                  0<last['temps'][2]<47 and abs(last['temps'][2]-before)<=1,
                  '肘部温度越限未由独立全帧证实回落')
        else:guard(0<d[23]<38,'其他关节温度异常')
    for r in frames:require_lag_recovery(r,previous)


def verify_fixed_elbow_stop(rows,previous):
    """A bounded shoulder/wrist-only request can replace the earlier active-elbow scope."""
    from ast import literal_eval
    end,stop=rows[-1],rows[-2]
    guard(stop['phase']=='offload_hold' and end['reason']==stop['reason'] and
          end['goals']==end['raw_goals']==previous['goals'] and end['locked']==end['torque_on']==[1]*5 and
          all(r['phase'] in ('recheck','offload_pair','offload_hold','fault_hold') for r in rows[1:]) and
          all(len(r['temps'])==5 and all(0<v<(50 if i==2 else 38) for i,v in enumerate(r['temps'])) and
              all(0<=v<m for v,m in zip(r['load'],(156,265,485,245,145))) for r in rows[1:]),
          '原固定目标和原承重状态无法验证')
    try:tag,axis,replies=literal_eval(end['reason'])
    except (SyntaxError,ValueError,TypeError):raise RuntimeError('缺少独立温度复读记录')
    guard(tag=='复读仍异常' and axis==3 and isinstance(replies,list) and len(replies)==3 and
          all(len(r)==5 and 5<=r[1]<=5.9 and 0<r[2]<50 and abs(r[2]-end['temps'][2])<=1 and
              r[3:]==[0,0] for r in replies) and 0<replies[0][0]<replies[1][0]<replies[2][0]<=250 and
          max(r[2] for r in replies)>=47 and max(r[2] for r in replies)-min(r[2] for r in replies)<=1,
          '温度复读仍超出固定目标减载范围，或存在报警')


def paired_motion(rows,h,previous):
    origin=previous['goals']
    tail=rows[-1]
    target=tail['goals']
    expected_phase='offload_pair' if h['reason']==SPLICE_BASELINE else 'offload_hold'
    guard(rows[-2]['phase']==expected_phase and h['reason']==tail['reason'] and
          h['moves']==tail['moves']>0 and target==tail['raw_goals']==h['goals'] and
          all(r['phase'] in ('recheck','offload_pair','offload_hold','fault_hold') and
              r['seq']==h['seq'] and r['pid']==h['pid'] and r['actual_caps']==[1000]*5 and
              (r['phase']=='offload_hold' or r['torque_on']==[1]*5 and r['feedback_valid']) and
              all(r['goals'][k]==origin[k] for k in (0,2,4)) and all(not f[4] for f in r['feedback'])
              for r in rows[1:]),'上次卸载含非肩腕运动或异常反馈')
    probes=[r for r in rows if r['phase']=='offload_pair']
    guard(probes and probes[0]['goals']==origin and all(
          len(w)==3 and w[0] in (2,4) for r in rows[1:] for tag in ('confirmed','issued')
          for w in (r.get('motion_io') or {}).get(tag) or []),'卸载记录中发现非肩腕写入')
    return probes


def shoulder_sample_witness(directory):
    """Return two adjacent encoder samples only when the compact reference matches its original log."""
    snippet=directory/'taught-shoulder-support-samples.json'
    if not snippet.is_file():return None
    summary=json.loads(snippet.read_bytes())
    name=summary['source']
    if Path(name).name!=name or summary.get('axis')!=2:return None
    original=next((p for p in (directory/name,directory.parent.parent/'live-cycle'/name) if p.is_file()),None)
    if not original:return None
    raw=original.read_bytes()
    digest=hashlib.sha256(raw).hexdigest()
    if digest!='11f64d37e5b3a3c591fa0735157fc3551ff9bb5987e8ee2b4c90ca1e50291ea6' or digest!=summary['sha256']:return None
    samples={v['at']:v for v in summary['samples']}
    logged=sorted((r for l in raw.splitlines() for r in json.loads(l)
                   if isinstance(r,dict) and r.get('at') in samples),key=lambda r:r['at'])
    for a,b in zip(logged,logged[1:]):
        pair=[dict(at=r['at'],position=r['ticks'][1],goal=r['goals'][1],load=r['load'][1]) for r in (a,b)]
        if (a['ticks'][1]-a['goals'][1]==29 and a['goals'][1]-b['goals'][1]==3 and
                a['ticks'][1]-b['ticks'][1]==3 and a['load'][1]==b['load'][1]==240 and
                0<b['at']-a['at']<=.15 and all(s==samples[s['at']] for s in pair)):
            return dict(source=name,sha256=digest,samples=pair)
    return None


def pair_window_return(rows,h,previous,directory):
    from itertools import groupby,takewhile
    from assist_splice4 import replay_path
    guard(previous.get('assist_curve_pair') and previous.get('assist_next') and
          previous['goals'][2] in previous.get('curve_pair_stops',[]) and
          rows[-1]['reason']==WRIST_WINDOW and rows[-2].get('support_stage')=='paired_near',
          '缺少本次联合肩腕探测与停位记录')
    probes=paired_motion(rows,h,previous)
    end,trip=rows[-1],rows[-2]
    q=end['goals'];original=previous['goals']
    replay_path(previous['assist_path'],original)
    reads=list(reversed(list(takewhile(lambda r:r['phase']=='recheck',reversed(rows[:-2])))))
    a=trip.get('last_anomaly') or {}
    guard(q==h['goals']==end['raw_goals'] and
          len(reads)>=3 and reads[0]['volts'][4]==a.get('volts') and a.get('id')==5 and confirmed_anomaly(a,paired=True) and
          all(r.get('last_anomaly')==a and r['goals']==q for r in reads) and
          all(all(5<=v<=5.9 for v in r['volts']) for r in reads[1:]) and
          len(trip['volts'])==5 and trip['volts'][1]==4.9 and all(5<=v<=5.9 for i,v in enumerate(trip['volts']) if i!=1)
          and all(5<=v<=5.9 for v in end['volts']) and end['locked']==end['torque_on']==[1]*5 and
          all(f[0]==g and not f[1] and not any(f[4:]) for g,f in zip(q,end['feedback'])),
          '腕部独立复核或肩部异常后的完整静止读回不符')
    frames=rows[1:]
    commands=[list(k) for k,_ in groupby(tuple(r['goals']) for r in frames)]
    confirmations=[list(k) for k,_ in groupby(tuple(f[0] for f in r['feedback']) for r in frames)]
    guard(commands==confirmations and commands[0]==original and commands[-1]==q and len(commands)==end['moves']+1 and
          all(all(u[i]==v[i] for i in (0,2,4)) and 0<=u[1]-v[1]<=3 and 0<=u[3]-v[3]<=3
              for u,v in zip(commands,commands[1:])) and all(r.get('support_stage') in ('paired_entry','paired_near')
              and r.get('paired_support_goal')==q[2] and r['origin']==original and
              r['initial_ticks']==previous['ticks'] and r['initial_load'][2]==previous['stall_load'] for r in probes),
          '未证实完整且仅2、4轴写入的逐包实际回读')
    request=dict(packets=commands,initial_ticks=probes[0]['initial_ticks'],initial_load=probes[0]['initial_load'])
    try:witness=shoulder_sample_witness(directory)
    except (OSError,ValueError,TypeError,KeyError,IndexError):witness=None
    valid=(witness is not None and abs(h['ticks'][1]-witness['samples'][0]['position'])<=1 and
           abs(q[1]-witness['samples'][0]['goal'])<=1 and 28<=h['ticks'][1]-q[1]<=30 and 232<=h['load'][1]<=248 and
           previous['ticks'][3]-h['ticks'][3]>=6 and q[2] not in previous.get('paired_breakaway_stops',[]))
    if valid:request.update(allow_breakaway=True,shoulder_witness=witness)
    return dict(goals=q,ticks=end['ticks'],trigger_ticks=trip['ticks'],assist_next=True,assist_pair_return=request,
                stall_load=previous['stall_load'],assist_path_goals=original,
                elbow_supply_review=True,pair_handoff_review=dict(wrist=a,shoulder_volts=trip['volts'],seq=end['seq']),
                paired_breakaway_stops=[*previous.get('paired_breakaway_stops',[]),q[2]] if valid else
                previous.get('paired_breakaway_stops',[]))


def neutral_wrist_reference(previous,directory,q):
    """Find a physically confirmed support inside this same archived lift."""
    ref=previous
    while ref and ref.get('kind','rise')=='rise':
        seq,digest=ref['seq'],ref['sha256']
        path=directory/f'start4-{seq}.jsonl'
        if not path.is_file():break
        data=path.read_bytes()
        guard(hashlib.sha256(data).hexdigest()==digest,'腕支点原轨迹校验失败')
        records=[json.loads(line) for line in data.splitlines()]
        parent=records[0].get('source') or {}
        for row in records:
            if row.get('phase')!='assist_splice':continue
            g=row['goals']
            if (row['seq']==seq and row.get('source_seq')==parent.get('seq') and row.get('feedback_valid') and
                row['torque_on']==[1]*5 and row['actual_caps']==[1000]*5 and [g[0],g[4]]==[q[0],q[4]] and
                0<=g[1]-q[1]<=12 and 0<g[2]-q[2]<=100 and 18<=g[3]-q[3]<=32 and
                -2<=row['ticks'][2]-g[2]<=46 and row['load'][2]<400 and abs(row['ticks'][3]-g[3])<=8 and
                0<row['temps'][2]<47 and all(5<=v<=5.9 for v in row['volts']) and
                all(f[0]==goal and not f[1] and not any(f[4:]) for f,goal in zip(row['feedback'],g))):
                return dict(seq=seq,sha256=digest,goals=g,ticks=row['ticks'],load=row['load'])
        if not parent or not 0<parent['seq']<seq:break
        ref=parent
    raise RuntimeError('缺少同一实机上已验证的相邻腕部支撑')


def original_neutral_anchor(previous,directory,q):
    """Follow authenticated zero-write owners back to the physical restoration they kept."""
    anchor=previous['assist_neutral_shoulder'].get('natural_anchor')
    if anchor:return anchor
    ref=previous
    while ref:
        path=directory/f"start4-{ref['seq']}.jsonl"
        data=path.read_bytes()
        guard(hashlib.sha256(data).hexdigest()==ref['sha256'],'原支撑基准的父轨迹发生变化')
        rows=[json.loads(line) for line in data.splitlines()]
        end=rows[-1]
        guard(end['seq']==ref['seq'] and end['goals']==end['raw_goals']==q and
              end['torque_on']==end['locked']==[1]*5,'父轨迹原支撑目标或扭矩已变化')
        if end['phase']=='support_restored' and rows[-2].get('support_stage')=='paired_restored':
            steady=[r for r in rows if r.get('phase')=='offload_pair' and r.get('support_stage')=='paired_restored']
            guard(len(steady)>=12 and all(r['goals']==q and r['paired_support_goal']==q[2] and
                  r['initial_ticks']==steady[-1]['initial_ticks'] and r['initial_load']==steady[-1]['initial_load']
                  for r in steady[-12:]),'原撤回基准没有连续实测')
            return dict(ticks=steady[-1]['initial_ticks'],load=steady[-1]['initial_load'][2],
                        returned=dict(ticks=end['ticks'],load=end['load'][2]))
        guard(rows[0]['phase']=='resume_source' and all(r['moves']==0 and r['seq']==ref['seq'] and
              r.get('goals')==q and len(r.get('feedback',[]))==5 and
              all(f[0]==g and not f[1] and not any(f[4:]) for f,g in zip(r['feedback'],q)) and
              not any((r.get('motion_io') or {}).get(k) for k in ('issued','confirmed')) for r in rows[1:]) and
              rows[0].get('source',{}).get('goals')==q and 0<rows[0]['source']['seq']<ref['seq'],
              '原基准与当前状态之间出现新动作')
        ref=rows[0]['source']
    raise RuntimeError('没有找到已验证的原支撑基准')


def restored_pair_recovery(rows,h,previous,*,assist_shoulder=False,directory=None):
    """An exhausted paired probe may continue only after independent relief at the restored packet."""
    from itertools import groupby
    from assist_splice4 import replay_path
    from scene4 import valid_joint_temperatures
    request=previous.get('assist_pair_return') or {}
    packets=request.get('packets') or []
    frames=rows[1:]
    stop,end=frames[-2:]
    q=end['goals']
    neutral=previous.get('assist_neutral_shoulder')
    fixed=previous.get('assist_fixed_wrist_reverse')
    stage=stop.get('support_stage')
    unused=bool(neutral and stage=='neutral_review_only' and end['moves']==0)
    if fixed:
        request=dict(initial_ticks=fixed['initial_ticks'],initial_load=fixed['initial_load'])
        packets=[fixed['origin'],previous['goals']]
        allowed=('fixed_wrist_support','fixed_wrist_shoulder','fixed_wrist_shoulder_restore',
                 'fixed_wrist_shoulder_restored','fixed_wrist_retrace','fixed_wrist_reverse_restored')
        phases={'fixed_wrist_reverse_restored':'fixed wrist reverse restored; holding original targets'}
        support=fixed['wrist_target']
        guard(not neutral and not fixed.get('return_only') and q==fixed['origin'] and
              q[2] in previous.get('fixed_wrist_stops',[]) and support[::2]==q[::2] and support[1]==q[1] and
              any(r.get('support_stage')=='fixed_wrist_shoulder' and r['goals'][1]<q[1] and
                  r['goals'][3]==r['feedback'][3][0]==support[3] for r in frames) and
              all(q[3]<=r['goals'][3]<=support[3] and (r['goals'][1]==q[1] or
                  fixed['initial_ticks'][1]-38<=r['goals'][1]<q[1] and r['goals'][3]==support[3]) for r in frames),
              '固定腕部和反向肩部试验未完整撤回')
    elif neutral:
        request=dict(initial_ticks=neutral['ticks'],initial_load=neutral['load'])
        packets=[neutral['origin'],previous['goals']]
        allowed=('neutral_shoulder','neutral_wrist','neutral_retrace','neutral_restored')
        phases={'neutral_restored':'neutral shoulder test restored; holding original targets','neutral_review_only':NEUTRAL_UNUSED}
        guard(stage in phases,'缺少肩部试验最终反馈')
        if unused:
            guard(not any((r.get('motion_io') or {}).get(key) for r in frames for key in ('issued','confirmed')) and
                  all(r.get('goals')==q and r['moves']==0 for r in frames),'肩部预检期间存在实际目标写入')
    else:
        allowed=('paired_gate','paired_near_finish','paired_retrace')
        phases={'paired_restored':'paired support restored; holding original targets'}
    guard(packets and previous.get('assist_next') and previous.get('pair_handoff_review') and
          previous['goals']==packets[-1] and packets[0]==q==previous.get('assist_path_goals') and
          all((r.get('phase') in ('recheck','offload_pair','offload_hold','support_restored') or
              r is end and unused and r['phase']=='fault_hold' and r['reason']==NEUTRAL_UNUSED) and
              r['seq']==h['seq'] and r['pid']==h['pid'] and r['actual_caps']==[1000]*5 and
              (r is stop or r['torque_on']==[1]*5 and r['feedback_valid']) and len(r['feedback'])==5 and
              all(len(f)==6 and not f[4] and (not f[5] or i in (1,3) and f[5]==1 and
                  r.get('support_stage') in allowed)
                  for i,f in enumerate(r['feedback'])) and all(r['goals'][i]==q[i] for i in (0,2,4))
              for r in frames) and
          all(len(w)==3 and w[0] in (2,4) for r in frames for tag in ('confirmed','issued')
              for w in (r.get('motion_io') or {}).get(tag) or []) and
          stop['phase']=='offload_hold' and stage in phases and stop['reason']==phases[stage] and
          end['phase']==h['phase'] and end['reason']==h['reason'] and
          (end['phase']=='support_restored' and not h['reason'] or unused and end['phase']=='fault_hold' and h['reason']==NEUTRAL_UNUSED) and
          q==h['goals']==h['raw_goals']==end['raw_goals']==stop['goals'] and
          end['locked']==end['torque_on']==h['locked']==h['torque_on']==[1]*5 and
          end['moves']==stop['moves']==h['moves'] and (end['moves']>0 or unused),'原肩腕路径、回读目标或撤回完成状态不符')
    commands=[k for k,_ in groupby(tuple(r['goals']) for r in frames)]
    feedback=[k for k,_ in groupby(tuple(f[0] for f in r['feedback']) for r in frames)]
    probes=[r for r in frames if r['phase']=='offload_pair']
    guard(commands==feedback and list(commands[0])==packets[-1] and len(commands)==end['moves']+1 and
          all(r.get('fixed_wrist_reverse_goal' if fixed else 'neutral_shoulder_goal' if neutral else 'paired_support_goal')==q[2] and
              r.get('initial_ticks')==request['initial_ticks'] and (len(r.get('initial_load',[]))==5 and
              r['initial_load'][2]==request['initial_load'][2] if neutral or fixed else r.get('initial_load')==request['initial_load'])
              for r in probes) and
          (unused or len(probes)>=12 and all(r['support_stage']==stage and r['moves']==end['moves'] and
              not (r.get('motion_io') or {}).get('issued') and r['goals']==q and
              all(f[0]==g and not f[1] and not any(f[4:]) for f,g in zip(r['feedback'],q)) for r in probes[-12:])),
          '撤回后的五轴实际目标未连续确认')
    if neutral and stage=='neutral_restored':
        receipt=held_elbow_history(rows,h,previous,directory)
        if receipt is not None:
            p,L=receipt['ticks'],receipt['load']
            source=restored_choice(h,previous,end,p,L,dict(ticks=p,load=L),False,False,directory)
            return dict(source,assist_exhausted_window=receipt)
    p,L=request['initial_ticks'],request['initial_load'][2]
    returned=dict(ticks=end['ticks'],load=end['load'][2])
    if fixed:
        guard(held_relief(h,p[2],q[2],L) and held_relief(h,returned['ticks'][2],q[2],returned['load']) and
              0<h['temps'][2]<47,
              f"肩腕已撤回并保持；3号目标{q[2]}、实测{h['ticks'][2]}、负载{h['load'][2]}。等待原位追近、减载和冷却")
        direct=restored_choice(h,previous,end,p,L,returned,False,False,directory)
        return dict(direct,assist_exhausted_window=dict(goal=q[2],ticks=p,load=L,seq=end['seq']))
    if unused:
        original=original_neutral_anchor(previous,directory,q)
        p,L,returned=original['ticks'],original['load'],original['returned']
    return restored_choice(h,previous,end,p,L,returned,unused,assist_shoulder,directory)


def held_elbow_history(current,h,previous,directory):
    """Recover the original motor wait only if its elbow packet never changed."""
    q=current[-1]['goals']
    plan=previous['assist_neutral_shoulder']
    ref=previous
    expected_start=plan['origin']
    archived=[]
    anchor=None
    while ref and not anchor:
        seq=ref['seq']
        path=directory/f'start4-{seq}.jsonl'
        if not path.is_file():return None
        data=path.read_bytes()
        guard(hashlib.sha256(data).hexdigest()==ref['sha256'],'肘部保持期间父记录变化')
        trace=[json.loads(line) for line in data.splitlines()]
        guard(trace[-1]['seq']==seq and trace[-1]['goals']==trace[-1]['raw_goals']==expected_start,
              '相邻归档之间的保持目标不连续')
        first=next((i for i,r in enumerate(trace) if r.get('elbow_breakaway') and
                    r['elbow_breakaway']['goal']==q[2] and r['goals']==q),None)
        if first is not None:
            anchor=trace[first]
            window=anchor['elbow_breakaway']
            confirmed=(anchor.get('motion_io') or {}).get('confirmed',[])
            guard(first>0 and len(confirmed)==1 and confirmed==trace[first-1].get('motion_io',{}).get('issued') and
                  confirmed[0][:2]==[3,q[2]] and window['position']==anchor['ticks'][2] and
                  52<=window['position']-window['goal']<=56 and anchor['load'][2]>=416 and
                  abs(window['at']-anchor['motion_io']['read_end'])<=.05 and
                  trace[-1]['at']-anchor['at']>=1.5,'原肘部机械窗口的首包、应答或计时不符')
            archived.append(trace[first:])
            break
        archived.append(trace[1:])
        parent=trace[0].get('source') or {}
        if not parent or not 0<parent['seq']<seq or parent['goals'][::2]!=q[::2]:return None
        guard(trace[1]['goals']==parent['goals'],'控制进程未从父目标开始')
        expected_start=parent['goals']
        ref=parent
    if not anchor:return None
    for group in [*reversed(archived),current[1:]]:
        for r in group:
            io=r.get('motion_io') or {}
            guard(r['ids']==[1,2,3,4,5] and r['actual_caps']==[1000]*5 and
                  (r['torque_on'][:5]==[1]*5 or r['phase']=='offload_hold' and not r['feedback_valid']) and
                  r['goals'][::2]==q[::2] and r.get('raw_goals',q)[::2]==q[::2] and
                  len(r['feedback'])==5 and all(r['feedback'][i][0]==q[i] for i in (0,2,4)) and
                  r['feedback'][2][4]==0 and r['load'][2]==(r['feedback'][2][2]&1023) and
                  all(w[0] in (2,4) for w in io.get('issued',[])) and
                  (r is anchor or all(w[0] in (2,4) for w in io.get('confirmed',[]))),
                  '肘部保持期间存在新目标、异常反馈或额外写入')
    # The full improvement must already exist before the shoulder test and still be
    # present at home. Shoulder encoder travel earns no elbow motion credit.
    assess=[r for r in current if r.get('support_stage') in ('neutral_entry','neutral_restored') and
            r.get('phase')=='offload_pair']
    enter=[r for r in assess if r['support_stage']=='neutral_entry']
    back=[r for r in assess if r['support_stage']=='neutral_restored']
    guard(len(enter)>=3 and len(back)>=12,'缺少试验前和回原位后的连续确认')
    p,L=anchor['ticks'],anchor['load'][2]
    stable=[*enter[:3],*back[-12:],current[-1],h]
    if not all(r['goals']==q and held_relief(r,p[2],q[2],L) for r in stable):return None
    guard(all(r['ticks'][2]<=enter[0]['ticks'][2]+1 and r['load'][2]<=enter[0]['load'][2]+8
              for r in stable) and all(r['feedback'][2][0]==q[2] and not r['feedback'][2][1] and
              not any(r['feedback'][2][4:]) for r in stable),'肩腕回程后肘部原有减载未保持')
    return dict(seq=seq,sha256=ref['sha256'],ticks=p,load=L,goal=q[2])


def restored_choice(h,previous,end,p,L,returned,unused,assist_shoulder,directory):
    from scene4 import valid_joint_temperatures
    from assist_splice4 import replay_path
    q=end['goals']
    neutral=previous.get('assist_neutral_shoulder')
    guard(h['actual_caps']==[1000]*5 and valid_joint_temperatures(h['temps'],True,support_only=assist_shoulder) and
          len(h['volts'])==5 and all(5<=v<=5.9 for v in h['volts']) and
          len(h['load'])==5 and all(0<=v<m for v,m in zip(h['load'],(156,265,485,245,145))) and
          h['load']==[f[2]&1023 for f in h['feedback']] and
          all(abs(h['ticks'][k]-end['ticks'][k])<=m for k,m in ((0,4),(1,6),(3,5),(4,4))),
          '撤回后保持原目标，等待肘部实测追近、减载并冷却')
    replay_path(previous['assist_path'],q)
    recovered=held_relief(h,p[2],q[2],L) and held_relief(h,returned['ticks'][2],q[2],returned['load'])
    if assist_shoulder and not recovered:
        tried=previous.get('assist_neutral_stops',[])
        if unused:tried=[s for s in tried if s!=q[2]]
        actual=h['ticks'];loads=h['load']
        gain=end['ticks'][2]-actual[2]
        unloaded=end['load'][2]-loads[2]
        stationary=abs(gain)<=2 and abs(unloaded)<=24
        improving=(gain>0 and unloaded>=8 and 0<=actual[2]-q[2]<=60 and
                   actual[2]<=p[2] and loads[2]<=L and actual[2]<=returned['ticks'][2] and loads[2]<=returned['load'])
        guard((not neutral or unused) and q[2] not in tried and
              6<=actual[1]-q[1]<=22 and (stationary or improving) and 0<=loads[1]<=160 and 320<=loads[2]<465 and
              abs(actual[3]-q[3])<=8 and all(f[0]==g and not f[1] and not any(f[4:]) for f,g in zip(h['feedback'],q)),
              '该肘位的单次肩部试验已使用，或新的原位反馈不符')
        target=q[:]
        target[1]=min(q[1]+12,actual[1]-2)
        support=neutral_wrist_reference(previous,directory,q)
        return dict(goals=q,ticks=actual,trigger_ticks=end['ticks'],assist_next=True,
                    assist_path=previous['assist_path'],assist_path_goals=q,elbow_supply_review=True,
                    stall_load=loads[2],assist_neutral_stops=[*tried,q[2]],
                    pair_handoff_review=dict(seq=end['seq'],goals=q),
                    assist_neutral_shoulder=dict(origin=q,target=target,ticks=actual,load=loads,
                                                 natural_anchor=dict(ticks=p,load=L,returned=returned),
                                                 wrist_support=support['goals'][3],wrist_reference=support))
    guard(recovered and 0<h['temps'][2]<47,'撤回后保持原目标，等待肘部实测追近、减载并冷却')
    return dict(goals=q,ticks=end['ticks'],trigger_ticks=end['ticks'],support_witness=h['ticks'][:],
                assist_direct_path=previous['assist_path'],assist_elbow_credit=p,recheck_load=h['load'][2],
                assist_wait_receipt=dict(ticks=p,load=L),restored_wait=returned,
                elbow_supply_review=True,pair_handoff_review=dict(seq=end['seq'],goals=q))


def neutral_wrist_retry(rows,h,previous,directory):
    """An unread low wrist frame can request independent diagnosis; it is never credited as healthy."""
    plan=previous.get('assist_neutral_shoulder') or {}
    bad,end=rows[-2:]
    q=previous['goals']
    guard(plan.get('origin')==q and not plan.get('return_packets') and not previous.get('neutral_wrist_precheck') and
          h['goals']==h['raw_goals']==q and h['locked']==h['torque_on']==[1]*5 and end['moves']==0 and
          bad['reason']==end['reason']==PAIR_SUPPLY_ENTRY and reviewed_wrist_axis(bad['volts'])==5 and
          all(not r['reason'] and all(5<=v<=5.9 for v in r['volts']) for r in rows[1:-2]) and
          all(r['phase']=='recheck' and r.get('fresh_wrist4_source')==previous['seq'] and
              r.get('pair_handoff_origin')==previous['pair_handoff_review'] for r in rows[1:-1]) and
          all(5<=v<=5.9 for v in end['volts']+h['volts']) and
          not any(bad.get(k) for k in ('pair_handoff_short','fresh_wrist4_samples','rereads','wrist_handoff_reviews',
                                       'wrist5_recheck','wrist5_review','last_anomaly','neutral_wrist_precheck')),
          '缺少未复读腕部的单帧证据，或新腕部预检仍有异常')
    try:d=bytes.fromhex(bad['wrist5_payload'])
    except (ValueError,TypeError,KeyError):raise RuntimeError('缺少5号原始整帧')
    word=lambda address:int.from_bytes(d[address:address+2],'little')
    guard(len(d)==31 and d[0]==d[15]==1 and word(2)==word(27)==q[4] and word(8)==1000 and
          word(16)==bad['ticks'][4] and word(18)==0 and (word(20)&1023)==bad['load'][4] and
          d[22]==round(10*bad['volts'][4]) and d[23]==bad['temps'][4] and 0<d[23]<38 and not any(d[25:27]),
          '5号原始数据与停位回读不符')
    anchor=original_neutral_anchor(previous,directory,q)
    src=restored_choice(h,previous,end,anchor['ticks'],anchor['load'],anchor['returned'],True,True,directory)
    src['neutral_wrist_precheck']=dict(seq=h['seq'],axis=5,volts=bad['volts'][4],
                                      trigger=bad['wrist5_payload'],immediate_reread=False)
    if bad.get('neutral_thermal_retry'):
        guard(not previous.get('neutral_thermal_retry') or previous['neutral_thermal_retry']==bad['neutral_thermal_retry'],
              '温度复核的原回执不符')
        src['neutral_thermal_retry']=bad['neutral_thermal_retry']
    return src


def neutral_thermal_retry(rows,h,previous,directory):
    """Start a fresh full review once, only after an isolated two-degree outlier in a zero-write window."""
    plan=previous.get('assist_neutral_shoulder') or {}
    anchor=original_neutral_anchor(previous,directory,plan['origin']) if plan else None
    bad=rows[-2]
    sampled=rows[1:-1]
    guard(plan and anchor and not plan.get('return_packets') and not previous.get('neutral_thermal_retry') and
          all(r['phase']=='recheck' and not r.get('neutral_thermal_retry') and r.get('fresh_wrist4_source')==previous['seq'] and
              r.get('pair_handoff_origin')==previous['pair_handoff_review'] for r in sampled) and
          len(sampled)>=2 and rows[-1]['moves']==0 and h['goals']==h['raw_goals']==plan['origin'] and
          h['locked']==h['torque_on']==[1]*5,'缺少未下发动作的完整独立温度复测，或新复核已再次失败')
    for r in sampled:
        short=r.get('elbow_short_review') or []
        temp=r['temps'][2]
        outer=r.get('pair_handoff_short') or {}
        guard(len(short)==3 and all(len(v)==4 and 5<=v[0]<=5.9 and 0<v[1]<50 and v[2:]==[0,0] for v in short)
              and 0<temp<50 and len(r['volts'])==5 and all(5<=v<=5.9 for v in r['volts']) and
              set(outer)=={'2','4','5'} and all(len(group)==3 and all(len(v)==4 and
                  5<=v[0]<=5.9 and 0<v[1]<38 and v[2:]==[0,0] for v in group) for group in outer.values()),
              '独立复测出现低压、报警或真实温度越界，保持原目标')
        differences=[abs(v[1]-temp) for v in short]
        if r is bad:
            guard(sorted(differences) in ([0,0,2],[0,1,2],[1,1,2]) and
                  abs(h['temps'][2]-temp)<=1 and abs(rows[-1]['temps'][2]-temp)<=1,
                  '温度偏差未经前后原目标完整帧确认恢复')
        else:
            guard(not r['reason'] and max(differences)<=1 and abs(temp-bad['temps'][2])<=1,
                  '独立温度组出现重复异常，保持原目标')
    next_source=restored_choice(h,previous,rows[-1],anchor['ticks'],anchor['load'],anchor['returned'],True,True,directory)
    next_source['neutral_thermal_retry']=dict(seq=h['seq'],raw=bad['elbow_short_review'],temps=bad['temps'])
    return next_source


def natural_support_recovery(rows,h,previous):
    """A used short support can only resume after later, measured improvement at its final packet."""
    from itertools import takewhile
    from assist_splice4 import replay_path,spliced_path
    prior=previous.get('assist_known_support') or {}
    q=prior.get('goals')
    guard(previous.get('assist_next') and previous.get('elbow_supply_review') and previous.get('assist_path') and
          q and q[2] in previous.get('known_support_stops',[]) and h['reason'] in KNOWN_HELD_STOPS and
          h['goals']==q and all(q[i]==previous['goals'][i] for i in (0,2,4)),
          '缺少已执行的单次相邻支点记录')
    paired_motion(rows,h,previous)
    end=rows[-1]
    frozen=list(takewhile(lambda r:r.get('support_stage')=='known_hold' and r['goals']==q,
                          reversed(rows[1:-2])))
    guard(rows[-2].get('support_stage')=='known_hold' and rows[-2].get('known_support_goal')==q and
          len(frozen)>=12 and end['at']-frozen[-1]['at']>=2. and
          all(r.get('known_support_goal')==q and not r.get('elbow_caught_up') and
              r['moves']==end['moves'] and r.get('initial_ticks')==previous['ticks'] and
              r.get('initial_load',[0]*5)[2]==previous['stall_load'] and not (r.get('motion_io') or {}).get('issued') and
              all(f[0]==g and not f[4] for g,f in zip(q,r['feedback'])) for r in frozen) and
          end['raw_goals']==q and end['locked']==end['torque_on']==[1]*5,
          '最终支撑位置未确认或持位期间发生动作')
    initial=frozen[0]
    # Both the original baseline and the final stationary packet must improve.
    # This prevents crediting movement before the support had reached its destination.
    guard(0<h['temps'][2]<47 and held_relief(h,previous['ticks'][2],q[2],previous['stall_load']) and
          held_relief(h,end['ticks'][2],q[2],end['load'][2]) and all(5<=v<=5.9 for v in h['volts']) and
          h['torque_on']==[1]*5 and h['actual_caps']==[1000]*5 and len(h['feedback'])==5 and
          all(f[0]==g and not f[1] and not any(f[4:]) for g,f in zip(q,h['feedback'])),
          '当前支点等待同时实测追近、减载、冷却和供电恢复，保持原位')
    rec=dict(origin=q,goals=q,ticks=h['ticks'],load=h['load'],initial_ticks=end['ticks'],initial_load=end['load'])
    src=dict(assist_known_recovered=True,assist_recovered=rec,elbow_supply_review=True,goals=q,ticks=end['ticks'],
             assist_known_initial=dict(position=previous['ticks'][2],load=previous['stall_load']),
             trigger_ticks=initial['ticks'],support_witness=h['ticks'][:],
             assist_path_goals=previous['goals'],assist_path=previous['assist_path'])
    replay_path(previous['assist_path'],previous['goals'])
    spliced_path(src,q)
    require_lag_recovery(h,src)
    return src


def recovered_assist(rows,h,previous):
    paired_motion(rows,h,previous)
    end=rows[-2]
    ref=previous['assist_forward']
    q=end['goals']
    receipt=dict(origin=q,goals=q,ticks=end['ticks'],load=end['load'],
                 initial_ticks=ref['initial_ticks'],initial_load=ref['initial_load'])
    src=dict(assist_recovered=receipt)
    steady=rows[-13:-1]
    guard(end.get('elbow_caught_up') is True and end['initial_ticks']==ref['initial_ticks'] and
          end['initial_load']==ref['initial_load'] and len(steady)==12 and
          .18<=steady[-1]['at']-steady[0]['at']<=.4 and q==h['goals'] and
          all(r['phase']=='offload_pair' and r['feedback_valid'] and r['goals']==q and
              all(f[0]==g and not f[1] and not any(f[4:]) for g,f in zip(q,r['feedback'])) and
              all(5<=v<=5.9 for v in r['volts']) for r in steady) and
          all(max(r['ticks'][i] for r in steady)-min(r['ticks'][i] for r in steady)<=2 for i in range(5)),
          '末段均衡支撑或到位记录不完整')
    for r in [*steady,rows[-1],h]:require_lag_recovery(r,src)
    src.update(goals=q,ticks=end['ticks'],trigger_ticks=rows[-1]['ticks'],
               original_curve_goals=previous['original_curve_goals'])
    return src


def cooling_evidence(rows,h,previous):
    """Bind the completed thermal wait to the support that actually unloaded the elbow."""
    from statistics import median
    from trajectory4 import DESK
    q=h['goals']
    tail=rows[-1]
    support=[r for r in rows if r['phase']=='offload_pair']
    cool=[r for r in rows if r['phase']=='assist_cooling']
    guard(previous.get('assist_next') and previous.get('assist_path') and
          tail['reason']==h['reason']==COOL_TIMEOUT and len(support)>=12 and len(cool)>=30 and
          rows[-2]==cool[-1] and support[-1]['at']<=cool[0]['at'] and
          cool[-1]['at']-cool[0]['at']>=119.5 and
          all(0<b['at']-a['at']<=3. for a,b in zip(cool,cool[1:])) and
          tail['moves']==h['moves']==support[-1]['moves']>0 and tail['goals']==tail['raw_goals']==q and
          all(r['phase'] in ('recheck','offload_pair','assist_cooling','fault_hold') and
              r['seq']==h['seq'] and r['pid']==h['pid'] and r['feedback_valid'] and
              r['torque_on']==[1]*5 and r['actual_caps']==[1000]*5 and
              all(r['goals'][i]==previous['goals'][i] for i in (0,2,4)) and
              len(r['feedback'])==5 and all(not f[4] for f in r['feedback']) and
              all(len(w)==3 and w[0] in (2,4) for tag in ('issued','confirmed')
                  for w in (r.get('motion_io') or {}).get(tag) or []) for r in rows[1:]),
          '缺少固定肘部的完整减载和等待记录')
    success=support[-1]
    ref=previous.get('assist_cooling_origin') or dict(initial_ticks=previous['ticks'],initial_load=success['initial_load'])
    guard(success.get('elbow_caught_up') and success['goals']==q and
          ref['initial_ticks']==success['initial_ticks'] and ref['initial_load']==success['initial_load'] and
          (previous.get('assist_cooling_sweep') or ref['initial_load'][2]==previous['stall_load']) and
          support[0]['goals']==previous['goals'],'肩腕减载缺少原始负载和稳定结果')
    rec=dict(ref,goals=q,origin=q,ticks=success['ticks'],load=success['load'])
    for r in [*support[-12:],*cool,tail,h]:
        guard(r['goals']==q and len(r['feedback'])==5 and all(f[0]==g and not f[1] and not any(f[4:])
              for f,g in zip(r['feedback'],q)) and len(r['temps'])==5 and
              all(0<t<(50 if i==2 else 38) for i,t in enumerate(r['temps'])) and
              all(0<=v<m for v,m in zip(r['load'],(156,265,485,245,145))),'冷却期间目标、状态或承重变化')
        require_lag_recovery(r,dict(assist_recovered=rec))
    for r in cool:
        short=r.get('elbow_short_review') or []
        guard(r['moves']==tail['moves'] and r['locked']==[1]*5 and r['raw_goals']==q and
              len(short)==3 and all(len(v)==4 and 5<=v[0]<=5.9 and 0<v[1]<50 and v[2:]==[0,0] for v in short),
              '冷却期间缺少固定目标或独立温度复读')
    recent=cool[-5:]
    def confirmed_temp(r):return median([r['temps'][2],*[s[1] for s in r['elbow_short_review']]])
    guard(all(max(t)-min(t)<=1 for t in ([r['temps'][2],*[s[1] for s in r['elbow_short_review']]] for r in recent)) and
          median(confirmed_temp(r) for r in recent)<=median(confirmed_temp(r) for r in cool[:5]) and
          h['temps'][2]<=max(confirmed_temp(r) for r in recent)+1,'减载后温度仍在上升')
    src=dict(goals=q,ticks=tail['ticks'],trigger_ticks=success['ticks'],assist_cooling_origin=ref,
             assist_cooling_receipt=rec,assist_path_goals=previous.get('assist_path_goals',previous['goals']))
    if h['temps'][2]<47:return dict(src,assist_recovered=rec)
    guard(not previous.get('assist_cooling_sweep') and not previous.get('assist_pair_return')
          and q[1]<=DESK[1] and q[3]<=DESK[3] and
          (q[1]<DESK[1] or q[3]<DESK[3]),'已完成本次减载的剩余肩腕行程')
    return dict(src,assist_cooling_sweep=True,assist_next=True)


def shoulder_return_evidence(rows,h,previous):
    origin=previous['goals']
    tail=rows[-1]
    target=tail['goals']
    guard(h['reason']=='axis 2 not following','不是肩部返程滞后')
    probes=paired_motion(rows,h,previous)
    shoulder=max(r['goals'][1] for r in probes)
    qualified=[r for r in probes if r['goals'][1]==shoulder and all(
        f[0]==g and not f[1] and not any(f[4:]) for f,g in zip(r['feedback'],r['goals'])) and
        abs(r['ticks'][1]-shoulder)<=8]
    guard(qualified and shoulder>origin[1] and shoulder<=tail['ticks'][1] and target[1]<shoulder,
          '肩部没有已实测到位的外展支点')
    support=qualified[-1]
    reverse=[r for r in probes if r['at']>=support['at']]
    guard(reverse and max(abs(r['ticks'][1]-support['ticks'][1]) for r in reverse)<=3 and
          all(a['goals'][1]>=b['goals'][1] for a,b in zip(reverse,reverse[1:])) and
          tail['load'][1]-support['load'][1]>=40 and
          abs(target[1]-tail['ticks'][1])>abs(shoulder-support['ticks'][1])+6 and
          tail['torque_on']==tail['locked']==[1]*5,'缺少肩部原地返程滞后与负载回升的证据')
    return dict(goals=target,ticks=tail['ticks'],trigger_ticks=rows[-2]['ticks'],
                original_curve_goals=previous.get('original_curve_goals',origin),
                assist_support={k:support[k] for k in ('goals','ticks','load')})


def forward_temperature_evidence(rows,h,previous):
    probes=paired_motion(rows,h,previous)
    tail,held=rows[-1],rows[-2]
    anchor=probes[-1]
    a=held.get('last_anomaly') or {}
    before=anchor['temps'][2]
    seen=held['temps'][2]
    samples=a.get('samples') or []
    guard(h['reason']==str(('承重肘部温度变化待复核',before,seen)) and
          anchor.get('support_stage')=='forward' and previous.get('assist_support') and
          a.get('id')==3 and a.get('state')==0 and a.get('temp')==seen and
          0<seen<47 and 0<before<47 and tail['temps'][2]==before and
          tail['goals']==held['goals']==anchor['goals'] and
          len(samples)==3 and 0<samples[0][0]<samples[1][0]<samples[2][0]<=250 and
          all(len(r)==5 and 5<=r[1]<=5.9 and r[2]==before and r[3:]==[0,0] for r in samples)
          and 0<=tail['at']-a['at']<=.5 and tail['feedback'][2][4:]==[0,0] and
          all(0<=v<cap for v,cap in zip(tail['load'],(156,265,485,245,145))),
          '未确认外展中孤立温度读数已恢复')
    forward=[r for r in probes if r.get('support_stage')=='forward']
    inherited=previous.get('assist_forward') or dict(path_start=forward[0]['goals'],origin=anchor['origin'],
                                                    initial_ticks=anchor['initial_ticks'],initial_load=anchor['initial_load'])
    return dict(goals=tail['goals'],ticks=tail['ticks'],trigger_ticks=held['ticks'],
                original_curve_goals=previous.get('original_curve_goals',previous['goals']),
                assist_forward=dict(inherited,stage='forward'),
                assist_support=previous['assist_support'])


def evidence(h,request,directory=None,*,receipt=None,legacy_cleanup=None,assist_elbow=False,assist_shoulder=False,watch_shoulder=False,shoulder_observed=False,optical_shoulder=False,relieve_pitch=False):
    directory=Path(directory or BASE/'offline/v4/records')
    seq=h['seq']
    guard(not assist_shoulder or assist_elbow and h.get('controller')=='cold-start4','缺少原肩腕撤回保持记录')
    if relieve_pitch:
        guard(h.get('controller')=='cold-start4','缺少本次肩部持位记录')
        return continued_evidence(h,request,receipt,legacy_cleanup,directory,assist_elbow,assist_shoulder,
                                  watch_shoulder,shoulder_observed,optical_shoulder,relieve_pitch=True)
    if watch_shoulder:
        guard(h.get('controller')=='cold-start4','缺少现场观察所需的五轴持位记录')
        options=dict(watch_shoulder=True,shoulder_observed=shoulder_observed)
        if optical_shoulder:options['optical_shoulder']=True
        return continued_evidence(h,request,receipt,legacy_cleanup,directory,assist_elbow,assist_shoulder,**options)
    guard(not (shoulder_observed or optical_shoulder),'缺少肩部验证请求')
    if h.get('controller')=='cold-start4':return continued_evidence(h,request,receipt,legacy_cleanup,directory,assist_elbow,assist_shoulder)
    guard(not assist_elbow,'缺少带载肘部的保持记录')
    guard(h.get('active') and h.get('feedback_valid') and request.get('session')==h.get('session') and
          request.get('cmd')=='show4' and request.get('style')=='lift-return' and request.get('seq')==seq,
          'V4 原场景请求已变化')
    candidates=sorted(directory.glob('show-*.jsonl'),key=lambda p:p.name,reverse=True)
    guard(candidates,'缺少 V4 运动记录')
    path=candidates[0]
    data=path.read_bytes()
    rows=[json.loads(x) for x in data.splitlines()]
    guard(len(rows)>=3,'缺少抬头过程')
    first,rise,hot=rows[0],rows[1:-1],rows[-1]
    guard(first.get('phase')=='read' and first['seq']<seq and hot['phase']=='fault_hold' and hot['seq']==seq
          and hot['reason']==REASON and all(r['phase']=='rise' and r['seq']==seq and r['torque_on']==[1]*5
          and r['actual_caps']==[1000]*5 and min(r['volts'])>=5 and max(r['volts'])<=5.9 for r in rise)
          and first['goals']==rise[0]['goals'] and rise[-1]['goals']==hot['goals']
          and rise[-1]['moves']==hot['moves']>first['moves'] and hot['torque_on']==[1]*5
          and hot['actual_caps']==[1000]*5 and all(f[4]==0 for f in hot['feedback'])
          and WRIST5_LOW_ALARM_RAW<hot['volts'][4]*10<50 and all(5<=v<=5.9 for v in hot['volts'][:4]),
          '上次抬头并非单一的 5 号电压故障')
    newest=h.get('last_anomaly') or {}
    anomaly=hot.get('sensor_anomaly') or hot.get('last_anomaly') or newest
    if not (anomaly.get('id')==5 and abs(anomaly.get('at',0)-hot['at'])<=.25):
        archived=json.loads((directory/'reboot-lift-voltage.json').read_text(encoding='utf8'))
        guard(archived.get('source')==path.name and archived.get('seq')==seq and
              all(archived['trigger'].get(k)==hot.get(k) for k in ('phase','at','volts','ticks','goals','moves','reason')),
              '独立读数与原运动记录不匹配')
        anomaly=archived['axis5_readback']
    samples=anomaly.get('samples') or []
    guard(anomaly.get('id')==5 and anomaly.get('volts')==hot['volts'][4] and anomaly.get('state')==0
          and 0<=hot['at']-anomaly['at']<=.25 and len(samples)==3 and all(len(row)==5 for row in samples)
          and 0<samples[0][0]<samples[1][0]<samples[2][0]<=200 and classify([r[1:] for r in samples])=='recovered',
          '上次腕部异常缺少三次独立恢复读数')
    src=dict(kind='rise',seq=seq,owner_seq=first['seq'],session=h['session'],owner_session=h['cold_origin'],
             pid=h['pid'],start_goals=first['goals'],goals=hot['goals'],ticks=hot['ticks'],moves=hot['moves'],
             sha256=hashlib.sha256(data).hexdigest(),artifact=path.name,anomaly=anomaly)
    display_hold(h,src)
    return src
