"""Single-use handoffs from measured load-bearing holds, on axes 1–5."""
from dataclasses import dataclass,replace
import hashlib
import json
import math
import os
from pathlib import Path
import secrets
import signal
import sys
import time

import witness_entry4 as entry
from lamp_arm import BASE,guard,load,store
from observe_held import classify
from powerwatch4 import identify,independent,sample
from servo import bus
from start4 import REQUEST,STATE,dispatch,proc_start

OLD=1798292056001236132
Q=[2021,1555,2898,2325,2636]
P=[2025,1580,2924,2325,2633]
CAP_LOAD=[52,220,224,8,40]  # Maximum of final trace and stationary rereads, plus eight raw counts.
REASON='witness approach tracking'
OUTCOME=dict(phase='fault_hold',mode='pause',reason=REASON,moves=27,look_reached=False)
TICKET='witness-retry.json'
SCRIPT=Path(__file__).resolve()

@dataclass(frozen=True)
class Hold:
    seq:int
    goals:list
    positions:list
    max_load:list
    moves:int
    reason:str
    trace_phase:str
    predecessor_cmd:str
    predecessor_ticket:str
    cmd:str
    ticket:str
    worker_flag:str
    monitor_flag:str
    phase:str='fault_hold'
    trace_end:str='fault_hold'

    def outcome(self):
        return dict(phase=self.phase,mode='pause',reason=self.reason,moves=self.moves,look_reached=False)

RETRY=Hold(OLD,Q,P,CAP_LOAD,27,REASON,'rise','witness4',entry.TICKET,
           'witness_retry4',TICKET,'--run','--monitor')
GROUP=Hold(1798292404650342752,[2021,1553,2898,2357,2636],[2025,1580,2924,2359,2631],
           [48,232,224,32,56],40,'shoulder recovery feedback','witness_shoulder_reload','witness_retry4',
           TICKET,'witness_group4','witness-group.json','--group-run','--group-monitor')
PLANS=('relieve','coordinated')
FREE=Hold(1798292704325934592,[2021,1558,2898,2381,2636],[2025,1580,2924,2380,2631],
          [48,192,224,8,56],57,'group did not track; new shoulder and elbow demand withdrawn',
          'group_restore','witness_group4',GROUP.ticket,'witness_group4','witness-free-start.json',
          '--free-run','--free-monitor',phase='pause',trace_end='group_relieved')
WITHDRAW=Hold(1798293032039252072,[2021,1555,2889,2392,2636],[2025,1580,2923,2394,2631],
              [48,216,288,32,56],20,'recurring voltage','group_pull','witness_group4',FREE.ticket,
              'witness_withdraw4','witness-withdraw.json','--withdraw-run','--withdraw-monitor')
REVIEW=Hold(1798293280047311399,[2021,1558,2898,2392,2636],[2025,1580,2923,2394,2631],
            [88,200,232,112,112],9,'肩、肘新增偏差已撤回，五轴保持扭矩','withdraw','witness_withdraw4',
            WITHDRAW.ticket,'witness_reviewed4','witness-reviewed.json','--review-run','--review-monitor',
            phase='pause',trace_end='pause')
TRANSFER=Hold(1798350995423081141,[2021,1558,2898,2418,2636],[2025,1562,2913,2420,2635],
              REVIEW.max_load,85,'free trial did not track; added demand withdrawn at measured posture',
              'group_restore',REVIEW.cmd,REVIEW.ticket,'witness_transfer4','witness-transfer.json',
              '--transfer-run','--transfer-monitor',phase='pause',trace_end='group_relieved')
AFTER_REFUSAL=replace(TRANSFER,ticket='witness-transfer-retry.json',
                      worker_flag='--transfer-retry-run',monitor_flag='--transfer-retry-monitor')
DIAGNOSTIC=replace(TRANSFER,cmd='witness_diagnose4',ticket='witness-transfer-diagnostic.json',
                   worker_flag='--transfer-diagnostic-run',monitor_flag='--transfer-diagnostic-monitor')
PARENTS={GROUP.seq:RETRY,FREE.seq:GROUP,WITHDRAW.seq:FREE,REVIEW.seq:WITHDRAW,TRANSFER.seq:REVIEW}
BY_PLAN={None:RETRY,'relieve':GROUP,'coordinated':GROUP,'free-start':FREE,'withdraw':WITHDRAW,
         'resume-lift':REVIEW,'transfer-lift':TRANSFER,'retry-transfer':AFTER_REFUSAL,'diagnose-transfer':DIAGNOSTIC}
FULL_CAPTURE=(REVIEW,TRANSFER)
DIRECT_DWELL=(WITHDRAW,)+FULL_CAPTURE
BY_FLAG={flag:hold for hold in BY_PLAN.values() for flag in (hold.worker_flag,hold.monitor_flag)}


def recorded(path=None,hold=RETRY):
    if path is None:path=BASE/'offline/v4/records'/f'witness-{hold.seq}.jsonl'
    lines=path.read_text(encoding='utf8').splitlines()
    if len(lines)<2:return False
    a,b=map(json.loads,lines[-2:])
    if hold is FREE:
        pulled=[2021,1555,2884,2381,2636]
        stages=[json.loads(line) for line in lines[:-2]]
        catch=next((i for i,h in enumerate(stages) if h.get('phase')=='group_catch' and
                    h.get('moves')==41 and h.get('goals')==pulled and h.get('feedback_valid')),None)
        if catch is None or not any(h.get('phase')=='group_restore' and h.get('moves')==41 and
                                     h.get('goals')==pulled for h in stages[catch+1:]):return False
        if (not b.get('feedback_valid') or b.get('torque_on')!=[1]*5 or b.get('actual_caps')!=[1000]*5
                or len(b.get('feedback') or [])!=5 or any(len(r)!=6 or r[0]!=q or r[1] or any(r[4:])
                    for r,q in zip(b['feedback'],hold.goals))):return False
    if hold is REVIEW:
        if (b.get('confirmed_moves')!=hold.moves or b.get('feedback_valid') is not True or
                b.get('torque_on')!=[1]*5 or b.get('locked')!=[1]*5 or b.get('raw_goals')!=hold.goals or
                b.get('actual_caps')!=[1000]*5 or len(b.get('feedback',[]))!=5 or
                any(len(r)!=6 or r[0]!=q or r[1] or any(r[4:]) for r,q in zip(b['feedback'],hold.goals))):
            return False
    if hold is TRANSFER:
        initial=json.loads(lines[0])
        if (initial.get('phase')!='group_pull' or initial.get('goals')!=REVIEW.goals or initial.get('moves')!=0
                or b.get('feedback_valid') is not True or b.get('torque_on')!=[1]*5 or
                b.get('actual_caps')!=[1000]*5 or b.get('motion_io',{}).get('feedback_goals')!=hold.goals or
                len(b.get('feedback',[]))!=5 or any(len(r)!=6 or r[0]!=q or r[1] or any(r[4:])
                    for r,q in zip(b['feedback'],hold.goals))):return False
    positions=a.get('ticks')==b.get('ticks')==hold.positions
    if hold is WITHDRAW:
        # The wrist coasted two more counts after the terminal capture.
        # Attest the original stopped packet independently of the live hold.
        positions=(a.get('ticks')==[2025,1580,2923,2391,2631] and
                   b.get('ticks')==[2025,1580,2923,2392,2631])
        initial=json.loads(lines[0])
        if (initial.get('goals')!=FREE.goals or initial.get('moves')!=0 or
                b.get('volts',[])[-1:]!=[4.2] or b.get('feedback_valid') is not False):return False
    return (a.get('phase')==hold.trace_phase and a.get('feedback_valid') is True and
            a.get('torque_on')==[1]*5 and a.get('goals')==b.get('goals')==hold.goals and
            positions and a.get('moves')==b.get('moves')==hold.moves and
            b.get('look_reached') is False and b.get('phase')==hold.trace_end and b.get('reason')==hold.reason)


def matches_process(pid,oldjob,hold=RETRY,*,owner_flag=None):
    try:
        proc=Path('/proc')/str(pid)
        args=[os.fsdecode(arg) for arg in (proc/'cmdline').read_bytes().split(b'\0') if arg]
        if len(args)<3 or 'python' not in Path(args[0]).name or (proc/'exe').resolve()!=Path(args[0]).resolve():
            return False
        script=((proc/'cwd')/args[1]).resolve()
        if owner_flag:return script==SCRIPT and args[2:]==[owner_flag,oldjob['claim']['nonce']]
        parent=TRANSFER if hold in (AFTER_REFUSAL,DIAGNOSTIC) else PARENTS.get(hold.seq)
        if parent:
            return script==SCRIPT and args[2:]==[parent.worker_flag,oldjob['claim']['nonce']]
        return script==Path(entry.__file__).resolve() and len(args)==3 and json.loads(args[2])==oldjob
    except (ValueError,IndexError,OSError):
        return False


def fixed(h,hold=RETRY):
    positions=h.get('ticks')
    same_pose=positions==hold.positions
    if hold is GROUP and isinstance(positions,list) and len(positions)==5:
        # The stationary roll encoder was 2631 at stop and 2632 in eight
        # subsequent fresh checks with the same written and internal goal.
        same_pose=positions[:4]==hold.positions[:4] and positions[4] in (2631,2632)
    if hold in (FREE,WITHDRAW) and isinstance(positions,list) and len(positions)==5:
        same_pose=all(type(v) is int and abs(v-p)<=1 for v,p in zip(positions,hold.positions))
    if hold is TRANSFER and isinstance(positions,list) and len(positions)==5:
        same_pose=(all(type(v) is int for v in positions) and abs(positions[0]-hold.goals[0])<=8
                   and abs(positions[4]-hold.goals[4])<=10
                   and all(abs(positions[k]-hold.positions[k])<=1 for k in (1,2,3)))
    if hold is DIAGNOSTIC and isinstance(positions,list) and len(positions)==5:
        same_pose=(all(type(v) is int for v in positions) and abs(positions[0]-hold.goals[0])<=8
                   and abs(positions[4]-hold.goals[4])<=10 and abs(positions[3]-hold.goals[3])<=10
                   and all(abs(positions[k]-hold.positions[k])<=2 for k in (1,2)))
    if hold is REVIEW and isinstance(positions,list) and len(positions)==5:
        # After hours of holding, the actual shoulder and elbow may have
        # settled towards their targets. Verify this family of held poses.
        same_pose=(all(type(v) is int for v in positions) and
                   all(abs(positions[k]-hold.goals[k])<=limit for k,limit in ((0,9),(3,14),(4,14))) and
                   -1<=positions[1]-hold.goals[1]<=24 and -1<=positions[2]-hold.goals[2]<=27)
    guard(same_pose and h.get('raw_goals')==h.get('goals')==hold.goals and
          h.get('locked')==h.get('torque_on')==[1]*5 and h.get('actual_caps')==[1000]*5 and
          len(h.get('feedback') or [])==5 and all(len(r)==6 and r[0]==q and not r[1] and not any(r[4:])
              for r,q in zip(h['feedback'],hold.goals)),'五轴原位保持反馈发生变化')


def ancestors(get,hold):
    tickets={}
    parent=PARENTS.get(hold.seq)
    while parent:
        tickets[parent.predecessor_ticket]=get(parent.predecessor_ticket)
        parent=PARENTS.get(parent.seq)
    return tickets


def lineage(h,prior,old,now,hold=RETRY,earlier=None,*,pose=None):
    job=old['job']
    claim=job['claim']
    parent=PARENTS.get(hold.seq)
    if parent:
        source_claim=lineage(job['source'],job['previous'],earlier[parent.predecessor_ticket],job['source']['at'],
                             parent,earlier)
        guard(claim.get('witness_seq')==parent.seq and claim.get('prior_pid')==job['source']['pid'] and
              claim.get('prior_seq')==job['previous']['seq'],'原五轴恢复凭证不符')
        if hold is FREE:guard(claim.get('mode')=='coordinated','先前联动方案不符')
        if hold is WITHDRAW:guard(claim.get('mode')=='free-start','先前脱离保持位的凭证不符')
        if hold is REVIEW:guard(claim.get('mode')=='withdraw' and old.get('electrical_review',{}).get('rounds',0)>=12,
                                '先前减载的电压复测凭证不符')
        if hold is TRANSFER:
            receipt=old.get('electrical_review') or {}
            capture=job.get('passive_review') or {}
            guard(claim.get('mode')=='resume-lift' and receipt.get('rounds',0)>=12 and receipt.get('seconds',0)>=4
                  and len(receipt.get('minimum_volts',[]))==2 and all(5<=v<=5.9 for v in receipt['minimum_volts'])
                  and capture.get('seq')==parent.seq and capture.get('pid')==job['source']['pid']
                  and capture.get('seconds',0)>=120 and capture.get('samples',0)>=150,'先前联动复测凭证不符')
    else:
        source_claim=entry.lineage(job['source'],job['previous'],job['source']['at'])
    guard(old.get('status')=='accepted' and claim.get('cmd')==hold.predecessor_cmd and
          claim.get('seq')==hold.seq and source_claim==job['origin'] and
          claim['session']==job['origin']['session']==h.get('session') and h.get('seq')==hold.seq and
          h.get('controller')=='witness4' and h.get('active') and h.get('feedback_valid') and
          (h.get('phase')==hold.phase or hold is FREE and prior!=claim and prior.get('cmd')=='dark' and
           h.get('phase')=='dark') and h.get('reason')==hold.reason and h.get('moves')==hold.moves and
          h.get('look_reached') is False and h.get('five_only') and h.get('ids')==entry.IDS and
          h.get('last_witness')==dict(phase=hold.phase,reason=hold.reason,moves=hold.moves,look_reached=False,seq=hold.seq) and
          type(h.get('pid')) is int and h['pid']>1 and 0<=now-h['at']<1.5,'恢复来源与上次实测不符')
    if prior==claim:
        guard(h.get('stop_ack_seq') is None and h.get('stop_receipt') is None,'停止回执已变化')
    else:
        guard(entry.check_stop(prior,claim) and h.get('stop_receipt')==prior and
              h.get('stop_ack_seq')==prior['seq'],'请求已变化')
    fixed(h,pose or hold)
    return claim


def ready(fd,check,snapshot,reread,hold=RETRY):
    h=snapshot(fd)
    fixed(h,hold)
    low=[axis for axis,v in zip(entry.IDS,h['volts']) if v<5]
    if low:
        for axis in low:
            check()
            guard(axis in (4,5) and classify(reread(fd,axis))=='recovered','启动电压复读未恢复')
        guard(len(low)==1 and min(h['volts'])>=4.5,'已复读深度或多轴电压异常')
        check()
        h=snapshot(fd)
        fixed(h,hold)
    guard(len(h['volts'])==len(h['temps'])==len(h['load'])==5 and
          5<=min(h['volts'])<=max(h['volts'])<=5.9 and 0<min(h['temps'])<=max(h['temps'])<38 and
          all(0<=v<=ceiling for v,ceiling in zip(h['load'],hold.max_load)),'保持位置的温度、电压或负载已变化')
    return h


def withdrawal_ready(fd,check,snapshot,reread,clock,hold=WITHDRAW):
    """Qualify the two wrists on every round; a bad reply ends this ticket."""
    first={}
    latest={}
    lows=[5.9,5.9]
    rounds=0
    positions=None
    last=None
    def full():
        nonlocal positions
        check()
        try:h=snapshot(fd)
        except (OSError,RuntimeError) as exc:
            raise RuntimeError(f'全帧 read_error，{exc}') from exc
        try:
            fixed(h,hold)
            guard(len(h['load'])==len(h['temps'])==len(h['volts'])==5 and
                  5.0<=min(h['volts'])<=max(h['volts'])<=5.9 and 0<min(h['temps'])<=max(h['temps'])<38 and
                  all(0<=load<=cap for load,cap in zip(h['load'],hold.max_load)),
                  '五轴电压、温度或负载异常')
            if positions is not None:
                guard(all(abs(p-now)<=1 for p,now in zip(positions,h['ticks'])),'复测期间姿势发生变化')
        except (RuntimeError,KeyError,TypeError,ValueError,IndexError) as exc:
            raise RuntimeError(f'{exc}；{full_failure_detail(h,hold,positions)}') from exc
        if positions is None:positions=h['ticks'][:]
        for j in range(2):lows[j]=min(lows[j],h['volts'][3+j])
        return h
    while True:
        full()
        for j,axis in enumerate((4,5)):
            check()
            try:replies=reread(fd,axis)
            except (OSError,RuntimeError) as exc:
                raise RuntimeError(f'{axis} 号独立复读 read_error，{exc}') from exc
            category=classify(replies)
            if category!='recovered':
                raise RuntimeError(f'{axis} 号独立复读 {category}，三帧 [V,°C,status,moving]={repr(replies)[:240]}')
            lows[j]=min(lows[j],*(row[0] for row in replies))
            latest[axis]=clock.monotonic()
            if axis not in first:first[axis]=latest[axis]
        h=full()
        end=clock.monotonic()
        guard(last is None or 0<end-last<=.8,'连续复测时序中断')
        last=end
        rounds+=1
        span=min(latest[i]-first[i] for i in (4,5))
        if span>=4.0 and rounds>=12:
            check()
            return dict(h,withdraw_review=dict(seconds=span,rounds=rounds,minimum_volts=lows,end_mono=end))
        clock.sleep(.10)


def full_failure_detail(h,hold,positions):
    """Describe the rejected snapshot without reading or changing any registers."""
    lines=[]
    def field(name,k):
        values=h.get(name)
        return values[k] if isinstance(values,(list,tuple)) and len(values)>k else None
    for k in range(5):
        v,t,load,p,g,raw,locked,torque,cap,fb=(field(name,k) for name in
            ('volts','temps','load','ticks','goals','raw_goals','locked','torque_on','actual_caps','feedback'))
        speed,status,moving=(fb[1],fb[4],fb[5]) if isinstance(fb,(tuple,list)) and len(fb)==6 else (None,None,None)
        reasons=[]
        if any(type(x) not in (float,int) or not math.isfinite(x) for x in (v,t,load,p,speed,status,moving)):
            reasons.append('incomplete_or_invalid')
        else:
            if v<5:reasons.append('low_voltage')
            if v>5.9:reasons.append('high_voltage')
            if not 0<t<38:reasons.append('temperature')
            if not 0<=load<=hold.max_load[k]:reasons.append('load')
            if status:reasons.append('alarm')
            if speed or moving:reasons.append('moving')
            if positions is not None and abs(p-positions[k])>1:reasons.append('pose_drift')
        if (not isinstance(fb,(tuple,list)) or not fb or
            g!=hold.goals[k] or raw!=g or fb[0]!=g or locked!=1 or torque!=1 or cap!=1000):
            reasons.append('register_mismatch')
        line=f'{k+1}号 [V,°C,status,moving,speed,load,ticks]=[{v},{t},{status},{moving},{speed},{load},{p}]'
        lines.append((','.join(reasons),line))
    failures=[name+' '+line for name,line in lines if name]
    return '全帧 '+(' / '.join(failures) if failures else 'pose_or_shape '+ ' / '.join(line for _,line in lines))


def passive_review(h,now,previous=None,directory=None,*,hold=REVIEW):
    """Validate the entire contiguous capture, including any atomic extensions."""
    if directory is None:directory=BASE/'offline/v4/records'
    paths=sorted(directory.glob('voltage-retest-*.json'),
                 key=lambda p:int(p.stem.rsplit('-',1)[1]))
    guard(paths,'缺少 5 号连续电压复测记录')
    path=paths[-1]
    d=json.loads(path.read_text(encoding='utf8'))
    rows=d['readings']
    guard(hold in FULL_CAPTURE and d['seq']==hold.seq==h['seq'] and d['pid']==h['pid'] and d['seconds']>=120 and
          not d['alarms'] and d['samples']==len(rows)>=150,'5 号复测不足 120 秒或来源不符')
    first,last=rows[0][0],rows[-1][0]
    guard(abs(first-d['start'])<=1.5 and last-first>=119.5 and 0<=now-last<=8,
          '5 号连续复测已过期或数据时长不足')
    events=d['events']
    verified=[]
    for e in events:
        at=e['at']
        replies=e['replies']
        guard(e['axis']==5 and d['start']<=at<=last+.5 and 4.5<=e['raw_volts']<5 and
              e['result']=='recovered' and classify(replies)=='recovered' and
              all(len(r)==4 and 5<=r[0]<=5.9 and 0<r[1]<38 and r[2:]==[0,0] for r in replies) and
              last-at>=30 and (not verified or at-verified[-1][0]>=2),
              '5 号电压在复测中反复异常或独立读取未恢复')
        verified.append((at,e['raw_volts']))
    newer=(h.get('wrist_rechecks') or {}).get('5') or {}
    if newer.get('at',0)>=d['start']:
        guard(verified and newer['at']==verified[-1][0], '5 号存在本复测记录以外的异常')
    ref=h['ticks']
    low=5.9
    prior=None
    previous_low=None
    for row in rows:
        at,v,temp,alarm,positions,goals,loads=row
        guard(math.isfinite(at) and (prior is None or 0<at-prior<=.8) and
              4.5<=v<=5.9 and 0<temp<38 and alarm==0 and goals==hold.goals and
              len(positions)==len(loads)==len(ref)==5,'5 号长时复测有断点或异常')
        if v<5:
            guard((previous_low is None or at-previous_low>=2) and
                  any(abs(at-t)<=.5 and v==raw for t,raw in verified),
                  '5 号低读数重复或缺少同期独立复读')
            previous_low=at
        if at>=last-30:
            guard(v>=5 and all(type(p) is int and abs(p-q)<=1 for p,q in zip(positions,ref)),
                  '最后 30 秒位置或电压不稳定')
        low=min(low,v)
        prior=at
    def digest(items):
        return hashlib.sha256(json.dumps(items,separators=(',',':')).encode()).hexdigest()
    if previous is not None:
        n=previous['samples']
        guard(previous['artifact']==path.name and previous['start']==d['start'] and n<=len(rows) and
              previous['digest']==digest(rows[:n]) and previous['event_count']<=len(events) and
              previous['events_digest']==digest(events[:previous['event_count']]),
              '5 号连续复测记录被替换或缩短')
    return dict(seq=d['seq'],pid=d['pid'],start=d['start'],last_at=last,seconds=d['seconds'],
                samples=len(rows),minimum=low,last_ticks=rows[-1][4],artifact=path.name,
                digest=digest(rows),event_count=len(events),events_digest=digest(events))


def recover(job,get,put,*,dispatch,clock,service,alive,start,hold=RETRY):
    """Recreate monitoring only. The former accepted motion is never replayed."""
    c=job['claim']
    with dispatch():
        ticket=get(hold.ticket)
        if ticket.get('job')!=job or ticket.get('status') in ('accepted','refused','observe-only','sampling','qualified'):return
        if get(REQUEST)==c:
            if entry.vacant(service()):put(REQUEST,job['previous'])
            else:put(REQUEST,dict(cmd='stop',seq=clock.time_ns(),session=c['session'],stamp=clock.monotonic()))
        if alive(c['prior_pid']) is None and entry.vacant(service()):
            put(hold.ticket,dict(job=job,status='observe-only'))
            start(SCRIPT,hold.monitor_flag,c['nonce'])


def refusal_source(refused,h,prior,accepted,earlier):
    """Match a validating worker's recorded refusal and its read-only fallback."""
    guard(refused.get('status')=='refused' and isinstance(refused.get('error'),str) and refused['error']
          and 'electrical_review' not in refused,'缺少此前直接复测的拒绝回执')
    job=refused['job']
    source=job['source']
    c=job['claim']
    origin=lineage(source,job['previous'],accepted,source['at'],TRANSFER,earlier)
    capture=job.get('passive_review') or {}
    guard(origin==job['origin']==prior==job['previous'] and c.get('cmd')==TRANSFER.cmd and
          c.get('mode')=='transfer-lift' and 'retry_of' not in c and
          c.get('session')==h['session']==source['session'] and c.get('witness_seq')==TRANSFER.seq and
          c.get('prior_seq')==prior['seq']<c['seq'] and c.get('prior_pid')==source['pid']!=h['pid']
          and c.get('prior_start') and len(c.get('nonce',''))==32 and capture.get('pid')==source['pid']
          and capture.get('seq')==TRANSFER.seq and capture.get('seconds',0)>=120 and capture.get('samples',0)>=150,
          '此前拒绝接管的来源或恢复监测进程不符')
    data=json.dumps(refused,sort_keys=True,separators=(',',':')).encode()
    return dict(seq=c['seq'],digest=hashlib.sha256(data).hexdigest())


def diagnostic_proof(ticket,h,now,refusal,prior,born):
    from witness_direct4 import validate_direct
    job=ticket.get('job') or {}
    c=job.get('claim') or {}
    guard(ticket.get('status')=='qualified' and ticket.get('pid')==h['pid'] and ticket.get('born')==born
          and job.get('origin')==job.get('previous')==prior and job.get('prior_refusal')==refusal
          and c.get('cmd')==DIAGNOSTIC.cmd and c.get('mode')=='diagnose-transfer' and c.get('session')==h['session']
          and c.get('witness_seq')==TRANSFER.seq and c.get('seq',0)>refusal['seq']
          and 0<=now-ticket['finished_at']<=30,'独占诊断未通过、监测进程已变更或报告已过期')
    result=ticket.get('diagnostic') or {}
    guard(result.get('passed') is True and result.get('artifact')==f"direct-wrist-{c['seq']}.jsonl"
          and result.get('summary')==f"direct-wrist-{c['seq']}.json",'独占诊断有异常或文件不符')
    proof=validate_direct(result,h,now)
    guard(proof['seq']==TRANSFER.seq and proof['pid']==h['pid'] and proof['samples']>=150 and
          proof['seconds']>=120 and proof['start']>c['seq']/1e9 and
          all((h.get('wrist_rechecks',{}).get(str(axis)) or {}).get('at',0)<=proof['last_at']
              for axis in (4,5)), '独占诊断后有新异常或诊断报告与原位不符')
    return proof


def attended(get,put,*,dispatch,clock=time,service=entry.unit,alive=proc_start,plan=None,
             matching=None,trace=None,stop=entry.stop_observer,start=entry.start_unit):
    guard(plan in BY_PLAN,'无效的恢复方案')
    slot=BY_PLAN[plan]
    hold=TRANSFER if slot in (AFTER_REFUSAL,DIAGNOSTIC) else slot
    if trace is None:trace=lambda:recorded(hold=hold)
    job=None
    try:
        with dispatch():
            h,prior,old=get(STATE),get(REQUEST),get(hold.predecessor_ticket)
            earlier=ancestors(get,hold)
            diagnostic=get(DIAGNOSTIC.ticket) if slot is AFTER_REFUSAL else None
            pose=DIAGNOSTIC if diagnostic or slot is DIAGNOSTIC else hold
            origin=lineage(h,prior,old,clock.time(),hold,earlier,pose=pose)
            pid=h['pid']
            born=alive(pid)
            owner=old
            if slot in (AFTER_REFUSAL,DIAGNOSTIC):
                owner=get(TRANSFER.ticket)
                refusal=refusal_source(owner,h,prior,old,earlier)
            if diagnostic:
                direct=diagnostic_proof(diagnostic,h,clock.time(),refusal,prior,born)
                owner=diagnostic
            if matching is None:
                matching=lambda pid,job:matches_process(pid,job,slot,owner_flag=DIAGNOSTIC.worker_flag if diagnostic else None)
            guard(not get(slot.ticket) and trace() and born and service()==('active',pid)
                  and matching(pid,owner['job']) and alive(pid)==born,'进程、实测轨迹或单次恢复授权不符')
            c=dict(cmd=slot.cmd,session=origin['session'],seq=clock.time_ns(),stamp=clock.monotonic(),
                   prior_pid=pid,prior_start=born,prior_seq=prior['seq'],witness_seq=hold.seq,nonce=secrets.token_hex(16))
            if plan is not None:c['mode']='transfer-lift' if slot is AFTER_REFUSAL else plan
            if slot is AFTER_REFUSAL:
                c['retry_of']=refusal['seq']
                guard(c['seq']>c['retry_of'],'新授权序号早于此前拒绝回执')
            guard(c['seq']>prior['seq'],'请求序号无效')
            job=dict(claim=c,previous=prior,source=h,origin=origin)
            if slot in (AFTER_REFUSAL,DIAGNOSTIC):job['prior_refusal']=refusal
            if slot is DIAGNOSTIC:
                guard(not get(AFTER_REFUSAL.ticket) and c['seq']>refusal['seq'],'诊断前恢复请求已有记录')
                c['expected_goals']=hold.goals
            elif diagnostic:
                job['diagnostic_seq']=diagnostic['job']['claim']['seq']
                job['passive_review']=direct
            elif hold in FULL_CAPTURE:job['passive_review']=passive_review(h,clock.time(),hold=hold)
            if slot is AFTER_REFUSAL:
                guard(job['passive_review']['start']>refusal['seq']/1e9,'新复测没有从此前拒绝后开始')
            put(slot.ticket,dict(job=job,status='pending'))
            stop()
            put(REQUEST,c)
        while not entry.vacant(service()) or alive(pid) is not None:
            guard(clock.monotonic()-c['stamp']<5,'原控制进程未退出')
            clock.sleep(.04)
        guard(get(REQUEST)==c,'恢复已取消')
        start(SCRIPT,slot.worker_flag,c['nonce'])
        next_probe=clock.monotonic()+.3
        deadline=18 if hold in DIRECT_DWELL else 12
        while clock.monotonic()-c['stamp']<deadline:
            t=get(slot.ticket)
            guard(t.get('job')==job,'交接记录已变化')
            if t.get('status')=='accepted' or slot is DIAGNOSTIC and t.get('status') in ('sampling','qualified'):return c
            if t.get('status')=='refused':raise RuntimeError(t.get('error') or '复测未通过')
            guard(get(REQUEST)==c,'恢复已取消')
            if clock.monotonic()>=next_probe:
                guard(not entry.vacant(service()),'恢复服务未运行')
                next_probe=clock.monotonic()+.5
            clock.sleep(.04)
        raise RuntimeError('未收到恢复启动确认')
    except BaseException:
        if job is not None:
            until=clock.monotonic()+2
            while service() in (('deactivating',pid),('deactivating',0)) and clock.monotonic()<until:
                clock.sleep(.04)
            recover(job,get,put,dispatch=dispatch,clock=clock,service=service,alive=alive,start=start,hold=slot)
        raise


def worker(mode,nonce,get,put,*,dispatch,stopped,run,watch,clock=time,service=entry.unit,
           alive=proc_start,trace=None,acquire=bus,identity=identify,snapshot=sample,reread=independent):
    guard(mode in BY_FLAG,'未知的恢复进程')
    slot=BY_FLAG[mode]
    hold=TRANSFER if slot in (AFTER_REFUSAL,DIAGNOSTIC) else slot
    monitor_only=mode==slot.monitor_flag
    if trace is None:trace=lambda:recorded(hold=hold)
    with dispatch():
        ticket=get(slot.ticket)
        job=ticket['job']
        c=job['claim']
        guard(mode in (slot.worker_flag,slot.monitor_flag) and len(nonce)==32 and nonce==c['nonce'] and
              ticket['status']==('observe-only' if monitor_only else 'pending') and
              c['cmd']==slot.cmd and c['witness_seq']==hold.seq and c['session']==job['origin']['session']
              and BY_PLAN.get(c.get('mode')) is (slot if slot is DIAGNOSTIC else hold) and (hold is not RETRY or 'mode' not in c)
              and ('retry_of' in c)==(slot is AFTER_REFUSAL)
              and c['prior_seq']==job['previous']['seq'] and c['seq']>c['prior_seq'] and
              c['prior_pid']==job['source']['pid'] and c['prior_start'] and alive(c['prior_pid']) is None and
              service() in (('active',os.getpid()),('activating',os.getpid())),'无效或已使用的单次恢复凭证')
        if not monitor_only:
            old=get(hold.predecessor_ticket)
            earlier=ancestors(get,hold)
            latest=get(STATE)
            pose=DIAGNOSTIC if slot is DIAGNOSTIC or 'diagnostic_seq' in job else hold
            guard(lineage(job['source'],job['previous'],old,job['source']['at'],hold,earlier,pose=pose)==job['origin']
                  and latest.get('pid')==c['prior_pid'] and latest['at']>=job['source']['at'] and
                  lineage(latest,job['previous'],old,latest['at'],hold,earlier,pose=pose)==job['origin'] and trace()
                  and 0<=clock.monotonic()-c['stamp']<10,'当前状态或来源未通过复核')
    def check():
        guard(not stopped() and get(REQUEST)==c,'恢复已取消，保持当前目标')
    with acquire() as fd:
        watch_claim=job['origin']
        outcome=hold.outcome()
        if slot is DIAGNOSTIC and not monitor_only:
            try:
                check()
                guard(c.get('expected_goals')==TRANSFER.goals and not get(AFTER_REFUSAL.ticket) and
                      refusal_source(get(TRANSFER.ticket),latest,job['previous'],old,earlier)==job['prior_refusal'],
                      '只读诊断来源不符')
                identity(fd)
                frame=snapshot(fd)
                fixed(frame,DIAGNOSTIC)
                with dispatch():
                    check()
                    guard(get(slot.ticket)==ticket,'只读诊断已使用')
                    put(slot.ticket,dict(job=job,status='sampling',pid=os.getpid()))
                result=run(fd,check,c,frame)
                check()
                passed=result.get('passed') is True
                final=dict(status='qualified' if passed else 'refused',diagnostic=result)
                if not passed:final['error']=str(result.get('reasons') or '只读诊断未通过')
            except Exception as exc:
                final=dict(status='refused',error=str(exc))
            with dispatch():
                if get(REQUEST)==c:put(REQUEST,job['previous'])
                elif final.get('status')=='qualified':final.update(status='refused',error='只读诊断期间有停止请求')
                put(slot.ticket,dict(job=job,pid=os.getpid(),born=alive(os.getpid()),finished_at=clock.time(),**final))
        elif not monitor_only:
            with dispatch():
                guard(get(slot.ticket)==ticket,'恢复凭证已使用')
                put(slot.ticket,dict(job=job,status='validating'))
            accepted=False
            try:
                check()
                if slot is AFTER_REFUSAL:
                    refusal=refusal_source(get(TRANSFER.ticket),latest,job['previous'],old,earlier)
                    guard(refusal==job['prior_refusal'] and c['seq']>c['retry_of']==refusal['seq'],
                          '此前拒绝回执已变化')
                if slot is AFTER_REFUSAL and 'diagnostic_seq' in job:
                    diagnostic=get(DIAGNOSTIC.ticket)
                    guard(job['diagnostic_seq']==diagnostic['job']['claim']['seq'],'只读诊断序号已变化')
                    passive=diagnostic_proof(diagnostic,latest,clock.time(),refusal,job['previous'],c['prior_start'])
                    guard(passive==job['passive_review'],'直接复测报告已发生变化')
                elif hold in FULL_CAPTURE:
                    passive=passive_review(latest,clock.time(),job['passive_review'],hold=hold)
                identity(fd)
                start_frame=(withdrawal_ready(fd,check,snapshot,reread,clock,pose) if hold in DIRECT_DWELL
                             else ready(fd,check,snapshot,reread,hold))
                with dispatch():
                    check()
                    guard(0<=clock.monotonic()-c['stamp']<(18 if hold in DIRECT_DWELL else 12),'启动授权已过期')
                    receipt=dict(job=job,status='accepted')
                    if hold in DIRECT_DWELL:
                        guard(0<=clock.monotonic()-start_frame['withdraw_review']['end_mono']<.4,'连续复测已过期')
                        receipt['electrical_review']=start_frame['withdraw_review']
                        if hold in FULL_CAPTURE:
                            start_frame['resume_review']=dict(start_frame.pop('withdraw_review'),passive=passive)
                            if slot is AFTER_REFUSAL and 'diagnostic_seq' in job:
                                guard(c['retry_of']<job['diagnostic_seq']<c['seq'],'独占诊断与动作授权顺序不符')
                                start_frame['resume_review']['diagnostic_seq']=job['diagnostic_seq']
                            guard(all(abs(p-q)<=1 for p,q in zip(start_frame['ticks'],passive['last_ticks'])),
                                  '复测后实际起点发生变化')
                    put(slot.ticket,receipt)
                    accepted=True
                watch_claim=c
                result=run(fd,c,check,start_frame)
                guard(result.get('phase') in (('read','fault_hold') if hold is RETRY else ('read','fault_hold','pause')),
                      '无动作结果')
                if hold is not RETRY:
                    guard(c['mode'] not in ('relieve','withdraw') or result['phase']!='read','仅减载方案不能接管桌面演示')
                    guard(result['phase']!='pause' or result.get('look_reached') is False,'减载停位结果不符')
                outcome=dict(phase=result['phase'],mode='read' if result['phase']=='read' else 'pause',
                             reason=result['reason'],moves=result['moves'],look_reached=result['look_reached'])
            except Exception as exc:
                if accepted:
                    h=get(STATE)
                    outcome=dict(phase='fault_hold',mode='pause',reason=str(exc),moves=h.get('moves',0)
                                 if h.get('seq')==c['seq'] else 0,look_reached=False)
                else:
                    with dispatch():
                        put(slot.ticket,dict(job=job,status='refused',error=str(exc)))
                        if get(REQUEST)==c:put(REQUEST,job['previous'])
        watch(fd,watch_claim,outcome,get,put,stopped=stopped,clock=clock,snapshot=snapshot,
              wrists=dict(job['source'].get('wrist_rechecks') or {}))


def watch_result(fd,claim,outcome,get,put,**kwargs):
    if outcome.get('phase')=='pause':
        trial=dict(seq=claim['seq'],**{k:outcome[k] for k in ('phase','reason','moves','look_reached')})
        def save(name,value):
            put(name,dict(value,last_witness=trial) if name==STATE else value)
        return entry.monitor(fd,claim,outcome,get,save,**kwargs)
    from witness_desk4 import watch_desk
    return watch_desk(fd,claim,outcome,get,put,**kwargs)


def main():
    def get(name):
        try:return load(name)
        except FileNotFoundError:return {}
    if len(sys.argv)==2 and sys.argv[1] in ('--attended','--relieve','--coordinated','--free-start','--withdraw','--resume-lift','--transfer-lift','--retry-transfer','--diagnose-transfer'):
        plan=None if sys.argv[1]=='--attended' else sys.argv[1][2:]
        # Import before retiring the passive owner. Running our CLI without
        # one explicitly selected plan cannot dispatch either group operation.
        if plan is None:
            from witness4 import run_retry
            from witness_return4 import ReturnShow
        elif plan=='resume-lift':
            from witness_review4 import run_reviewed
        elif plan in ('transfer-lift','retry-transfer'):
            from witness_transfer4 import run_transfer
        elif plan=='diagnose-transfer':
            from witness_direct4 import capture_direct
        elif plan=='withdraw':
            from witness_withdraw4 import run
        else:
            from witness4 import run_group
            from witness_group4 import GroupShow
        c=attended(get,store,dispatch=dispatch,plan=plan)
        response=dict(seq=c['seq'],accepted=True)
        if plan is not None:response['mode']=plan
        print(json.dumps(response),flush=True)
        return
    guard(len(sys.argv)==3 and sys.argv[1] in BY_FLAG,
          '缺少一次性恢复参数')
    run=None
    if sys.argv[1]==RETRY.worker_flag:
        from witness4 import run_retry as run
    elif sys.argv[1]==DIAGNOSTIC.worker_flag:
        from witness_direct4 import capture_direct as run
    elif sys.argv[1]==REVIEW.worker_flag:
        from witness_review4 import run_reviewed as run
    elif sys.argv[1] in (TRANSFER.worker_flag,AFTER_REFUSAL.worker_flag):
        from witness_transfer4 import run_transfer as run
    elif sys.argv[1]==WITHDRAW.worker_flag:
        from witness_withdraw4 import run
    elif sys.argv[1] in (GROUP.worker_flag,FREE.worker_flag):
        from witness4 import run_group as run
    done=False
    def stop(*_):
        nonlocal done
        done=True
    signal.signal(signal.SIGTERM,stop)
    signal.signal(signal.SIGINT,stop)
    worker(*sys.argv[1:],get,store,dispatch=dispatch,stopped=lambda:done,run=run,watch=watch_result)


if __name__=='__main__':main()
