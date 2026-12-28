"""Read five STS register tables while maintaining the acknowledged pitch-relief hold."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import secrets
import signal
import subprocess
import sys
import time

from lamp_arm import BASE,guard,load,store
from observe_held import decode_parameters
from powerwatch4 import IDS,read_exact,sample
from servo import bus,word
from start4 import RECEIPT,REQUEST,STATE,UNIT,dispatch,proc_start,restore_observer,retire_observer
from trajectory4 import DESK,READ,diff
from witness_entry4 import unit

HERE=Path(__file__).resolve()
RECORDS=BASE/'offline/v4/records'
TICKET='held-config-request.json'
RESULT='held-config-result.json'
PROTOCOL=15
REVIEW='pickup-current-review'
COUPLED='coupled-lift'
ELBOW_START='elbow-start-assist'
ELBOW_ALIGN='elbow-align-rise'
TAUGHT='taught-elbow-rise'
SIDE='side-observed-rise'
SHOWS=(SIDE,TAUGHT,'run-show','pickup-assist',REVIEW,COUPLED,ELBOW_START,ELBOW_ALIGN)
RELIEF='finish-elbow-unload'
ACTIONS=('elbow-probe',RELIEF,*SHOWS)
LEGACY_SHOW='run-show-0fe0977e7d30fc42bbce15246d258e37.jsonl'
LEGACY_SHA='a728328e09408930132b75c942eb118e3ac6f72195182b6ca792fa1ac4b08348'
ASSIST_TRACE='pickup-assist-bf1ce3316de80eb0b6a0c44d3c34fb1f.jsonl'
ASSIST_SHA='ff2d96012f9c23f48de6ca565d6494c2b3993eb609f228211a30923e133ede75'


def at_desk(h):
    return (h.get('raw_goals')==h.get('goals')==READ and len(h.get('ticks',[]))==5 and
            diff(h['ticks'],DESK)<=22)


def rollback_source(state,previous,result,records):
    """Bind a newly requested assist to the healthy final hold of a normal pickup."""
    evidence=state.get('pickup_source')
    recorded=None
    if evidence:
        name=evidence['archive']
        expected=evidence['sha256']
    elif previous.get('kind')=='run-show':
        name='run-show-'+previous['token']+'.jsonl'
        guard(result.get('ok') and result['token']==previous['token'] and result['owner']==previous['owner'] and
              result['origin']==previous['origin'] and result['artifact']==name and
              result['hold']==state['config_hold'],'上次动作回执与现持位者不匹配')
        recorded=result['receipt']
        expected=result.get('trace_sha256')
    else:
        # Protocol 3's optional --inspect overwrote its last result. Its original
        # on-board trace still identifies this particular measured support.
        guard(state.get('config_protocol')==3 and previous.get('kind') is None,
              '本次没有已完成回撤的起身轨迹')
        name,expected=LEGACY_SHOW,LEGACY_SHA
    guard(Path(name).name==name and name.startswith('run-show-') and name.endswith('.jsonl'),
          '起身轨迹归档名称不符')
    raw=(records/name).read_bytes()
    signature=hashlib.sha256(raw).hexdigest()
    guard(expected is None or expected==signature,'本次起身回撤归档已改变')
    rows=[json.loads(line) for line in raw.splitlines()]
    end=rows[-1]
    receipt=end['action_receipt']
    stages=[r['phase'] for r in rows]
    guard(stages[0]=='recheck' and stages[-2:]==['working_held','support_restored'] and
          'working_camera' in stages and 'working_pickup' in stages and 'working_retract' in stages and
          not end['reason'] and (recorded is None or recorded==receipt) and
          receipt.get('completed') is False and receipt.get('look_reached') is False and
          receipt.get('desk_reached') is False and receipt.get('packets',0)>0 and
          isinstance(receipt.get('head_view'),list) and
          receipt['torque_on']==[1]*5 and receipt['goals']==state['config_hold']['goals'] and
          end['ticks']==state['config_hold']['ticks'],'原轨迹没有回到已确认的五轴承重位置')
    held(end,receipt['goals'],receipt['retained_ticks'])
    held(state,receipt['goals'],end['ticks'])
    return dict(archive=name,sha256=signature)


def current_review_source(state,previous,result,records):
    raw=(records/ASSIST_TRACE).read_bytes()
    guard(hashlib.sha256(raw).hexdigest()==ASSIST_SHA,'辅助起身原始归档已改变')
    rows=[json.loads(line) for line in raw.splitlines()]
    end=rows[-1]
    receipt=end['action_receipt']
    evidence=dict(archive=ASSIST_TRACE,sha256=ASSIST_SHA,owner=end['owner'],seq=end['action_seq'])
    if state.get('current_review_source'):
        guard(state['current_review_source']==evidence,'原辅助起身归档身份不匹配')
    else:
        guard(previous['owner']==state['config_owner']==result['owner']==end['owner'] and
              result['origin']==previous['origin'] and result.get('ok') and result['token']==previous['token'],
              '回撤归档与当前持位进程或执行回执不符')
        if previous.get('kind')=='pickup-assist':
            guard(result['artifact']==ASSIST_TRACE and result['receipt']==receipt and
                  previous['seq']==end['action_seq'] and result['hold']==state['config_hold'],
                  '已执行辅助起身没有完整的同次回撤回执')
        else:
            guard(previous.get('kind') is None and result['artifact']=='held-config-'+previous['token']+'.json',
                  '最近一次检查之后已有其他动作请求')
    initial,repeat=[row for row in rows if row['goals'][1]==1721]
    guard(initial['phase']=='working_assist_pickup' and repeat['phase']=='working_retract' and
          initial['raw_goals']==initial['goals']==repeat['raw_goals']==repeat['goals'] and
          initial['feedback'][1]==[1721,0,300,41,0,0] and repeat['feedback'][1]==[1721,0,296,33,0,0] and
          initial['ticks']==repeat['ticks'] and initial['ticks'][1]==1757 and
          all(row['action_seq']==end['action_seq'] and row['owner']==end['owner'] and
              row['torque_on']==row['locked']==[1]*5 and all(not f[4] for f in row['feedback']) for row in rows) and
          rows[-2]['phase']=='working_held' and end['phase']=='support_restored' and not end['reason'] and
          receipt['completed'] is False and receipt['reason']=='pickup drive above measured window' and
          receipt['shoulder_peak']==dict(gap=36,duty=300,current=41) and
          receipt['goals']==state['config_hold']['goals'] and end['ticks']==state['config_hold']['ticks'],
          '辅助起身同包复读、无报警状态或完整回撤目标不符')
    held(end,receipt['goals'],receipt['retained_ticks'])
    held(state,receipt['goals'],end['ticks'])
    return evidence


def coupled_source(state,previous,result,records):
    """Recover the measured shoulder and wrist support from the latest claimed stroke."""
    if previous.get('kind')==REVIEW:
        name=f"{REVIEW}-{previous['token']}.jsonl"
        owner,seq=previous['owner'],previous['seq']
        guard(result.get('ok') and result.get('artifact')==name and result['owner']==owner==state['config_owner'] and
              result['token']==previous['token'] and result['origin']==previous['origin'] and
              result['hold']==state['config_hold'],'最近一次动作回执与当前关节持位不符')
        expected=result.get('trace_sha256')
    else:
        saved=state.get('coupled_source') or previous.get('coupled_source') or {}
        guard(previous.get('kind') is None and saved,'缺少本次关节持位对应的原始轨迹')
        name,owner,seq,expected=(saved[k] for k in ('archive','owner','seq','sha256'))
    guard(Path(name).name==name and name.startswith(REVIEW+'-') and name.endswith('.jsonl'),
          '已保存的肩腕轨迹归档名称不符')
    raw=(records/name).read_bytes()
    signature=hashlib.sha256(raw).hexdigest()
    guard(expected is None or signature==expected,'上次肩腕联动归档已改变')
    rows=[json.loads(line) for line in raw.splitlines()]
    start,end=rows[0],rows[-1]
    receipt=end['action_receipt']
    if previous.get('kind')==REVIEW:
        guard(result['receipt']==receipt,'动作回执与归档末帧不符')
    hold=state['config_hold']
    guard(rows[0]['phase']=='recheck' and rows[-2]['phase']=='working_held' and
          end['phase']=='support_restored' and not end['reason'] and receipt.get('completed') is False and
          receipt.get('desk_reached') is False and receipt.get('look_reached') is False and
          receipt['torque_on']==[1]*5 and receipt['goals']==hold['goals'] and end['ticks']==hold['ticks'] and
          all(r['owner']==owner and r['action_seq']==seq and r['raw_goals']==r['goals'] and
              r['torque_on']==r['locked']==[1]*5 and all(not f[4] for f in r['feedback']) for r in rows),
          '肩腕原始轨迹、关节回撤或动作归属不符')
    held(rows[-2],receipt['goals'],receipt['retained_ticks'])
    held(end,receipt['goals'],receipt['retained_ticks'])
    held(state,receipt['goals'],end['ticks'])
    p0,q0=start['ticks'],start['goals']
    confirmed=0
    progress=False
    retracted=False
    for row in rows:
        p,q=row['ticks'],row['goals']
        guard(abs(p[2]-p0[2])<=2 and q[0]==q0[0] and q[4]==q0[4],
              '上次轨迹的肘部已有明显位移或未指令轴发生改变')
        if row['phase']=='working_assist_elbow':
            measured=(p0[1]-p[1]>=3 and p0[3]-p[3]>=4 and q0[2]-q[2]>=3 and
                      all(f[0]==g for f,g in zip(row['feedback'],q)))
            confirmed=confirmed+1 if measured else 0
            progress|=confirmed>=3
        if row['phase']=='working_retract' and progress:retracted=True
    retained=[p0[k]-end['ticks'][k] for k in (1,2,3)]
    guard(retracted and retained[0]>=3 and retained[2]>=4 and receipt['goals'][2]==q0[2] and
          all(receipt['goals'][k]<q0[k] for k in (1,3)),
          '尚无连续实测的肩腕进展或肘部没有回到已确认目标')
    return dict(archive=name,sha256=signature,owner=owner,seq=seq,retained=retained)


def allowed(kind,state,reference,origin,source,review=None,coupled=None):
    if not kind:return
    if kind==RELIEF:
        guard(state.get('phase') in ('fault_hold','support_restored') and
              all(5.<=v<=5.9 for v in state['volts']) and state['torque_on']==[1]*5,
              'elbow support voltage has not recovered')
        return
    guard(state.get('phase') in ('support_restored','read') and not state.get('reason'),'当前持位有中断记录')
    if kind==SIDE:
        guard(state.get('taught_consumed') and reference['goals']==[2037,1495,2202,2657,2588]
              and diff(state['ticks'],[2039,1513,2227,2670,2590])<=2,'changed side-view support')
        view=load('side-view-live.json')
        guard(view.get('valid') and 0<=time.time()-view['at']<.5,'no fresh side camera')
        return
    if kind==TAUGHT:
        guard(state.get('elbow_align_consumed') and not state.get('taught_consumed')
              and 1490<=state['goals'][1]<=1602 and state['goals'][2]==2202
              and 2650<=state['goals'][3]<=2673 and abs(state['ticks'][2]-2227)<=2
              and 12<=state['ticks'][1]-state['goals'][1]<=22 and abs(state['ticks'][3]-2670)<=18,
              'taught approach requires recovered shoulder and wrist support')
        return
    if kind==ELBOW_ALIGN:
        guard(state.get('elbow_start_consumed') and not state.get('elbow_align_consumed'),
              'load transfer requires the recovered elbow starting position')
        from working_rise4 import entry
        entry(state,assist=True,coupled=True,elbow_start=True,aligned_start=True)
        return
    if kind==ELBOW_START:
        guard(state.get('coupled_consumed') and not state.get('elbow_start_consumed'),
              'Elbow assist needs the held shoulder/wrist support')
        from working_rise4 import entry
        entry(state,assist=True,coupled=True,elbow_start=True)
    elif kind==COUPLED:
        guard(coupled and state.get('current_review_consumed') and not state.get('coupled_consumed'),
              '未取得肩腕实位进展或该持位已经执行过联动')
    elif kind==REVIEW:
        guard(review and state.get('assist_consumed') and not state.get('current_review_consumed'),
              '未取得该电流跳变的同包复测起点或本次复测已经执行')
    elif kind=='pickup-assist':
        guard(source and state.get('show_consumed') and not state.get('assist_consumed'),
              '未取得先前起身回撤回执或本次辅助已经执行')
    elif kind=='run-show':
        guard(not state.get('show_consumed') or at_desk(state),'新的普通演示需从实测桌面位启动')
    elif kind=='elbow-probe':
        guard(not state.get('probe_consumed') and not state.get('show_consumed') and reference['goals']==origin['goals'],
              '本次支点的肘部试验已执行或姿态已改变')
    else:raise RuntimeError('未知持位任务')


def interrupted_unload(state,ticket,result,reference,records):
    kind=ticket.get('kind')
    guard(kind in (ELBOW_START,ELBOW_ALIGN,TAUGHT) and state.get('phase')=='fault_hold'
          and state.get('reason')==result.get('error')=='joint voltage outside support review'
          and result.get('ok') is False and result['owner']==ticket['owner'] and result['token']==ticket['token'],
          'no interrupted elbow unload on this serial owner')
    rows=[json.loads(line) for line in (records/(kind+'-'+ticket['token']+'.jsonl')).read_bytes().splitlines()]
    guard(len(rows)>=4 and all(r['owner']==ticket['owner'] and r['action_seq']==ticket['seq'] for r in rows)
          and [r['phase'] for r in rows[-3:]]==['working_retract','support_review_failed','fault_hold']
          and rows[-1]['goals']==reference['goals'] and rows[-1]['ticks']==reference['ticks']
          and rows[-2]['volts'][2]==4.9 and all(5.<=v<=5.9 for i,v in enumerate(rows[-2]['volts']) if i!=2),
          'unexpected voltage or motion during preload removal')
    first=rows[0]
    goal=first['goals'][2]
    guard(first['phase']=='recheck' and first['ticks'][2]==reference['ticks'][2]
          and 0<goal-reference['goals'][2]<=25 and 15<=reference['ticks'][2]-goal<=30,
          'unverified elbow support reference')
    return goal


def finish_elbow_unload(fd,initial,publish,check):
    from support_rebalance4 import read_frame
    from servo import sync_positions
    q=initial['goals'][:]
    end=initial['unload_goal']
    anchor=initial['ticks']
    guard(q[2]<end<anchor[2] and end-q[2]<=25,'elbow unload direction')
    settled=0
    while True:
        h=read_frame(fd,check,publish,q,active=True,require_quiet=True,relieving_elbow=True)
        held(h,q,anchor)
        publish(h,'elbow_unload_hold' if settled<8 else 'elbow_unload')
        if settled<8:
            settled+=1
        elif q[2]==end:
            return h,dict(completed=True,goals=q,retained_ticks=h['ticks'],torque_on=h['torque_on'])
        else:
            check()
            q[2]+=1
            sync_positions(fd,{3:q[2]},{3:20})
        time.sleep(.055)


def camera_preflight_only(kind,state,prior,ticket,reference,records):
    """Retry a camera failure only when this owner never entered motion."""
    if (ticket.get('kind')!=kind or state.get('phase')!='fault_hold'
            or state.get('reason')!='灯头相机未传回新的画面' or prior.get('ok') is not False
            or prior.get('error')!=state['reason'] or prior.get('token')!=ticket.get('token')
            or prior.get('owner')!=ticket.get('owner')):
        return False
    path=records/(kind+'-'+ticket['token']+'.jsonl')
    rows=[json.loads(line) for line in path.read_bytes().splitlines()]
    guard(len(rows)>=3 and rows[0]['phase']=='recheck' and rows[-1]['phase']=='fault_hold'
          and rows[-1]['reason']==state['reason'] and all(row['phase']=='working_camera' for row in rows[1:-1]),
          'camera retry encountered a motion stage')
    for row in rows:
        guard(row.get('owner')==ticket['owner'] and row.get('action_seq')==ticket['seq'],'camera action identity changed')
        held(row,reference['goals'],reference['ticks'])
    return True


def held(h,q,anchor):
    guard(h.get('raw_goals')==h.get('goals')==q and len(q)==5 and
          h.get('torque_on')==h.get('locked')==[1]*5 and len(h.get('actual_caps',[]))==5 and
          len(h.get('ticks',[]))==len(h.get('feedback',[]))==len(anchor)==5 and
          all(abs(a-b)<=2 for a,b in zip(h['ticks'],anchor)) and
          all(len(r)==6 and r[0]==g and not r[1] and not any(r[4:]) for r,g in zip(h['feedback'],q)),
          '五轴原位、目标、扭矩或静止状态发生变化')


def source(h,req,receipt,job,raw,now):
    guard(h.get('active') and h.get('feedback_valid') and h.get('controller')=='cold-start4' and
          h.get('phase')=='support_restored' and h.get('ids')==list(IDS) and 0<=now-h.get('at',0)<1.5 and
          job.get('relieve_pitch_only') is True and job.get('claim')==req and req.get('cmd')=='cold-start4' and
          receipt.get('completed')=='pitch-relieved' and receipt.get('seq')==req.get('seq')==h['seq'] and
          receipt.get('session')==req.get('session')==h['session'],'当前服务不是已完成减偏差的静止持位')
    final=json.loads(raw.splitlines()[-1])
    proof=final.get('pitch_relief_receipt') or {}
    q=receipt['goals']
    guard(final['seq']==h['seq'] and final['pid']==h['pid'] and final['phase']=='support_restored' and
          proof.get('restored') is True and proof.get('goals')==q==[2037,1739,2195,3089,2588] and
          receipt['ticks']==final['ticks'],'持位回执与原始减偏差记录不符')
    held(final,q,receipt['ticks'])
    held(h,q,receipt['ticks'])
    return dict(claim=req,pid=h['pid'],goals=q,ticks=receipt['ticks'],
                archive=f"start4-{h['seq']}.jsonl",sha256=hashlib.sha256(raw).hexdigest())


def scan(fd,origin,*,read=read_exact,snapshot=sample,clock=time,check=lambda:None):
    q,anchor=origin['goals'],origin['ticks']
    groups=[]
    reference=None
    for _ in range(3):
        check()
        before=snapshot(fd)
        held(before,q,anchor)
        axes=[]
        for i in IDS:
            check()
            # All three requests are protocol READ operations, including for RAM registers.
            limits=read(fd,i,9,4)
            guard(len(limits)==4,'incomplete angle limits')
            config=read(fd,i,13,27)
            live=read(fd,i,40,31)
            guard(len(config)==27 and len(live)==31,'舵机配置或运行寄存器组不完整')
            parameters=decode_parameters(i,config[8:27])
            parameters.update(min_angle_raw=word(limits[:2]),max_angle_raw=word(limits[2:]),temperature_limit_raw=config[0],maximum_voltage_raw=config[1],
                minimum_voltage_raw=config[2],max_torque_eeprom_raw=word(config[3:5]),
                torque_limit_ram_raw=word(live[8:10]))
            guard(live[0]==live[15]==1 and word(live[2:4])==q[i-1] and word(live[27:29])==q[i-1] and
                  not word(live[18:20]) and not live[25] and not live[26] and abs(word(live[16:18])-anchor[i-1])<=2,
                  f'{i}号配置采样时目标或静止状态变化')
            axes.append(dict(id=i,at=clock.time(),limits_9_12=limits.hex(),config_13_39=config.hex(),live_40_70=live.hex(),settings=parameters))
        after=snapshot(fd)
        check()
        held(after,q,anchor)
        stable=[(a['limits_9_12'],a['config_13_39'],a['settings']['torque_limit_ram_raw']) for a in axes]
        if reference is None:reference=stable
        guard(stable==reference,'多组配置或实际运行扭矩上限不一致')
        groups.append(dict(before=before,axes=axes,after=after))
        if len(groups)<3:clock.sleep(.13)
    return groups


def run_unit(job):
    subprocess.run(['systemd-run','--user','--quiet','--collect','--unit='+UNIT,'--property=Restart=no',
                    '--working-directory='+str(BASE),'--setenv=PYTHONPATH='+str(HERE.parent)+os.pathsep+str(BASE),
                    sys.executable,str(HERE),'--worker',job['token']],check=True,timeout=6)


def existing_job(pid,script):
    proc=Path('/proc')/str(pid)
    argv=[os.fsdecode(v) for v in (proc/'cmdline').read_bytes().split(b'\0') if v]
    guard((proc/'exe').resolve()==Path(sys.executable).resolve() and len(argv)>=2 and
          ((proc/'cwd')/argv[1]).resolve()==script,'现场服务身份变化')
    return argv[2:]


def retire_reader(pid,owner):
    handle=os.pidfd_open(pid)
    try:
        guard(unit()==('active',pid) and existing_job(pid,HERE)==['--worker',owner],
              '配置监测进程归属发生变化')
        signal.pidfd_send_signal(handle,signal.SIGTERM)
    finally:os.close(handle)
    return dict(pid=pid)


def wait_result(token,timeout):
    until=time.monotonic()+timeout
    while time.monotonic()<until:
        try:result=load(RESULT)
        except FileNotFoundError:result={}
        if result.get('token')==token:
            guard(result.get('ok'),result.get('error','未核实本次执行结果'))
            return result
        guard(unit()[0] in ('active','activating'),'持位服务已经退出')
        time.sleep(.12)
    raise RuntimeError('未收到本次执行回执')


def inspect(kind=None,seconds=60):
    guard(kind in (None,*ACTIONS),'未知持位任务')
    guard(type(seconds) is int and 12<=seconds<=60,'跟随时间为 12 至 60 秒')
    with (BASE/'control.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        with dispatch():
            state=load(STATE)
            req=load(REQUEST)
            guard(unit()==('active',state['pid']),'未找到当前独占串口持位者')
            token=secrets.token_hex(16)
            if state.get('controller')=='held-config4':
                previous=load(TICKET)
                guard(existing_job(state['pid'],HERE)==['--worker',previous['owner']] and
                      previous['origin']['claim']==req and state.get('feedback_valid') and 0<=time.time()-state['at']<1.5,
                      '原配置监测持位者或控制请求已改变')
                reference=state.get('config_hold',previous['origin'])
                held(state,reference['goals'],reference['ticks'])
                evidence=state.get('pickup_source')
                review=state.get('current_review_source')
                coupled=state.get('coupled_source')
                if not coupled and previous.get('kind') is None:coupled=previous.get('coupled_source')
                if kind==SIDE:
                    proof=load(RESULT)
                    guard(proof.get('ok') and proof['token']==previous['token'] and
                          proof['owner']==previous['owner'],'side-view hold owner changed')
                    if previous.get('kind') is None:
                        # A read-only configuration scan is also a fresh hold receipt.
                        name='held-config-'+previous['token']+'.json'
                        guard(proof.get('artifact')==name,'missing register scan')
                        groups=json.loads((RECORDS/name).read_bytes())['groups']
                        guard(len(groups)==3,'incomplete held position scan')
                        for group in groups:
                            for key in ('before','after'):
                                held(group[key],reference['goals'],reference['ticks'])
                    else:
                        guard(previous.get('kind')==TAUGHT and proof['hold']==reference,
                              'side-view test requires a recovered support')
                if kind==TAUGHT:
                    proof=load(RESULT)
                    guard(previous['token']==proof['token'] and proof.get('ok') and proof['hold']==reference
                          and proof['receipt']['torque_on']==[1]*5,'missing recovered support')
                    if previous.get('kind')==TAUGHT:
                        artifact=TAUGHT+'-'+previous['token']+'.jsonl'
                        raw=(RECORDS/artifact).read_bytes()
                        first=json.loads(raw.splitlines()[0])
                        guard(proof['artifact']==artifact and hashlib.sha256(raw).hexdigest()==proof['trace_sha256']
                              and first['ticks'][1]-reference['ticks'][1]>=6 and
                              (proof['receipt']['elbow_peak_gap']<=30 or
                               abs(reference['ticks'][3]-2670)<=3 and abs(first['ticks'][3]-2670)>10
                               and reference['goals'][2]==2202 and proof['receipt']['elbow_peak_gap']<=52)
                              and state.get('config_protocol')<PROTOCOL,'prior stroke did not earn a new support')
                        state=dict(state,taught_consumed=False)
                    else:guard(previous.get('kind')==RELIEF,'missing completed preload removal')
                if kind=='pickup-assist':
                    evidence=rollback_source(state,previous,load(RESULT),RECORDS)
                if kind==REVIEW:
                    review=current_review_source(state,previous,load(RESULT),RECORDS)
                    # The auxiliary stroke has already used the earlier support.
                    evidence=None
                if kind==COUPLED:
                    coupled=coupled_source(state,previous,load(RESULT),RECORDS)
                    evidence=review=None
                elif kind is None and previous.get('kind')==REVIEW:
                    # A read-only inspection keeps the preceding action identity.
                    # Ineligible motion data never prevents register inspection.
                    try:coupled=coupled_source(state,previous,load(RESULT),RECORDS)
                    except (KeyError,IndexError,ValueError,RuntimeError,OSError):coupled=None
                if kind==ELBOW_START and state.get('config_protocol')==5 and state.get('elbow_start_consumed'):
                    # Protocol 5 could withhold the entire extra pulse if the
                    # two supports broke away in different video-frame windows.
                    result=load(RESULT)
                    guard(previous.get('kind')==ELBOW_START and result.get('token')==previous['token']
                          and result.get('hold')==reference and result.get('ok'),'changed prior elbow receipt')
                    artifact=ELBOW_START+'-'+previous['token']+'.jsonl'
                    raw=(RECORDS/artifact).read_bytes()
                    guard(result.get('artifact')==artifact and hashlib.sha256(raw).hexdigest()==result['trace_sha256'],
                          'changed prior elbow trace')
                    frames=[json.loads(line) for line in raw.splitlines()]
                    first,last=frames[0]['ticks'],frames[-1]['ticks']
                    guard(last==reference['ticks'] and first[1]-last[1]>=4 and first[3]-last[3]>=4
                          and first[2]==last[2] and max(f['ticks'][2]-f['goals'][2] for f in frames)<=44,
                          'previous elbow pulse was already delivered or supports did not move')
                    state=dict(state,elbow_start_consumed=False)
                if kind==ELBOW_ALIGN:
                    prior=load(RESULT)
                    proof=prior.get('receipt',{})
                    prior_kind=previous.get('kind')
                    if camera_preflight_only(kind,state,prior,previous,reference,RECORDS):
                        state=dict(state,phase='support_restored',reason='',elbow_align_consumed=False)
                    else:
                        guard(prior_kind in (ELBOW_START,ELBOW_ALIGN) and prior.get('token')==previous['token']
                              and prior.get('ok') and prior.get('hold')==reference and proof.get('completed') is False
                              and proof.get('retained_ticks')==reference['ticks'] and proof.get('goals')==reference['goals']
                              and proof['goals'][2]==2202,'missing previous restored elbow pulse')
                        if prior_kind==ELBOW_START:
                            guard(45<=proof.get('elbow_peak_gap',0)<=50 and proof.get('elbow_peak_duty',1000)<=416,
                                  'unverified elbow pulse')
                        else:
                            raw=(RECORDS/(ELBOW_ALIGN+'-'+previous['token']+'.jsonl')).read_bytes()
                            guard(hashlib.sha256(raw).hexdigest()==prior['trace_sha256'],'changed load-transfer trace')
                            first=json.loads(raw.splitlines()[0])['ticks']
                            last=reference['ticks']
                            shifted=(first[1]-last[1]>=60 and first[3]-last[3]>=100)
                            wrist_ready=(first[1]==last[1] and first[3]-last[3]>=48 and
                                         0<=last[3]-2668<=60 and 0<=last[1]-1499<=122)
                            guard(state.get('config_protocol') in (6,7) and proof.get('reason')=='support joint 2 stalled under load'
                                  and (shifted or wrist_ready) and first[2]==last[2]
                                  and proof.get('elbow_peak_gap',100)<=30,
                                  'no new supported geometry before elbow restart')
                            state=dict(state,elbow_align_consumed=False)
                unload=(interrupted_unload(state,previous,load(RESULT),reference,RECORDS) if kind==RELIEF else None)
                allowed(kind,state,reference,previous['origin'],evidence,review,coupled)
                upgrade=((kind or (state.get('phase')=='support_restored' and not state.get('reason'))) and state.get('config_protocol')!=PROTOCOL or
                         kind and kind not in state.get('config_actions',()))
                retired=retire_reader(state['pid'],previous['owner']) if upgrade else None
                ticket=dict(owner=token if upgrade else previous['owner'],token=token,
                            origin=previous['origin'],pickup_source=evidence,current_review_source=review,coupled_source=coupled)
                if unload is not None:ticket['unload_goal']=unload
                if upgrade:
                    ticket.update(initial_hold=dict(goals=reference['goals'],ticks=reference['ticks']),
                                  prior_taught=bool(state.get('taught_consumed')),prior_probe=bool(state.get('probe_consumed')),prior_show=bool(state.get('show_consumed')),
                                  prior_assist=bool(state.get('assist_consumed')),
                                  prior_review=bool(state.get('current_review_consumed')),
                                  prior_coupled=bool(state.get('coupled_consumed')),
                                  prior_alignment=bool(state.get('elbow_align_consumed')),
                                  prior_elbow_start=bool(state.get('elbow_start_consumed')))
                store(TICKET,ticket)
            else:
                guard(kind not in ('pickup-assist',REVIEW,COUPLED,ELBOW_START,ELBOW_ALIGN,RELIEF,TAUGHT),'起身辅助需要先前已核实的起身回撤持位')
                pid=state['pid']
                args=existing_job(pid,HERE.parent/'start4.py')
                guard(len(args)==1,'原持位进程参数变化')
                origin=source(state,req,load(RECEIPT),json.loads(args[0]),
                              (RECORDS/f"start4-{state['seq']}.jsonl").read_bytes(),time.time())
                ticket=dict(owner=token,token=token,origin=origin)
                store(TICKET,ticket)
                retired=retire_observer(state,dict(seq=req['seq'],session=req['session']))
        if retired:
            try:
                until=time.monotonic()+5
                while unit()[0] not in ('inactive','failed') or proc_start(retired['pid']) is not None:
                    guard(time.monotonic()<until,'原持位者未退出')
                    time.sleep(.04)
                with dispatch():
                    guard(load(REQUEST)==req and load(TICKET)==ticket and unit()[0] in ('inactive','failed'),
                          '配置交接时请求或服务已变化')
                    run_unit(ticket)
            except BaseException:
                if proc_start(retired['pid']) is None and unit()[0] in ('inactive','failed'):restore_observer()
                raise
        try:result=wait_result(token,15)
        except Exception:
            if retired and unit()[0] in ('inactive','failed'):restore_observer()
            raise
        if not kind:return result
        with dispatch():
            state=load(STATE)
            guard(load(TICKET)==ticket and load(REQUEST)==req and state.get('config_owner')==ticket['owner'] and
                  state.get('config_protocol')==PROTOCOL and 0<=time.time()-state['at']<1.5 and
                  existing_job(state['pid'],HERE)==['--worker',ticket['owner']] and unit()==('active',state['pid']),
                  '配置回读后独占持位者已改变')
            reference=state['config_hold']
            allowed(kind,state,reference,ticket['origin'],ticket.get('pickup_source'),
                    ticket.get('current_review_source'),ticket.get('coupled_source'))
            held(state,reference['goals'],reference['ticks'])
            action=dict(ticket,token=secrets.token_hex(16),kind=kind,inspection=token,seq=time.time_ns(),seconds=seconds,
                        foreground=os.getpid(),born=proc_start(os.getpid()),stamp=time.monotonic())
            store(TICKET,action)
        return wait_result(action['token'],300)


def execute_once(fd,support,kind,check,publish,*,seq=None,seconds=60,runner=None,snapshot=sample,unload_goal=None):
    guard(kind in ACTIONS,'未知持位任务')
    if runner is None:
        if kind==RELIEF:runner=finish_elbow_unload
        elif kind=='elbow-probe':from elbow_unload_probe4 import run_probe as runner
        elif kind in SHOWS:from held_show4 import run as runner
        else:raise RuntimeError('未知持位任务')
    check()
    initial=snapshot(fd)
    held(initial,support['goals'],support['ticks'])
    if kind==RELIEF:initial=dict(initial,unload_goal=unload_goal)
    if kind in SHOWS:
        guard(type(seq) is int and seq>0,'演示缺少独占的本次事件序号')
        guard(type(seconds) is int and 12<=seconds<=60,'跟随时间为 12 至 60 秒')
        initial=dict(initial,seq=seq,seconds=seconds,pickup_assist=kind in ('pickup-assist',REVIEW,COUPLED,ELBOW_START,ELBOW_ALIGN),
                     pickup_current_review=kind==REVIEW,coupled_lift=kind==COUPLED,elbow_start_assist=kind==ELBOW_START,alignment_only=kind in (ELBOW_ALIGN,TAUGHT),taught_support=kind==TAUGHT,side_observed=kind==SIDE,
                     from_desk=kind=='run-show' and at_desk(initial))
    check()
    final,receipt=runner(fd,initial,publish,check)
    check()
    q=final['raw_goals']
    guard(final['goals']==q and (kind in SHOWS or q[:2]+q[3:]==support['goals'][:2]+support['goals'][3:]),
          '返回的五轴支撑目标不符')
    actual=snapshot(fd)
    held(actual,q,final['ticks'])
    guard(actual['actual_caps']==initial['actual_caps'],'试验后五轴扭矩上限已改变')
    return actual,receipt


def monitor(owner):
    stopped=False
    def cancel(*_):
        nonlocal stopped
        stopped=True
    signal.signal(signal.SIGTERM,cancel)
    signal.signal(signal.SIGINT,cancel)
    ticket=load(TICKET)
    origin=ticket['origin']
    req=origin['claim']
    guard(ticket['owner']==ticket['token']==owner and not ticket.get('kind') and load(REQUEST)==req and unit()==('active',os.getpid()) and
          hashlib.sha256((RECORDS/origin['archive']).read_bytes()).hexdigest()==origin['sha256'],'诊断进程交接凭证无效')
    last=None
    inspected=None
    consumed=ticket.get('prior_probe',False)
    show_consumed=ticket.get('prior_show',False)
    assist_consumed=ticket.get('prior_assist',False)
    review_consumed=ticket.get('prior_review',False)
    taught_consumed=ticket.get('prior_taught',False)
    alignment_consumed=ticket.get('prior_alignment',False)
    elbow_start_consumed=ticket.get('prior_elbow_start',False)
    coupled_consumed=ticket.get('prior_coupled',False)
    evidence=ticket.get('pickup_source')
    review=ticket.get('current_review_source')
    coupled=ticket.get('coupled_source')
    running=None
    latched=''
    support=ticket.get('initial_hold') or dict(goals=origin['goals'],ticks=origin['ticks'])
    pending_fault_anchor=False
    def publish(h,phase,reason='',good=True):
        state=dict(h,controller='held-config4',pid=os.getpid(),session=req['session'],seq=req['seq'],
                   cold_origin=req['session'],active=True,at=time.time(),phase=phase,
                   reason=reason,mode='pause',ready4=False,feedback_valid=good,ids=list(IDS),five_only=True,
                   light='sensor',tracking=False,following=False,config_owner=owner,
                   config_protocol=PROTOCOL,config_hold=support,probe_consumed=consumed,show_consumed=show_consumed,
                   assist_consumed=assist_consumed,pickup_source=evidence,
                   current_review_source=review,current_review_consumed=review_consumed,
                   taught_consumed=taught_consumed,coupled_source=coupled,coupled_consumed=coupled_consumed,elbow_align_consumed=alignment_consumed,elbow_start_consumed=elbow_start_consumed,config_actions=list(ACTIONS))
        if not running and phase=='support_restored' and at_desk(h):
            state.update(phase='read',mode='read',light='full')
        if running:
            state.update(config_action=running['kind'],config_action_seq=running['seq'])
            if running['kind'] in SHOWS:
                state.update(controller='V4',owner_module='held-config4',seq=h.get('seq',running['seq']),
                             mode=h.get('mode','smart'),light=h.get('light','sensor'),style=h.get('style','greet'),
                             tracking=h.get('tracking',False),following=h.get('following',False),show_after_rise=True)
        if not good:state['torque_on']=[]
        store(STATE,state)
    with bus() as fd:
        while not stopped:
            t=time.monotonic()
            ticket=load(TICKET)
            def check():
                guard(not stopped and ticket['owner']==owner and ticket['origin']==origin and
                      load(REQUEST)==req and load(TICKET)==ticket,'配置诊断已取消')
                if ticket.get('kind'):
                    guard(ticket.get('born') and proc_start(ticket['foreground'])==ticket['born'],'肘部试验前台请求已退出')
            h={}
            try:
                h=sample(fd)
                if pending_fault_anchor:
                    support=dict(goals=h['raw_goals'],ticks=h['ticks'])
                    pending_fault_anchor=False
                held(h,support['goals'],support['ticks'])
                good=True
                reason=latched
            except Exception as exc:
                good=False
                reason=latched or str(exc)
            publish(h,'fault_hold' if reason else 'support_restored',reason,good=bool(h))
            if ticket['token']!=last and not stopped:
                last=ticket['token']
                result=dict(token=last,owner=owner,origin=origin)
                try:
                    check()
                    guard(good,reason)
                    kind=ticket.get('kind')
                    if kind in ACTIONS:
                        guard(inspected==ticket['inspection'] and not latched and
                              0<=time.monotonic()-ticket['stamp']<2,'动作缺少本次配置回执或请求过期')
                        allowed(kind,dict(h,phase='support_restored',show_consumed=show_consumed,
                                probe_consumed=consumed,assist_consumed=assist_consumed,
                                current_review_consumed=review_consumed,coupled_consumed=coupled_consumed,
                                taught_consumed=taught_consumed,elbow_align_consumed=alignment_consumed,elbow_start_consumed=elbow_start_consumed),
                                support,origin,evidence,review,coupled)
                        if kind==TAUGHT:taught_consumed=True
                        if kind==ELBOW_ALIGN:alignment_consumed=True
                        if kind==ELBOW_START:elbow_start_consumed=True
                        if kind==COUPLED:
                            guard(coupled==ticket.get('coupled_source'),'肩腕支撑来源变更')
                            coupled_consumed=True
                        coupled=None
                        if kind==REVIEW:
                            guard(review==ticket.get('current_review_source'),'起身电流复测来源改变')
                            review_consumed=True
                        if kind=='pickup-assist':
                            guard(evidence==ticket.get('pickup_source'),'起身辅助来源变更')
                            assist_consumed=True
                        if kind=='elbow-probe':consumed=True
                        else:show_consumed=True
                        running=ticket
                        path=RECORDS/f"{kind}-{last}.jsonl"
                        with path.open('x',encoding='utf8',buffering=1) as trace:
                            def report(row,phase,reason=''):
                                print(json.dumps(dict(row,phase=phase,reason=reason,at=time.time(),
                                                     action_seq=ticket['seq'],owner=owner)),file=trace)
                                publish(row,phase,reason)
                            report(h,'recheck' if kind in SHOWS else 'probe_source')
                            try:
                                actual,proof=execute_once(fd,support,kind,check,report,seq=running['seq'],
                                                          seconds=running.get('seconds',60),
                                                          **({'unload_goal':running['unload_goal']} if kind==RELIEF else {}))
                            except Exception as exc:
                                latched=str(exc)
                                try:actual=sample(fd)
                                except Exception:actual={}
                                running=None
                                if actual:
                                    support=dict(goals=actual['raw_goals'],ticks=actual['ticks'])
                                    report(actual,'fault_hold',latched)
                                else:pending_fault_anchor=True
                                raise
                            support=dict(goals=actual['raw_goals'],ticks=actual['ticks'])
                            running=None
                            report(dict(actual,action_receipt=proof),'support_restored')
                        signature=hashlib.sha256(path.read_bytes()).hexdigest()
                        if kind=='run-show':
                            evidence=(dict(archive=path.name,sha256=signature)
                                      if proof.get('completed') is False and not proof.get('desk_reached') else None)
                        elif kind=='pickup-assist':evidence=None
                        elif kind==REVIEW:review=None
                        result.update(ok=True,artifact=path.name,trace_sha256=signature,receipt=proof,hold=support)
                    else:
                        guard(ticket.get('kind') is None,'不支持的持位请求')
                        if ticket.get('pickup_source'):
                            rollback_source(dict(h,config_hold=support,pickup_source=ticket['pickup_source']),
                                            ticket,{},RECORDS)
                            evidence=ticket['pickup_source']
                        if ticket.get('current_review_source'):
                            review=current_review_source(dict(h,config_hold=support,
                                current_review_source=ticket['current_review_source']),ticket,{},RECORDS)
                        if ticket.get('coupled_source'):
                            coupled=coupled_source(dict(h,config_hold=support,coupled_source=ticket['coupled_source']),
                                                   ticket,{},RECORDS)
                        groups=scan(fd,support,check=check)
                        details=dict(result,groups=groups,at=time.time())
                        path=RECORDS/f"held-config-{last}.json"
                        with path.open('x',encoding='utf8') as output:json.dump(details,output,ensure_ascii=False)
                        inspected=last
                        result.update(ok=True,artifact=path.name,axes=[axis['settings'] for axis in groups[-1]['axes']])
                except Exception as exc:result.update(ok=False,error=str(exc))
                running=None
                store(RESULT,dict(result,at=time.time()))
            time.sleep(max(.01,.15-time.monotonic()+t))


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    mode=parser.add_mutually_exclusive_group(required=True)
    for kind in ('inspect',*ACTIONS):
        mode.add_argument('--'+kind,dest='kind',action='store_const',const=kind)
    mode.add_argument('--worker',metavar='TOKEN')
    parser.add_argument('--seconds',type=int,default=60)
    args=parser.parse_args()
    if args.worker:monitor(args.worker)
    else:print(json.dumps(inspect(None if args.kind=='inspect' else args.kind,args.seconds),ensure_ascii=False))
