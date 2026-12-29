"""Guarded cold owner for attended requests and the opt-in boot adapter."""
import json
import os
import secrets
import signal
import subprocess
import sys
import time
from contextlib import ExitStack, contextmanager
from pathlib import Path

from cold4 import Cold, clear, sample as cold_sample
from exit4 import identified
from lamp_arm import BASE, WRIST5_LOW_ALARM_RAW, guard, load, store
from link4 import STYLES, submit
from observe_held import classify
from owner4 import serve_recorded
from powerwatch4 import identify, independent, resting_registers, sample
from servo import bus

UNIT = 'a1-lamp-scenes.service'
RECEIPT = 'cold-start-receipt.json'
REQUEST = 'scene-request.json'
STATE = 'scene-state.json'


@contextmanager
def dispatch():
    import fcntl
    with (BASE / 'dispatch.lock').open('a') as handle:
        fcntl.flock(handle, fcntl.LOCK_EX)
        yield


def unit_occupied():
    reply = subprocess.run(['systemctl', '--user', 'show', '--property=ActiveState',
                            '--value', UNIT], capture_output=True, text=True, timeout=3)
    state = reply.stdout.strip()
    guard(reply.returncode in (0, 4) and state in
          ('active', 'activating', 'reloading', 'deactivating', 'inactive', 'failed', 'maintenance'),
          '无法确认现有控制服务状态')
    return state not in ('inactive', 'failed')


def proc_start(pid):
    try:
        stat = Path(f'/proc/{int(pid)}/stat').read_text()
        fields = stat.rsplit(')', 1)[1].split()
        return fields[19] if fields[0] != 'Z' else None
    except (OSError, ValueError, IndexError):
        return None


def off_feedback(h):
    """Physical feedback that permits retiring a passive reader before cold start."""
    f=h.get('feedback') or []
    return (h.get('five_only') and h.get('ids')==[1,2,3,4,5] and h.get('feedback_valid') is True
            and h.get('torque_on')==h.get('raw_goals')==h.get('load')==[0]*5
            and h.get('locked')==[1]*5 and h.get('actual_caps')==[1000]*5
            and len(h.get('ticks') or [])==5 and len(f)==5
            and all(len(row)==6 and not row[1] and not any(row[4:]) for row in f))


def previous_owner(h, now, retired=None, identity=proc_start):
    if retired and h.get('pid')==retired['pid'] and h.get('session')==retired['session'] and h.get('seq')==retired['seq']:
        guard(identity(retired['pid']) is None,'旧监测进程未退出')
        if retired.get('resume',{}).get('kind')=='rise':
            from rise_entry4 import display_hold
            display_hold(h,retired['resume'])
        elif 'resume' in retired:
            from cold_resume4 import held
            held(h,retired['resume']['goals'],retired['resume']['ticks'])
        else:guard(off_feedback(h),'五轴断力状态已变化')
        return
    if h.get('active') and now - h.get('at', 0) < 3:
        raise RuntimeError('已有控制进程持有关节，请查看当前运行状态。')
    if h.get('phase') in ('fault', 'fault_hold', 'unmonitored', 'thermal_review', 'recheck') and now - h.get('at', 0) < 3:
        raise RuntimeError('设备正在保护或复测。')


def launch_args(*args):
    subprocess.run(['systemd-run', '--user', '--quiet', '--collect', '--unit=' + UNIT,
                    '--working-directory=' + str(BASE), '--property=Restart=no',
                    '--setenv=PYTHONPATH=' + str(Path(__file__).resolve().parent) + os.pathsep + str(BASE),
                    sys.executable, str(Path(__file__).resolve()), *args],
                   check=True, timeout=6)

def launch(job):
    launch_args(json.dumps(job))


def observer_args(script,args):
    here=Path(__file__).resolve().parent
    if script==here/'witness_retry4.py' and len(args)==2:
        from witness_retry4 import BY_FLAG, DIAGNOSTIC
        route=BY_FLAG.get(args[0])
        return (route is not None and (args[0]==route.monitor_flag or args[0]==DIAGNOSTIC.worker_flag)
                and len(args[1])==32 and all(ch in '0123456789abcdef' for ch in args[1]))
    return ((script==here/'start4.py' and args==['--observe']) or
            (script==here/'observe_held.py' and not args) or (script==here/'powerwatch4.py' and len(args)==1))


def retire_observer(h,resume=None):
    from witness_entry4 import unit
    pid=h['pid']
    proc=Path('/proc')/str(pid)
    handle=os.pidfd_open(pid)
    try:
        born=proc_start(pid)
        args=[os.fsdecode(a) for a in (proc/'cmdline').read_bytes().split(b'\0') if a]
        guard(born and unit()==('active',pid) and len(args)>=2 and
              (proc/'exe').resolve()==Path(sys.executable).resolve(),'监测进程归属不符')
        script=((proc/'cwd')/args[1]).resolve()
        if resume:
            guard(script==Path(__file__).resolve() and len(args)==3,'正式退限控制进程不符')
            oldjob=json.loads(args[2])
            old=oldjob.get('claim') or {}
            eligible=(old.get('cmd')=='cold-start4' and old.get('seq')==resume.get('owner_seq',resume['seq'])
                      and old.get('session')==resume.get('owner_session',resume['session']))
            if 'parent_seq' in resume:
                parent=(oldjob.get('retired_observer') or {}).get('resume') or {}
                eligible=(eligible and parent.get('kind')=='rise' and parent.get('seq')==resume['parent_seq']
                          and parent.get('sha256')==resume['parent_sha256'] and parent.get('start_goals')==resume['start_goals'])
        else:eligible=observer_args(script,args[2:])
        guard(eligible and proc_start(pid)==born,
              '当前服务不是可交接的只读监测进程')
        signal.pidfd_send_signal(handle,signal.SIGTERM)
    finally:os.close(handle)
    return dict(pid=pid,born=born,session=h['session'],seq=h['seq'])


def restore_observer():
    launch_args('--observe')


def optical_precheck():
    from optic_witness4 import baseline
    _,quality=baseline()
    guard(quality.get('ok') is True,'静止画面未能建立肩部观察基准')


def attended(get, put, style, seconds, fold, *, dispatch, clock=time,
             occupied=unit_occupied, run=launch, identity=proc_start,
             retire=retire_observer, restore=restore_observer,resume_inward=False,resume_rise=False,after_cleanup=None,
             assist_elbow=False,assist_shoulder=False,watch_shoulder=False,shoulder_observed=False,optical_shoulder=False,relieve_pitch=False):
    guard(style in STYLES and type(seconds) is int and 12 <= seconds <= 60 and type(fold) is bool,
          '演示参数无效')
    guard(not shoulder_observed or watch_shoulder,'缺少现场肩部观察请求')
    guard(not relieve_pitch or style=='lift-return','肩部减偏差仅能独立执行')
    guard(not optical_shoulder or style=='greet' and not watch_shoulder and not shoulder_observed,
          '灯头相机验证需要独立的找人演示请求')
    if optical_shoulder:
        # The camera daemon also offers passive frames in hold. Keep the old
        # serial owner and request alive while focus settles and features are measured.
        original_request=get(REQUEST)
        optical_precheck()
    with dispatch():
        h=get(STATE)
        prior = get(REQUEST)
        if optical_shoulder:guard(prior==original_request,'相机预检期间动作请求已改变')
        pid = os.getpid()
        born = identity(pid)
        guard(born, '无法确认前台启动进程')
        claim = dict(cmd='cold-start4', session=secrets.token_hex(16), seq=clock.time_ns(),
                     stamp=clock.monotonic())
        job = dict(claim=claim, previous=prior, pid=pid, born=born)
        retired=None
        resume_lift=resume_rise or assist_elbow or assist_shoulder or watch_shoulder or optical_shoulder or relieve_pitch
        if resume_inward or resume_lift:
            guard(sum(bool(v) for v in (resume_inward,resume_rise,assist_elbow,assist_shoulder,watch_shoulder,optical_shoulder,relieve_pitch))==1,'只能选择一个继续动作')
            guard(occupied() and style in ('lift-return','greet') and not fold and 0<=clock.time()-h.get('at',0)<1.5
                  and prior.get('session')==h.get('session'),'当前无法从原位继续动作')
            if resume_lift:
                from rise_entry4 import evidence
                extra={'assist_shoulder':True} if assist_shoulder else {}
                if watch_shoulder or optical_shoulder:extra['watch_shoulder']=True
                if optical_shoulder:extra['optical_shoulder']=True
                if shoulder_observed:extra['shoulder_observed']=True
                if relieve_pitch:extra['relieve_pitch']=True
                source=evidence(h,prior,receipt=get(RECEIPT),legacy_cleanup=after_cleanup,
                                assist_elbow=assist_elbow or assist_shoulder or watch_shoulder or optical_shoulder or relieve_pitch,**extra)
                if relieve_pitch:job['relieve_pitch_only']=True
                if style=='greet':
                    job['show_after_rise']=dict(style=style,seconds=seconds)
            else:
                from cold_resume4 import evidence
                source=evidence(h,get(RECEIPT))
            retired=job['retired_observer']=dict(retire(h,source),resume=source)
        elif occupied():
            guard(h.get('active') and type(h.get('pid')) is int and h['pid']>1 and
                  0<=clock.time()-h.get('at',0)<1.5 and off_feedback(h) and identified(h['ticks']),
                  '当前服务未确认断力折叠位，本次未启动。')
            retired=job['retired_observer']=retire(h)
        else:previous_owner(h, clock.time())
    accepted = False
    try:
        if retired:
            while occupied() or identity(retired['pid']) is not None:
                guard(get(REQUEST)==prior and clock.monotonic()-claim['stamp']<4,'只读监测交接已取消或超时')
                clock.sleep(.04)
            with dispatch():
                guard(get(REQUEST)==prior and not occupied(),'已有新请求或其他控制进程')
                previous_owner(get(STATE),clock.time(),retired,identity)
        run(job)
        launched = clock.monotonic()
        probe_at = launched
        ready_since = None
        while True:
            notice = get(RECEIPT)
            if notice.get('session') == claim['session'] and notice.get('error'):
                raise RuntimeError(notice['error'])
            current = get(REQUEST)
            guard(current in (prior, claim), '冷启动已取消')
            if (relieve_pitch and current==claim and notice.get('session')==claim['session'] and
                    notice.get('seq')==claim['seq'] and notice.get('completed')=='pitch-relieved'):
                accepted=True
                return dict(style=style,seq=claim['seq'],pitch_relieved=True,goals=notice['goals'])
            if (resume_lift and current==claim and notice.get('session')==claim['session']
                    and notice.get('seq')==claim['seq'] and notice.get('completed')==style):
                accepted=True
                return dict(style=style,seq=claim['seq'],completed=True,show_outcome=notice.get('show_outcome'))
            if (resume_lift and current==claim and notice.get('session')==claim['session'] and
                    notice.get('completed')=='support-restored'):
                accepted=True
                return dict(style=style,seq=claim['seq'],completed=False,support_restored=True,goals=notice['goals'])
            h = get(STATE)
            if h.get('cold_origin') == claim['session']:
                age = (clock.monotonic()-h['arm_mono'] if 'arm_mono' in h else
                       clock.time()-h.get('at',0))
                guard(0 <= age < 20, '冷启动反馈已中断')
            else:
                guard(clock.monotonic()-launched < 15, '未收到冷启动控制进程回执')
            if (not resume_lift and current == claim and h.get('cold_origin') == claim['session']
                and h.get('controller') == 'V4' and h.get('seq') == claim['seq']):
                if ready_since is None:ready_since=clock.monotonic()
                guard(clock.monotonic()-ready_since < 300, '控制器未达到静止就绪条件')
                guard(h.get('phase') != 'fault_hold', h.get('reason') or '关节保护保持')
                if h.get('ready4'):
                    result = submit(get, put, style, seconds, fold, clock,
                                    dispatch=dispatch, expected_request=claim)
                    accepted = True
                    return result
            if clock.monotonic()>=probe_at:
                if not occupied():
                    notice=get(RECEIPT)
                    message=notice.get('error') if notice.get('session')==claim['session'] else ''
                    raise RuntimeError(message or '冷启动控制服务已退出')
                probe_at=clock.monotonic()+1.
            clock.sleep(.20)
    finally:
        if not accepted:
            if retired:
                deadline=clock.monotonic()+2
                while identity(retired['pid'])==retired['born'] and clock.monotonic()<deadline:clock.sleep(.04)
            with dispatch():
                if get(REQUEST) == claim:
                    cleanup=dict(cmd='stop',session=claim['session'],seq=clock.time_ns(),stamp=clock.monotonic(),
                                 cleanup_of=claim['seq'])
                    put(REQUEST,cleanup)
                    notice=get(RECEIPT) or {}
                    if notice.get('session')==claim['session'] and notice.get('error'):
                        put(RECEIPT,dict(notice,cleanup_stop=cleanup))
                if retired and identity(retired['pid']) is None and not occupied():
                    restore()


@contextmanager
def cold_trace(seq):
    path = BASE / 'offline/v4/records' / f'start4-{seq}.jsonl'
    with path.open('x',encoding='utf8',buffering=1) as out:
        def record(h):
            print(json.dumps({k:v for k,v in h.items() if k not in ('session','cold_origin')},
                             separators=(',',':')),file=out)
        yield record


def adopt_desk_feedback(a,frame,*,pending_wrist=False):
    """Transfer the final physical snapshot into the same energized arm object."""
    from scene4 import DESK,READ,diff,valid_joint_temperatures
    guard(a.stock_verified and a.goal==frame.get('raw_goals')==frame.get('goals')==READ and
          diff(frame['ticks'],DESK)<=22 and frame['torque_on']==frame['locked']==[1]*5 and
          frame['actual_caps']==[1000]*5 and len(frame['feedback'])==5 and
          all(r[0]==q and not r[1] and not any(r[4:]) for r,q in zip(frame['feedback'],READ)) and
          (valid_joint_temperatures(frame['temps'],True) if getattr(a,'elbow_support_reviewed',False)
           else 0<min(frame['temps'])<=max(frame['temps'])<38) and len(frame['volts'])==5 and
          all(5<=v<=5.9 for v in frame['volts'][:4]) and
          (WRIST5_LOW_ALARM_RAW<frame['volts'][4]*10<50 if pending_wrist else 5<=frame['volts'][4]<=5.9),
          '桌面照明位置或供电未确认')
    if pending_wrist:return
    a.pos=frame['ticks'][:]
    a.start=a.pos[:]
    a.torque[:5]=frame['torque_on']
    a.feedback=[r[:] for r in frame['feedback']]
    a.current_load=frame['load'][:]
    a.volts[:5]=frame['volts']
    a.temp[:5]=frame['temps']


def confirm_elbow_temperature(fd,check,snapshot,reread,*,support_only=False):
    """Confirm the bearing axis temperature on this already identified bus."""
    from scene4 import valid_joint_temperatures
    check()
    short=reread(fd,3)
    check()
    frame=snapshot(fd)
    if not support_only:
        frame=review_elbow_boundary(frame,fd,check,snapshot,reread,short[-1][1] if len(short)==3 else None)
    temps=frame['temps']
    guard(valid_joint_temperatures(temps,True,support_only=support_only) and len(short)==3 and all(len(r)==4 and
          5<=r[0]<=5.9 and 0<r[1]<(50 if support_only else 47) and abs(r[1]-temps[2])<=1 and r[2:]==[0,0] for r in short)
          and (not support_only or max(r[1] for r in short)-min(r[1] for r in short)<=1)
          and not any(frame['feedback'][2][4:]),'肘部独立温度、电压或静止状态未确认')
    frame['elbow_short_review']=short
    return frame


def review_elbow_boundary(frame,fd,check,snapshot,reread,baseline):
    """Verify a single boundary sample with fixed targets and no motion."""
    from scene4 import valid_joint_temperatures
    temperature=frame['temps'][2]
    if temperature<47:return frame
    guard(temperature==47 and baseline is not None and 0<temperature-baseline<=2 and baseline<47
          and frame['torque_on']==frame['locked']==[1]*5 and frame['actual_caps']==[1000]*5 and
          all(f[0]==g and not f[1] and not any(f[4:]) for g,f in zip(frame['goals'],frame['feedback'])) and
          frame['goals']==frame['raw_goals'] and all(5<=v<=5.9 for v in frame['volts']) and
          all(0<t<38 for i,t in enumerate(frame['temps']) if i!=2),'肘温采样越界或同时存在其他异常')
    check()
    replies=reread(fd,3)
    check()
    fresh=snapshot(fd)
    check()
    fresh_temp=fresh['temps'][2]
    guard(valid_joint_temperatures(fresh['temps'],True) and abs(fresh_temp-baseline)<=1 and len(replies)==3 and
          all(len(r)==4 and 5<=r[0]<=5.9 and 0<r[1]<47 and abs(r[1]-baseline)<=1 and
              abs(r[1]-fresh_temp)<=1 and r[2:]==[0,0] for r in replies) and
          all(fresh[k]==frame[k] for k in ('raw_goals','goals','torque_on','locked','actual_caps')) and
          all(abs(a-b)<=2 for a,b in zip(fresh['ticks'],frame['ticks'])) and
          all(f[0]==g and not f[1] and not any(f[4:]) for g,f in zip(fresh['goals'],fresh['feedback'])) and
          all(5<=v<=5.9 for v in fresh['volts']),'肘温越界后独立复读仍异常')
    fresh['elbow_boundary_review']=dict(trigger=frame,short=replies)
    return fresh


def worker(job, get, put, *, dispatch, stopped, clock=time, alive=proc_start,
           acquire=bus, identity=identify, snapshot=cold_sample, reread=independent,
           adopt=Cold, serve=serve_recorded, open_trace=cold_trace):
    claim = job['claim']
    token = claim['session']
    goal_changes = 0
    last_goals = None
    logged_fault = False
    logged_restore=False
    scene=job.get('show_after_rise')
    scene_options=None
    prior_options=None
    scene_result={}
    boot_revision = job.get('boot_revision')
    if boot_revision is not None:
        from boot4 import check_lease, owner_view
        guard(not job.get('retired_observer') and not scene, '开机只允许全新冷启动')
    def report(error):
        notice=dict(session=token, at=clock.time(), error=str(error))
        source=(job.get('retired_observer') or {}).get('resume')
        if source and 'receipt' in source:notice['source_receipt']=source['receipt']
        put(RECEIPT,notice)

    def validate(expected):
        guard(not stopped() and alive(job['pid']) == job['born'] and job['born'],
              '前台请求已结束')
        guard(get(REQUEST) == expected, '冷启动已取消')
        if boot_revision is not None:
            check_lease(get, token, boot_revision, clock.monotonic())
        if scene_options is not None and expected==claim:
            options=get('options.json') or {}
            guard(all(options.get(k)==scene_options[k] for k in ('intent','mode','show4_token','show4_style')),
                  '灯光或场景已切换')

    def publish(h, phase, reason='', **extra):
        nonlocal goal_changes, last_goals
        goals = h.get('raw_goals',h.get('goals'))
        if goals is not None:
            goals=tuple(goals)
            if last_goals is not None and goals != last_goals:goal_changes += 1
            last_goals=goals
        valid=h.get('feedback_valid',True)
        row = dict(h, phase=phase, reason=reason, active=True, feedback_valid=valid,
                   session=token, seq=claim['seq'], cold_origin=token, controller='cold-start4',
                   at=clock.time(), pid=os.getpid(), ids=[1,2,3,4,5], five_only=True,
                   ready4=False, tracking=False, moves=goal_changes, mode='pause', light='sensor',
                   **extra)
        if not valid:row['torque_on']=[]
        if boot_revision is not None:
            row['arm_mono'] = clock.monotonic()
        if scene_options is not None and phase not in ('fault_hold','support_restored'):
            row.update(show_after_rise=True,style=scene['style'],mode=h.get('mode','pause'),
                       light=h.get('light','sensor'),tracking=h.get('tracking',False))
        nonlocal logged_fault,logged_restore
        if (phase!='fault_hold' or not logged_fault) and (phase!='support_restored' or not logged_restore):
            record(row)
            if phase == 'fault_hold':logged_fault=True
            if phase=='support_restored':logged_restore=True
        put(STATE,row)

    def cold_pose(h):
        guard(h['locked'] == [1]*5 and h['torque_on'] == h['raw_goals'] == [0]*5
              and h['actual_caps'] == [1000]*5 and identified(h['ticks']),
              '当前五轴不符合断电重启后的折叠起点。')

    try:
        retired=job.get('retired_observer') or {}
        resume=retired.get('resume')
        rising=bool(resume and resume.get('kind')=='rise')
        relieve=bool(resume and resume.get('relieve_pitch'))
        guard(bool(job.get('relieve_pitch_only'))==relieve and not (relieve and scene),
              '肩部减偏差请求与现场记录不匹配')
        if scene is not None:
            guard(rising and isinstance(scene,dict) and scene.get('style')=='greet' and
                  type(scene.get('seconds')) is int and 12<=scene['seconds']<=60,'续行场景参数无效')
        guard(claim['cmd'] == 'cold-start4' and type(claim['seq']) is int and claim['seq']>0 and len(token) == 32 and
              0 <= clock.monotonic() - claim['stamp'] < 6, '冷启动请求已过期')
        validate(job['previous'])
        previous_owner(get(STATE), clock.time(),job.get('retired_observer'),alive)
        with ExitStack() as stack:
            fd=stack.enter_context(acquire())
            identity(fd)
            if rising:
                from cold_resume4 import qualify
                from rise_resume4 import verify_rise_hold,resume_rise as finish_rise
                if relieve:from rebalance_entry4 import verify_pitch_relief_hold as verify_rise_hold
                from rise_entry4 import display_hold,verify_archive,reviewed_wrist_axis,stable_held_sample
                display_hold(get(STATE),resume)
                verify_archive(resume)
                def review_wrist(h,source):
                    guard(reviewed_wrist_axis(h['volts'],source.get('assist_elbow')),
                          '接管复测的电压超出独立复读范围')
                    verify_rise_hold(h,source,review_wrist=True)
                if resume.get('assist_elbow'):
                    from assist_splice4 import assist_and_return as finish_rise
                    fixed_elbow=resume.get('assist_next') is True and not resume.get('assist_recovered')
                    initial=(snapshot(fd) if resume.get('fresh_wrist4_review') or resume.get('pair_handoff_review') else
                             confirm_elbow_temperature(fd,lambda:validate(job['previous']),snapshot,reread,support_only=fixed_elbow))
                    resume=dict(resume,assist_temperature_verified=True,assist_support_temperature_verified=fixed_elbow)
                else:initial=snapshot(fd)
                if resume.get('fresh_wrist4_review') and initial['volts'][3]<5:
                    raise RuntimeError(f"4号重新复核失败，首张完整电压 {initial['volts']}")
                if resume.get('pair_handoff_review'):
                    guard(all(5<=v<=5.9 for v in initial['volts']) or reviewed_wrist_axis(initial['volts'],True)==5,
                          f"肩腕接管复核失败，首张完整电压 {initial['volts']}")
                if min(initial['volts'])<5:review_wrist(initial,resume)
                else:verify_rise_hold(initial,resume)
            elif resume:
                from cold_resume4 import evidence,held,qualify
                from cold4 import resume_cold
                guard(evidence(get(STATE),get(RECEIPT))==resume,'原退限记录或监测状态已变化')
                held(snapshot(fd),resume['goals'],resume['ticks'])
            else:cold_pose(snapshot(fd))
            with dispatch():
                validate(job['previous'])
                previous_owner(get(STATE), clock.time(),job.get('retired_observer'),alive)
                record=stack.enter_context(open_trace(claim['seq']))
                if resume:
                    record(dict(phase='resume_source',at=clock.time(),source={
                        k:resume[k] for k in ('start','start_goals','ticks','goals','moves','seq','sha256') if k in resume}))
                put(REQUEST, claim)
            approach_started = False
            try:
                if scene is not None:
                    with dispatch():
                        validate(claim)
                        prior_options=get('options.json') or {}
                        scene_options=dict(prior_options,mode='auto',intent='show4',track=False,
                                           show4_style=scene['style'],show4_token=claim['seq'],preflight=clock.time())
                        camera_start=clock.monotonic()
                        put('options.json',scene_options)
                start = clock.monotonic()
                count = 0
                anchor = None
                last_low = None
                last = start
                while not resume:
                    validate(claim)
                    h = snapshot(fd)
                    cold_pose(h)
                    t = clock.monotonic()
                    guard(t-start < 150, '折叠位未连续稳定')
                    latest=h
                    low=[i for i,v in enumerate(h['volts'],1) if v<5.0]
                    h['rereads']={}
                    if low:
                        try:
                            guard(len(low)==1 and low[0] in (4,5) and min(h['volts'])>=4.5 and
                                  max(h['volts'])<=5.9 and resting_registers(h),
                                  f'原帧电压或关节状态异常 {h["volts"]}')
                            guard(last_low is None or t-last_low>=2,'腕部低电压在两秒内重复')
                            axis=low[0]
                            last_low=t
                            validate(claim)
                            replies=h['rereads'][axis]=reread(fd,axis)
                            result=classify(replies)
                            guard(result=='recovered',f'{axis} 号独立复读 {result} {replies}')
                            validate(claim)
                            latest=h['confirmation']=snapshot(fd)
                            cold_pose(latest)
                            guard(clear(latest) and clock.monotonic()-t<=.25,
                                  '独立复读后的五轴全帧未恢复或超时')
                        except Exception as exc:
                            publish(h,'recheck',str(exc),clean=0,clean_seconds=0)
                            raise
                    poses=(h['ticks'],latest['ticks'])
                    if anchor is None:anchor=h['ticks'][:]
                    stable=all(abs(p-ref)<=2 for q in poses for p,ref in zip(q,anchor))
                    if not clear(latest) or not stable or t-last>.25:
                        count = 0
                        anchor=None
                    if not count:begin=t
                    if clear(latest) and stable:
                        count+=1
                        if anchor is None:anchor=h['ticks'][:]
                    last=clock.monotonic()
                    publish(h,'recheck',clean=count,clean_seconds=round(t-begin,2))
                    if count>=500 and t-begin>=60:break
                    clock.sleep(.12)
                check = lambda: validate(claim)
                if rising:
                    sample_hold=snapshot
                    if resume.get('assist_elbow'):
                        baseline=initial['temps'][2]
                        def sample_hold(port):
                            nonlocal baseline
                            if resume.get('assist_support_temperature_verified'):
                                readback=confirm_elbow_temperature(port,check,snapshot,reread,support_only=True)
                                guard(abs(readback['temps'][2]-initial['temps'][2])<=1 and
                                      all(abs(r[1]-initial['temps'][2])<=1 for r in readback['elbow_short_review']) and
                                      readback['raw_goals']==resume['goals'],'固定肘部减载预检期间温升或目标变化')
                                return readback
                            if resume.get('elbow_supply_review'):
                                readback=confirm_elbow_temperature(port,check,snapshot,reread)
                                guard(readback['volts'][2]>=5 and readback['raw_goals']==resume['goals'],
                                      '肘部追加电源复读未恢复或目标变化')
                                return readback
                            readback=review_elbow_boundary(snapshot(port),port,check,snapshot,reread,baseline)
                            baseline=readback['temps'][2]
                            return readback
                    observed=snapshot if resume.get('fresh_wrist4_review') or resume.get('pair_handoff_review') else sample_hold
                    while True:
                        frame=qualify(fd,resume,check,publish,clock,observed,reread,verify_rise_hold,
                                      initial=initial,review=review_wrist)
                        if scene is None:break
                        check()
                        target=get('target.json') or {}
                        camera=get('state.json') or {}
                        if (camera.get('camera_open') and not camera.get('camera_fault') and
                                camera.get('at',0)>=scene_options['preflight'] and 0<=clock.time()-camera['at']<1 and
                                camera_start<=target.get('stamp',0)<=clock.monotonic() and
                                clock.monotonic()-target['stamp']<.45):
                            break
                        guard(clock.monotonic()-camera_start<6,'起立演示未收到新的相机画面')
                        initial=frame
                    if resume.get('assist_neutral_shoulder'):
                        from observe_held import shoulder_drive_readback
                        diagnostic=shoulder_drive_readback(fd,check)
                        frame=dict(frame,shoulder_diagnostic=diagnostic)
                        publish(frame,'recheck')
                    if resume.get('wrist_handoff_axis'):
                        axis=resume['wrist_handoff_axis']
                        guard(axis in (4,5),'腕复核轴标识无效')
                        groups=[]
                        try:
                            for _ in range(2):
                                check()
                                group=reread(fd,axis)
                                groups.append(group)
                                guard(len(group)==3 and all(len(r)==4 and 5<=r[0]<=5.9 and 0<r[1]<38 and
                                          r[2:]==[0,0] for r in group),'接管前腕部追加复读异常')
                            check()
                            fresh=sample_hold(fd)
                            verify_rise_hold(fresh,resume)
                            guard(stable_held_sample(fresh['ticks'],frame['ticks'],resume,default=2),
                                  '追加腕部复读期间姿势变化')
                        except RuntimeError as err:
                            publish(dict(frame,wrist_handoff_axis=axis,wrist_handoff_reviews=groups),'recheck',str(err))
                            raise
                        qualification={k:frame[k] for k in ('fresh_wrist4_source','fresh_wrist4_seconds',
                                       'fresh_wrist4_rounds','pair_handoff_passed','support_retrace_only') if k in frame}
                        frame=dict(fresh,**qualification,wrist_handoff_axis=axis,wrist_handoff_reviews=groups)
                        publish(frame,'recheck')
                    check()
                    if scene is not None:
                        resume=dict(resume,show_after_rise=scene)
                    approach_started=True
                    if relieve:
                        from pitch_assisted_shoulder4 import relieve as withdraw_shoulder
                        returned,proof=withdraw_shoulder(fd,check,publish,frame,resume)
                        q=resume['relieve_pitch']['end_goals']
                        check()
                        fresh=snapshot(fd)
                        guard(proof.get('restored') is True and proof.get('goals')==returned['raw_goals']==returned['goals']==q and
                              fresh['raw_goals']==fresh['goals']==q and fresh['torque_on']==fresh['locked']==[1]*5 and
                              fresh['actual_caps']==[1000]*5 and len(fresh['ticks'])==len(fresh['feedback'])==5 and
                              all(abs(x-y)<=2 for x,y in zip(fresh['ticks'],returned['ticks'])) and
                              all(f[0]==g and not f[1] and not any(f[4:]) for f,g in zip(fresh['feedback'],q)),
                              '肩部撤回后目标、静止实位或扭矩未确认')
                        check()
                        publish(dict(fresh,pitch_relief_receipt=proof),'support_restored')
                        put(RECEIPT,dict(session=token,seq=claim['seq'],completed='pitch-relieved',goals=q,
                                         ticks=fresh['ticks'],at=clock.time()))
                        while not stopped() and get(REQUEST)==claim:
                            clock.sleep(.25)
                            held=snapshot(fd)
                            guard(held['raw_goals']==held['goals']==q and held['torque_on']==held['locked']==[1]*5,
                                  '肩部撤回后持位发生变化')
                            publish(held,'support_restored')
                        return
                    desk=None
                    restored=None
                    def report_rise(h,phase,reason=''):
                        nonlocal desk,restored
                        if phase=='read' and h.get('look_reached') and 'raw_goals' in h:desk=h
                        if phase=='offload_hold' and h.get('support_stage') in (
                                'paired_restored','neutral_restored','neutral_review_only','fixed_wrist_reverse_restored','fixed_wrist_review_only'):
                            restored=h.copy()
                        publish(h,phase,reason)
                    try:a=finish_rise(fd,check,report_rise,frame,resume)
                    except RuntimeError as exc:
                        if restored is None:raise
                        if (resume.get('assist_pair_return') and restored.get('support_stage')=='paired_restored' and
                                str(exc)=='paired support restored; holding original targets'):
                            q=resume['assist_pair_return']['packets'][0]
                        elif (resume.get('assist_neutral_shoulder') and restored.get('support_stage')=='neutral_restored' and
                                str(exc)=='neutral shoulder test restored; holding original targets'):
                            q=resume['assist_neutral_shoulder']['origin']
                        elif (resume.get('assist_neutral_shoulder') and restored.get('support_stage')=='neutral_review_only'
                                and str(exc)=='neutral shoulder review held; no movement issued' and goal_changes==0
                                and not (restored.get('motion_io') or {}).get('issued')):
                            q=resume['assist_neutral_shoulder']['origin']
                        elif (resume.get('assist_fixed_wrist_reverse') and
                              (restored.get('support_stage')=='fixed_wrist_reverse_restored' and
                               str(exc)=='fixed wrist reverse restored; holding original targets' or
                               restored.get('support_stage')=='fixed_wrist_review_only' and goal_changes==0 and
                               str(exc)=='fixed wrist review held; no movement issued')):
                            q=resume['assist_fixed_wrist_reverse']['origin']
                        else:raise
                        check()
                        fresh=snapshot(fd)
                        guard(restored['goals']==q==fresh['goals']==fresh['raw_goals'] and
                              fresh['locked']==fresh['torque_on']==[1]*5 and fresh['actual_caps']==[1000]*5 and
                              len(fresh['feedback'])==len(q)==5 and all(len(f)==6 and f[0]==g and not f[1]
                              and not any(f[4:]) for f,g in zip(fresh['feedback'],q)),
                              '肩腕撤回后缺少原目标、扭矩和静止反馈')
                        publish(fresh,'support_restored')
                        put(RECEIPT,dict(session=token,seq=claim['seq'],completed='support-restored',goals=q,at=clock.time()))
                        while not stopped() and get(REQUEST)==claim:
                            clock.sleep(.25)
                            observed=snapshot(fd)
                            guard(observed['raw_goals']==q==observed['goals'] and observed['torque_on']==[1]*5,
                                  '撤回后保持状态变化')
                            publish(observed,'support_restored')
                        return
                    check()
                    guard(desk is not None and 0<=clock.time()-desk['at']<.5,'缺少桌面最终寄存器回读')
                    if scene is not None:
                        guard(desk.get('show_outcome') in ('followed','lost_person','no_person'),'缺少找人或跟随完成回执')
                        scene_result={k:desk[k] for k in ('show_outcome','person_seen','track_samples','pan_steps','nods') if k in desk}
                    if min(desk['volts'])<5:
                        adopt_desk_feedback(a,desk,pending_wrist=True)
                        replies=reread(fd,5)
                        check()
                        fresh=snapshot(fd)
                        publish(dict(fresh,desk_review=dict(trigger=desk,short=replies)),'recheck')
                        guard(classify(replies)=='recovered','桌面照明交接的腕部短读未恢复')
                        desk=fresh
                    adopt_desk_feedback(a,desk)
                elif resume:
                    frame=qualify(fd,resume,check,publish,clock,snapshot,reread)
                    check()
                    approach_started=True
                    a=resume_cold(fd,check,publish,frame,resume['start'])
                else:
                    a = adopt(fd, check, publish)
                    check()
                    if boot_revision is not None:
                        check_lease(get, token, boot_revision, clock.monotonic(), camera=True)
                    approach_started = True
                    a.approach()
                check()
                announced=False
                def save(name, h):
                    nonlocal announced
                    if name==STATE:
                        h=dict(h,cold_origin=token)
                        if boot_revision is not None:
                            h['arm_mono'] = clock.monotonic()
                        if scene_result and h.get('seq',claim['seq'])==claim['seq'] and h.get('phase')=='read':
                            h.update(scene_result)
                    put(name,h)
                    if rising and not announced and name==STATE and h.get('active') and h.get('phase')=='read' and h.get('feedback_valid'):
                        with dispatch():
                            check()
                            notice=dict(session=token,seq=claim['seq'],completed='lift-return',at=clock.time())
                            if scene is not None:notice.update(completed=scene['style'],**scene_result)
                            put(RECEIPT,notice)
                            announced=True
                view = get if boot_revision is None else owner_view(get, token, boot_revision, clock)
                serve(a, get=view, save=save, clock=clock.monotonic, sleep=clock.sleep,
                      abort=stopped)
            except Exception as exc:
                if scene_options is not None:
                    with dispatch():
                        if get('options.json')==scene_options:put('options.json',prior_options)
                    scene_options=None
                if not approach_started:
                    try:
                        final = snapshot(fd)
                    except Exception:
                        final = {}
                    if final.get('torque_on') == final.get('raw_goals') == [0]*5:
                        row=dict(final, at=clock.time(), active=False, feedback_valid=True,
                            phase='pause',reason=str(exc),mode='pause',controller='cold-start4',
                            ids=[1,2,3,4,5],five_only=True,ready4=False,tracking=False,
                            cold_origin=token,session=token,seq=claim['seq'],moves=goal_changes)
                        record(row)
                        put(STATE,row)
                        report(exc)
                        return
                report(exc)
                while not stopped():
                    try:
                        publish(snapshot(fd), 'fault_hold', str(exc))
                    except Exception:
                        row = dict(at=clock.time(), phase='fault_hold', reason=str(exc),
                            active=True, feedback_valid=False, controller='cold-start4', pid=os.getpid(),
                            cold_origin=token, seq=claim['seq'], session=token, five_only=True,
                            ids=[1,2,3,4,5], moves=goal_changes, ready4=False, torque_on=[])
                        if not logged_fault:
                            record(row)
                            logged_fault=True
                        put(STATE,row)
                    clock.sleep(.15)
    except Exception as exc:
        report(exc)
        raise


def main():
    done = False
    def stop(*_):
        nonlocal done
        done = True
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    def get(name):
        try:return load(name)
        except FileNotFoundError:return {}
    if sys.argv[1:]==['--observe']:
        from witness_entry4 import monitor
        req=get(REQUEST)
        phase='dark' if req.get('cmd')=='dark' else 'pause'
        outcome=dict(phase=phase,mode='pause',reason='五轴只读监测',moves=0)
        def save(name,h):store(name,dict(h,controller='cold-observer4') if name==STATE else h)
        with bus() as fd:
            monitor(fd,req,outcome,get,save,stopped=lambda:done,clock=time,snapshot=sample,wrists={})
        return
    job=json.loads(sys.argv[1])
    dispatch_job=dispatch
    if 'boot_revision' in job:
        from desk_dispatch4 import dispatch as dispatch_job
    try:worker(job,get,store,dispatch=dispatch_job,stopped=lambda:done)
    finally:
        if job.get('retired_observer') and not done:
            os.execv(sys.executable,[sys.executable,str(Path(__file__).resolve()),'--observe'])


if __name__ == '__main__':
    main()
