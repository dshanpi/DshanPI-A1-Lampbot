"""One attended handoff from the recorded, powered observer. No torque writes."""
import json
import os
from pathlib import Path
import secrets
import signal
import subprocess
import sys
import time

from lamp_arm import BASE, guard, load, store
from observe_held import check_wrists, classify, is_stop
from powerwatch4 import identify, independent, sample
from servo import bus
from start4 import REQUEST, STATE, UNIT, dispatch, proc_start

TICKET = 'witness-handoff.json'
SOURCE = Path(__file__).resolve().parent
OBSERVER = SOURCE / 'observe_held.py'
ORIGINAL_SEQ = 1798279117608621163
PRIOR_SEQ = 1798279010021588170
TRACE = 1798278891536105431
Q = [2025,1572,2898,2309,2631]
P = [2025,1581,2924,2324,2633]
IDS = [1,2,3,4,5]


def unit():
    result = subprocess.run(['systemctl','--user','show','-p','ActiveState','-p','MainPID',UNIT],
                            capture_output=True,text=True,timeout=2)
    info = dict(line.split('=',1) for line in result.stdout.splitlines() if '=' in line)
    guard(result.returncode in (0,4) and 'ActiveState' in info,'无法确认服务归属')
    return info['ActiveState'], int(info.get('MainPID') or 0)


def observer_process(pid):
    try:
        proc = Path('/proc') / str(pid)
        args = [os.fsdecode(arg) for arg in (proc/'cmdline').read_bytes().split(b'\0') if arg]
        if not args or Path(args[0]).name not in ('python','python3','python'+sys.version.split()[0].rsplit('.',1)[0]):
            return False
        scripts = [arg for arg in args[1:] if arg not in ('-B','-u')]
        return len(scripts)==1 and ((proc/'cwd')/scripts[0]).resolve()==OBSERVER
    except (OSError, ValueError):
        return False


def stop_observer():
    subprocess.run(['systemctl','--user','--no-block','stop',UNIT],check=True,timeout=2)


def start_unit(script, *args):
    subprocess.run(['systemd-run','--user','--quiet','--collect','--unit='+UNIT,
                    '--working-directory='+str(BASE),'--property=Restart=no',
                    '--setenv=PYTHONPATH='+str(SOURCE)+os.pathsep+str(BASE),
                    sys.executable,str(script),*args],check=True,timeout=4)


def fixed_registers(h):
    guard(h.get('goals')==h.get('raw_goals')==Q and h.get('torque_on')==h.get('locked')==[1]*5
          and h.get('actual_caps')==[1000]*5 and len(h['ticks'])==5
          and all(abs(v-p)<=1 for v,p in zip(h['ticks'],P))
          and len(h['feedback'])==5 and all(len(r)==6 and r[0]==q and not r[1] and not any(r[4:])
                                             for q,r in zip(Q,h['feedback'])),
          '实测起点、扭矩、目标或内部位置发生变化')


def read_start(fd,check,snapshot,reread):
    h=snapshot(fd)
    fixed_registers(h)
    low=[i for i,v in zip(IDS,h['volts']) if v<5]
    if low:
        for axis in low:
            check()
            guard(axis in (4,5) and classify(reread(fd,axis))=='recovered','启动电压复读未恢复')
        guard(len(low)==1 and min(h['volts'])>=4.5,'多轴或深度电压异常已复读，需要新的启动请求')
        check()
        h=snapshot(fd)
        fixed_registers(h)
    guard(len(h['volts'])==len(h['temps'])==len(h['load'])==5
          and 5<=min(h['volts'])<=max(h['volts'])<=5.9 and 0<min(h['temps'])<=max(h['temps'])<38
          and all(0<=v<=cap for v,cap in zip(h['load'],(40,104,240,154,48))),'启动温度、电压或负载与已见证读数不符')
    return h


def lineage(state, prior, now):
    origin = state.get('unwind_request') or prior
    guard(state.get('controller')=='observe-held' and state.get('active') and state.get('five_only')
          and state.get('ids')==IDS and state.get('phase')=='fault_hold'
          and state.get('reason')=='已减小肘部偏差，保持承重' and state.get('moves')==0
          and state.get('feedback_valid') and 0<=now-state.get('at',0)<1.5
          and origin.get('cmd')=='unwind4' and origin.get('seq')==state.get('seq')==ORIGINAL_SEQ
          and origin.get('prior')==PRIOR_SEQ and str(origin.get('trace'))==str(TRACE)
          and state.get('session') and state['session']==origin.get('session')
          and type(state.get('pid')) is int and state['pid']>1,'监测进程或回调记录不符')
    receipt = state.get('stop_receipt')
    if receipt is None:
        guard(prior==origin and state.get('stop_ack_seq') is None,'请求已变化')
    else:
        guard(receipt==prior and is_stop(prior,origin['session'])
              and prior['seq']==state.get('stop_ack_seq') and prior['seq']>origin['seq'],'停止回执不符')
    fixed_registers(state)
    return origin


def check_stop(req, claim):
    return is_stop(req,claim['session']) and req['seq']>claim['seq'] and req['stamp']>=claim['stamp']


def vacant(status):
    return status in (('inactive',0),('failed',0))


def restore_state(job,get,put,h,request,clock):
    c=job['claim']
    current=job['previous'] if request==c else request
    state=dict(job['source'],**{k:v for k,v in h.items() if k!='pid'})
    state.update(at=clock.time(),pid=c['prior_pid'],unwind_request=job['origin'])
    if is_stop(current,c['session']):
        state.update(stop_ack_seq=current['seq'],stop_receipt=current)
    if current!=request:put(REQUEST,current)
    put(STATE,state)


def restore(job,get,put,*,dispatch,clock,service,alive,start,acquire,identity,snapshot):
    """Only roll back an unconsumed ticket after confirming the five raw targets again."""
    c=job['claim']
    request=get(REQUEST)
    if (not vacant(service()) or alive(c['prior_pid']) is not None
        or request not in (c,job['previous']) and not check_stop(request,c)):
        return False
    try:
        with acquire() as fd:
            identity(fd)
            h=snapshot(fd)
            fixed_registers(h)
    except Exception:
        # A changed pose or an unavailable register cannot attest the former
        # state. Restore observation without representing it as that state.
        with dispatch():
            ticket=get(TICKET)
            if ticket.get('job')!=job or ticket.get('status')!='pending' or not vacant(service()):
                return False
            put(TICKET,dict(job=job,status='observe-only',at=clock.time()))
            start(Path(__file__).resolve(),'--observe-only',json.dumps(job,separators=(',',':')))
        return True
    with dispatch():
        ticket=get(TICKET)
        if ticket.get('job')!=job or ticket.get('status')!='pending' or get(REQUEST)!=request or not vacant(service()):
            return False
        put(TICKET,dict(job=job,status='restored',at=clock.time()))
        restore_state(job,get,put,h,request,clock)
        start(OBSERVER)
    return True


def attended(get,put,*,dispatch,clock=time,service=unit,alive=proc_start,matching=observer_process,
             stop=stop_observer,start=start_unit,acquire=bus,identity=identify,snapshot=sample):
    # No blocking exit/arrival wait is performed under the normal stop/off lock.
    job=None
    try:
        with dispatch():
            h,prior=get(STATE),get(REQUEST)
            origin=lineage(h,prior,clock.time())
            pid=h['pid']
            born=alive(pid)
            guard(born and service()==('active',pid) and matching(pid) and alive(pid)==born,
                  '当前服务与被接管的监测进程不一致')
            c=dict(cmd='witness4',session=origin['session'],seq=clock.time_ns(),stamp=clock.monotonic(),
                   prior_pid=pid,prior_start=born,prior_seq=prior['seq'],nonce=secrets.token_hex(16))
            guard(c['seq']>prior['seq'],'请求序号无效')
            job=dict(claim=c,previous=prior,origin=origin,source=h)
            put(TICKET,dict(job=job,status='pending',at=clock.time()))
            stop()
            put(REQUEST,c)
        while not vacant(service()) or alive(pid) is not None:
            guard(clock.monotonic()-c['stamp']<5,'监测进程没有按时退出')
            clock.sleep(.04)
        guard(get(REQUEST)==c,'动作已取消')
        start(Path(__file__).resolve(),json.dumps(job,separators=(',',':')))
        next_probe=clock.monotonic()+.25
        while clock.monotonic()-c['stamp']<12:
            ticket=get(TICKET)
            guard(ticket.get('job')==job,'授权已变化')
            if ticket.get('status')=='accepted':return c
            if ticket.get('status')=='refused':raise RuntimeError(ticket.get('error') or '启动失败')
            guard(get(REQUEST)==c,'动作已取消')
            if clock.monotonic()>=next_probe:
                guard(not vacant(service()),'控制进程已退出')
                next_probe=clock.monotonic()+.5
            clock.sleep(.05)
        raise RuntimeError('未收到实测起点回执')
    except BaseException:
        if job is None:raise
        restore_by=clock.monotonic()+2
        while service() in (('deactivating',pid),('deactivating',0)) and clock.monotonic()<restore_by:
            clock.sleep(.04)
        if not restore(job,get,put,dispatch=dispatch,clock=clock,service=service,alive=alive,
                       start=start,acquire=acquire,identity=identity,snapshot=snapshot):
            with dispatch():
                if get(REQUEST)==c and (get(TICKET) or {}).get('status')!='accepted':
                    put(REQUEST,dict(cmd='stop',seq=clock.time_ns(),session=c['session'],stamp=clock.monotonic()))
        raise


def monitor(fd,claim,outcome,get,put,*,stopped,clock,snapshot,wrists):
    last={}
    ack=None
    while not stopped():
        req=get(REQUEST)
        if check_stop(req,claim):ack=req
        try:
            h=snapshot(fd)
            check_wrists(fd,h,wrists)
            last=h
            extra=dict(feedback_valid=True)
        except Exception as exc:
            h=last
            extra=dict(feedback_valid=False,torque_on=[],read_error=str(exc))
        row=dict(h)
        row.update(outcome)
        row.update(extra)
        row.update(controller='witness4',at=clock.time(),pid=os.getpid(),active=True,ids=IDS,
                   five_only=True,ready4=False,tracking=False,following=False,light='sensor',
                   session=claim['session'],seq=claim['seq'],wrist_rechecks=wrists)
        if ack:
            row.update(stop_ack_seq=ack['seq'],stop_receipt=ack)
            if row['phase']!='fault_hold':
                row.update(phase='dark' if ack['cmd']=='dark' else 'pause',mode='pause')
        put(STATE,row)
        clock.sleep(.13)


def worker(job,get,put,*,dispatch,stopped,run,clock=time,service=unit,alive=proc_start,
           acquire=bus,identity=identify,snapshot=sample,reread=independent,watch=monitor,
           resume=lambda:os.execv(sys.executable,[sys.executable,'-u',str(OBSERVER)])):
    c=job['claim']
    def check():
        guard(not stopped() and get(REQUEST)==c,'动作已取消，保持当前位置')
    def pending():
        ticket=get(TICKET)
        guard(ticket.get('status')=='pending' and ticket.get('job')==job,'交接记录已使用或不匹配')
    def note(status,**extra):
        put(TICKET,dict(job=job,status=status,at=clock.time(),**extra))
    with dispatch():
        pending()
        previous=get(STATE)
        guard(c['cmd']=='witness4' and c['session']==job['origin']['session'] and len(c['nonce'])==32
              and c['prior_pid']==job['source']['pid'] and c['prior_start']
              and c['prior_seq']==job['previous']['seq'] and c['seq']>c['prior_seq']
              and lineage(job['source'],job['previous'],job['source']['at'])==job['origin']
              and previous.get('pid')==c['prior_pid'] and previous.get('at',0)>=job['source']['at']
              and lineage(previous,job['previous'],previous['at'])==job['origin']
              and alive(c['prior_pid']) is None and service() in
              (('activating',os.getpid()),('active',os.getpid())), '交接进程身份不符')
        guard(0<=clock.monotonic()-c['stamp']<10,'交接请求已过期')
    with acquire() as fd:
        with dispatch():
            pending()
            note('validating')
        try:
            check()
            identity(fd)
            h=read_start(fd,check,snapshot,reread)
            check()
            with dispatch():
                check()
                guard(0<=clock.monotonic()-c['stamp']<12,'启动已过期')
                note('accepted')
            result=run(fd,c,check,h)
            guard(isinstance(result,dict) and result.get('phase') in ('read','fault_hold'),'缺少动作结果')
            outcome={k:result[k] for k in ('phase','reason','moves','look_reached') if k in result}
            outcome['mode']='read' if result['phase']=='read' else 'pause'
        except Exception as exc:
            state=get(STATE)
            previous=state if state.get('seq')==c['seq'] and state.get('controller')=='witness4' else {}
            outcome=dict(phase='fault_hold',mode='pause',reason=str(exc),moves=previous.get('moves',0),
                         look_reached=previous.get('look_reached',False))
            if get(TICKET).get('status')=='validating':
                try:
                    identity(fd)
                    unchanged=snapshot(fd)
                    fixed_registers(unchanged)
                except Exception:unchanged=None
                with dispatch():
                    note('refused',error=str(exc))
                    request=get(REQUEST)
                    if unchanged and not stopped() and (request==c or check_stop(request,c)):
                        restore_state(job,get,put,unchanged,request,clock)
                        try:
                            # The inherited user unit retains its MainPID; Python
                            # closes both the serial FD and the lock FD on exec.
                            resume()
                            return
                        except OSError as err:
                            outcome['reason']+='；只读进程切换失败：'+str(err)
        watch(fd,c,outcome,get,put,stopped=stopped,clock=clock,snapshot=snapshot,
              wrists=dict(job['source'].get('wrist_rechecks') or {}))


def main():
    def get(name):
        try:return load(name)
        except FileNotFoundError:return {}
    if sys.argv[1:]==['--attended']:
        claim=attended(get,store,dispatch=dispatch)
        print(json.dumps({'seq':claim['seq'],'accepted':True}),flush=True)
        return
    done=False
    def stop(*_):
        nonlocal done
        done=True
    signal.signal(signal.SIGTERM,stop)
    signal.signal(signal.SIGINT,stop)
    if len(sys.argv)==3 and sys.argv[1]=='--observe-only':
        job=json.loads(sys.argv[2])
        ticket=get(TICKET)
        guard(ticket.get('status')=='observe-only' and ticket.get('job')==job
              and unit() in (('activating',os.getpid()),('active',os.getpid())),'监测交接不匹配')
        with bus() as fd:
            monitor(fd,job['claim'],dict(phase='fault_hold',mode='pause',moves=0,
                    reason='起点已变化，保持只读监测',look_reached=False),get,store,
                    stopped=lambda:done,clock=time,snapshot=sample,wrists={})
        return
    guard(len(sys.argv)==2,'缺少一次性接管凭证')
    from witness4 import run
    from witness_desk4 import watch_desk
    worker(json.loads(sys.argv[1]),get,store,dispatch=dispatch,stopped=lambda:done,run=run,watch=watch_desk)


if __name__=='__main__':main()
