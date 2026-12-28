"""Passive register comparison on a loaded five-axis lamp. Read operations only."""
import json,math,os,signal,time
from lamp_arm import BASE,guard,load,store
from powerwatch4 import IDS,read_exact,sample,identify,independent
from servo import bus,word

def parameters(fd,i):
    data=read_exact(fd,i,21,19)
    return decode_parameters(i,data)

def decode_parameters(i,data):
    return dict(id=i,position_p=data[0],position_d=data[1],position_i=data[2],
        minimum_startup_force=word(data[3:5]),cw_deadzone=data[5],ccw_deadzone=data[6],
        protection_current_raw=word(data[7:9]),operating_mode=data[12],protective_torque=data[13],
        protection_time=data[14],overload_torque=data[15],speed_p=data[16],speed_i=data[18])

def shoulder_drive_readback(fd,check):
    """Capture the position-loop settings and live shoulder/wrist command before moving."""
    scans=[]
    for _ in range(2):
        rows=[]
        for axis in (2,4):
            check()
            config=read_exact(fd,axis,21,19)
            run=read_exact(fd,axis,40,31)
            rows.append(dict(id=axis,at=time.time(),config_21_39=config.hex(),
                             live_40_70=run.hex(),settings=decode_parameters(axis,config),
                             torque_on=run[0],acceleration=run[1],goal=word(run[2:4]),
                             goal_time=word(run[4:6]),goal_speed=word(run[6:8]),
                             torque_limit=word(run[8:10]),encoder=word(run[16:18]),
                             speed_raw=word(run[18:20]),load_raw=word(run[20:22]),
                             voltage=run[22]/10,temperature=run[23],status=run[25],
                             moving=run[26],reference=word(run[27:29]),current_raw=word(run[29:31])))
        scans.append(rows)
    check()
    return dict(axes=[2,4],scans=scans)
def is_stop(request,session):
    return (isinstance(request,dict) and set(request)=={'cmd','session','seq','stamp'}
            and request['cmd'] in ('stop','dark') and request['session']==session
            and type(request['seq']) is int and request['seq']>0
            and type(request['stamp']) in (int,float) and math.isfinite(request['stamp']))

def passive_request(current,request,now):
    if request==current:return current
    if (is_stop(request,current['session']) and request['seq']>current['seq']
            and request['stamp']>=current.get('stamp',0)
            and 0<=now-request['stamp']<2):
        return request
    return None

def check_handoff(prev,command):
    owner = prev.get('controller')
    expected_moves = {'unwind4': 17, 'observe-held': 0}
    origin = prev.get('unwind_request',command) if owner=='observe-held' else command
    receipt = prev.get('stop_receipt') if owner=='observe-held' else None
    # A stop is a separate receipt. Keep the original command sequence tied
    # to the load-bearing hold even when room lighting changes.
    guard(isinstance(origin,dict) and type(origin.get('seq')) is int,'missing original unwind request')
    valid_request = command==origin and receipt is None and prev.get('stop_ack_seq') is None
    if receipt is not None:
        valid_request = (command==receipt and is_stop(receipt,prev.get('session'))
                         and receipt['seq']==prev.get('stop_ack_seq') and receipt['seq']>origin['seq'])
    guard(owner in expected_moves and prev.get('moves') == expected_moves[owner]
          and prev.get('phase') == 'fault_hold' and prev.get('reason') == '已减小肘部偏差，保持承重'
          and prev.get('active') and prev.get('five_only') and prev.get('ids') == list(IDS)
          and valid_request and origin.get('cmd') == 'unwind4' and type(origin.get('seq')) is int and origin['seq'] > 0
          and origin['seq'] == prev.get('seq') and origin.get('session') and origin['session'] == prev.get('session')
          and prev.get('feedback_valid') and len(prev.get('goals',[])) == 5 and prev['goals'] == prev.get('raw_goals')
          and prev.get('torque_on') == [1]*5 and prev.get('actual_caps') == [1000]*5
          and 0 <= time.time()-prev['at'] < 2 and type(prev.get('pid')) is int and prev['pid'] > 1
          and not os.path.exists('/proc/'+str(prev['pid'])), 'invalid handoff')
    return origin

def archived_trigger(command, records):
    """Rebuild the original stop sample, if both linked files agree."""
    try:
        seq = command['prior']
        trace = int(command['trace'])
        if type(seq) is not int or seq <= 0 or trace <= 0 or str(trace) != str(command['trace']):
            return None
        source = json.loads((records/'unwind-source.json').read_text(encoding='utf8'))
        with (records/f'show-{trace}.jsonl').open(encoding='utf8') as stream:
            last = None
            for line in stream:
                if line.strip():
                    last = line
        if last is None:
            return None
        stop = json.loads(last)
        # Older on-board stop records omit session tokens from both files.
        # Their exact command sequence, trace ID and five-axis sample bind them.
        if (source['controller'] != 'V4' or
                ('session' in stop and stop['session'] != source.get('session')) or
                ('prior_session' in command and command['prior_session'] != source.get('session')) or
                source['seq'] != seq or stop['seq'] != seq or source['phase'] != 'fault_hold' or
                stop['phase'] != source['phase'] or source['reason'] != 'elbow did not catch up' or
                stop['reason'] != source['reason'] or
                any(stop[key] != source[key] or len(stop[key]) != 5 for key in ('goals','ticks','load'))):
            return None
        return dict(reason=stop['reason'], axis=3, target=stop['goals'][2],
                    position=stop['ticks'][2], load=stop['load'][2])
    except (OSError,ValueError,TypeError,KeyError,IndexError):
        return None

def classify(replies):
    if not isinstance(replies,(list,tuple)) or len(replies) != 3:
        return 'incomplete'
    if any(not isinstance(row,(list,tuple)) or len(row) != 4 or
           any(type(v) not in (int,float) or not math.isfinite(v) for v in row)
           for row in replies):
        return 'invalid'
    if any(alarm for v,temp,alarm,moving in replies):
        return 'alarm'
    if any(v < 5 for v,temp,alarm,moving in replies):
        return 'repeat_low'
    if any(v > 5.9 or not 0 < temp < 38 or moving for v,temp,alarm,moving in replies):
        return 'abnormal'
    return 'recovered'

WRIST_RESULTS=('recovered','repeat_low','abnormal','alarm','incomplete','invalid','read_error')
EVENT_KEYS=('at','axis','raw_volts','replies','result','error')
MAX_COUNT=2**31-1

def wrist_summary(previous, event=None):
    """Keep one latest sample, one exception and a bounded set of counts."""
    counts=dict.fromkeys(WRIST_RESULTS,0)
    prior_counts=previous.get('counts')
    if isinstance(prior_counts,dict):
        for result in counts:
            value=prior_counts.get(result)
            if type(value) is int and value>=0:
                counts[result]=min(value,MAX_COUNT)
    elif previous.get('result') in counts:
        # An older snapshot retained only the most recent observation.
        counts[previous['result']]=1
    latest=event if event is not None else previous
    if event is not None:
        key=event['result']
        counts[key]=min(MAX_COUNT,counts[key]+1)
    row={k:latest[k] for k in EVENT_KEYS if k in latest}
    last_exception=previous.get('last_unrecovered')
    if previous.get('result') in counts and previous['result']!='recovered':
        last_exception=previous
    if row['result']!='recovered':
        last_exception=row
    failure=({k:last_exception[k] for k in EVENT_KEYS if k in last_exception}
             if isinstance(last_exception,dict) else None)
    row.update(counts=counts,counts_since=previous.get('counts_since',previous.get('at',row['at'])),
               last_unrecovered=failure)
    return row

def check_wrists(fd, snapshot, latest):
    for axis in (4,5):
        raw = snapshot['volts'][axis-1]
        if raw >= 5:
            continue
        event = dict(at=snapshot['at'], axis=axis, raw_volts=raw, replies=[])
        try:
            event['replies'] = independent(fd,axis)
            event['result'] = classify(event['replies'])
        except (OSError,RuntimeError,ValueError) as exc:
            event.update(result='read_error', error=str(exc)[:160])
        latest[str(axis)] = wrist_summary(latest.get(str(axis),{}),event)

def main():
    prev=load('scene-state.json')
    command=load('scene-request.json')
    # A fresh stop can land after the verified observer state was restored
    # and before this process reads the mailbox. Authenticate its predecessor
    # first, then apply the same stop-only transition used during polling.
    previous=command
    if prev.get('controller')=='observe-held' and 'unwind_request' in prev:
        previous=prev['unwind_request'] if prev.get('stop_receipt') is None else prev['stop_receipt']
    origin=check_handoff(prev,previous)
    command=passive_request(previous,command,time.monotonic())
    guard(command is not None,'invalid handoff request')
    trigger=archived_trigger(origin,BASE/'offline/v4/records')
    latest={k:wrist_summary(v) for k,v in (prev.get('wrist_rechecks') or {}).items()
            if k in ('4','5') and isinstance(v,dict) and v.get('result') in WRIST_RESULTS and 'at' in v}
    done=False
    def stop(*_):
        nonlocal done
        done=True
    signal.signal(signal.SIGINT,stop)
    signal.signal(signal.SIGTERM,stop)
    with bus() as fd:
        config=None
        last=None
        while not done:
            command=passive_request(command,load('scene-request.json'),time.monotonic())
            if command is None:break
            try:
                h=sample(fd)
                if config is None:
                    identify(fd)
                    readings=[[parameters(fd,i) for i in IDS] for _ in range(2)]
                    guard(readings[0]==readings[1],'parameters changed between reads')
                    config=readings[0]
                    store('offline/v4/records/servo-settings.json',dict(at=time.time(),registers=config))
                check_wrists(fd,h,latest)
                valid=True
                reason=prev['reason']
                last=h.copy()
            except Exception as exc:
                h=dict(last or {})
                valid=False
                reason=str(exc)
            h.update(at=time.time(),phase='fault_hold',mode='pause',reason=reason,active=True,pid=os.getpid(),
                     controller='observe-held',seq=prev['seq'],session=prev['session'],feedback_valid=valid,
                     ids=list(IDS),light='sensor',moves=0,tracking=False,following=False,five_only=True,
                     ready4=False,unwind_request=origin,wrist_rechecks=latest)
            if trigger:h['fault_trigger']=trigger
            if not valid:h['torque_on']=[]
            if done:break
            command=passive_request(command,load('scene-request.json'),time.monotonic())
            if command is None:break
            if command!=origin:
                h.update(stop_ack_seq=command['seq'],stop_receipt=command)
            store('scene-state.json',h)
            time.sleep(.13)
if __name__=='__main__':main()
