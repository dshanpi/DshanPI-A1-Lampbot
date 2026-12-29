"""Read-only status of the commissioned reference lamp. Never opens the bus."""
import json
import time
from pathlib import Path


def desk_pose(h):
    ticks=h.get('ticks') or []
    return (h.get('torque_on')==[1]*5 and h.get('raw_goals')==[2080,1744,2006,3171,2592]
            and len(ticks)==5 and all(abs(x-y)<=22 for x,y in zip(ticks,[2080,1744,2044,3171,2592])))


def latest(path):
    result={'log':path.name,'result':'unverified'}
    previous=None
    joint=None
    with path.open(encoding='utf8') as stream:
        for line in stream:
            row=json.loads(line)
            stage,d=row['stage'],row['data']
            result['last_stage']=stage
            if stage=='return_resume':
                result['return_only']=True
            if d.get('tracking_input'):
                result['input']=d['tracking_input']
            if stage=='desk_verified':
                result['outcome']=d.get('show_outcome')
            if stage=='coordinated':
                joint=d
            if stage=='tracking_interrupted' and 'voltage' in (d.get('reason') or ''):
                event=d.get('last_anomaly') or {}
                confirmation=(event.get('full_confirmation') or {}).get('payload') or []
                result['voltage_review']=dict(axis=event.get('id'),trigger_v=event.get('volts'),
                    confirmation_v=confirmation[22]/10 if len(confirmation)==31 else None,
                    short_v=[r[1] for r in event.get('samples',[]) if len(r)==5])
            if stage in ('tracking_interrupted','stopped'):
                result.update(result='stopped',reason=d.get('reason'))
                if joint and d.get('reason') in ('elbow failed to break away',
                        'elbow high-drive window elapsed','current or drive limit'):
                    # This is the last coordinated sample before any relief
                    # write. It must never be confused with the live hold.
                    result['last_coordinated']=dict(ticks=joint['ticks'],goals=joint['raw_goals'],
                        volts=joint['volts'],load=joint['load'],
                        current_raw=[r[3]&0x7fff for r in joint['feedback']])
            if result['result']!='stopped':
                ok=(stage=='final_readback' and previous is not None and previous['stage']=='desk_verified'
                    and desk_pose(previous['data']) and desk_pose(d))
                result['result']='desk_verified' if ok else 'unverified'
            previous=row
    return result


def status(root,now):
    s=json.loads((root/'scene-state.json').read_text(encoding='utf8'))
    age=now-s['at']
    fresh=0<=age<1.5 and s.get('feedback_valid') is True
    feedback=s.get('feedback') or []
    held=(fresh and s.get('controller')=='cold-observer4' and s.get('phase')=='pause'
          and s.get('ids')==[1,2,3,4,5] and s.get('locked')==[1]*5 and desk_pose(s)
          and len(feedback)==5 and all(len(r)==6 and not r[1] and not r[4] and not r[5] for r in feedback))
    out=dict(fresh=fresh,age_s=round(age,3),desk_held=held)
    for key in ('controller','phase','ticks','torque_on','volts','temps','load'):
        out[key]=s.get(key)
    if s.get('wrist_rechecks'):
        out['observer_wrist_rechecks']=s['wrist_rechecks']
    paths=sorted((root/'offline/v4/records').glob('desk-contact-*.jsonl'),reverse=True)
    for index,path in enumerate(paths[:2]):
        key='last_run' if index==0 else 'before_return'
        try:
            out[key]=latest(path)
        except (ValueError,KeyError,TypeError,IndexError,AttributeError,OSError):
            out[key]=dict(log=path.name,result='unverified')
        if not out[key].get('return_only'):
            break
    return out


if __name__=='__main__':
    try:
        print(json.dumps(status(Path.cwd(),time.time()),ensure_ascii=False,indent=2))
    except (ValueError,KeyError,TypeError,OSError) as exc:
        raise SystemExit('状态不可用，请勿启动动作。'+str(exc))
