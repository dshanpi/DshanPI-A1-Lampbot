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
    with path.open(encoding='utf8') as stream:
        for line in stream:
            row=json.loads(line)
            stage,d=row['stage'],row['data']
            result['last_stage']=stage
            if d.get('tracking_input'):
                result['input']=d['tracking_input']
            if stage=='desk_verified':
                result['outcome']=d.get('show_outcome')
            if stage in ('tracking_interrupted','stopped'):
                result.update(result='stopped',reason=d.get('reason'))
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
    path=max((root/'offline/v4/records').glob('desk-contact-*.jsonl'),default=None)
    if path:
        try:
            out['last_run']=latest(path)
        except (ValueError,KeyError,TypeError,OSError):
            out['last_run']=dict(log=path.name,result='unverified')
    return out


if __name__=='__main__':
    try:
        print(json.dumps(status(Path.cwd(),time.time()),ensure_ascii=False,indent=2))
    except (ValueError,KeyError,TypeError,OSError) as exc:
        raise SystemExit('状态不可用，请勿启动动作。'+str(exc))
