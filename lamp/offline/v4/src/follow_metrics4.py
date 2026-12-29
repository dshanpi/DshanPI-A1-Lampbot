"""Compare encoder motion during the moving portion of a --follow-check log."""
import argparse
from collections import deque
from bisect import bisect_left
import json
from pathlib import Path
from statistics import mean, median, quantiles


def encoder_speeds(times, positions):
    """Fixed 200 ms windows, including pauses, on the same 49 s of every run."""
    grid = []
    for index in range(246):
        t = 1. + index*.2
        j = bisect_left(times, t)
        if not 0 < j < len(times):
            return {}
        fraction = (t-times[j-1])/(times[j]-times[j-1])
        grid.append(positions[j-1] + fraction*(positions[j]-positions[j-1]))
    speeds = [(b-a)/.2 for a,b in zip(grid,grid[1:])]
    positive = [v for v in speeds if v > 0]
    negative = [-v for v in speeds if v < 0]
    if min(len(positive), len(negative)) < 2:
        return {}
    return dict(encoder_mean_abs=round(mean(map(abs,speeds)),1),
                encoder_positive_p90=round(quantiles(positive,n=10)[8],1),
                encoder_negative_p90=round(quantiles(negative,n=10)[8],1),
                encoder_travel=round(sum(map(abs,speeds))*.2))


def turn_response(samples):
    """Time from a planned change of direction to three encoder counts in it."""
    delays = []
    direction = 0
    previous = pending = None
    incomplete = 0
    for t, pos, velocity in samples:
        if velocity is None or (previous is not None and t-previous >= .055):
            incomplete += pending is not None
            pending = None
            direction = 0
        previous = t
        if velocity is None:
            continue
        if abs(velocity) > 1:
            sign = 1 if velocity > 0 else -1
            if direction and sign != direction:
                incomplete += pending is not None
                pending = (t,pos)
            direction = sign
        if pending is not None and direction*(pos-pending[1]) >= 3:
            delays.append(1000*(t-pending[0]))
            pending = None
    return dict(turns=len(delays), incomplete_turns=incomplete+int(pending is not None),
                median_turn_ms=round(median(delays)) if delays else None)


def measure(path):
    deviations = []
    offsets = []
    times, positions = [], []
    turns = []
    window = deque(maxlen=6)
    pauses = []
    flat = moving = 0.
    previous = start = None
    end = desk = None
    review_s = 0.
    review_start = None
    with path.open() as stream:
        for line in stream:
            row = json.loads(line)
            data = row['data']
            t = row['at']
            stage = row['stage']
            if start is None and stage == 'notice':
                start = t
            if start is not None and t-start <= 51 and stage in ('notice','recheck'):
                times.append(t-start)
                positions.append(data['ticks'][0])
                if 1 < t-start < 50:
                    turning = stage == 'notice' and not data['waiting_person']
                    turns.append((t-start, positions[-1], data['centering']['velocity'] if turning else None))
            if start is not None and end is None:
                if stage == 'recheck' and review_start is None:
                    review_start = t
                if stage != 'recheck' and review_start is not None:
                    review_s += t-review_start
                    review_start = None
                if stage in ('gesture', 'front', 'desk_handoff', 'stopped'):
                    end = t
            if stage == 'desk_verified':
                desk = data.get('torque_on')
            active = False
            if stage == 'notice':
                centering = data['centering']
                if 1 < t-start < 50 and not data['waiting_person']:
                    if centering['raw_error'] is not None:
                        offsets.append(abs(centering['raw_error']))
                    velocity = centering['velocity']
                    active = abs(velocity) >= 24.
            if active:
                position = data['ticks'][0]
            continuous = (active and previous is not None and
                          0 < t-previous[0] < .055 and velocity*previous[2] > 0)
            if continuous:
                dt = t-previous[0]
                moving += dt
                if position == previous[1]:
                    flat += dt
                else:
                    pauses.append(flat)
                    flat = 0.
            else:
                pauses.append(flat)
                flat = 0.
                window.clear()
            previous = (t, position, velocity) if active else None
            if active:
                window.append(previous)
                if len(window) == 6:
                    elapsed = t-window[0][0]
                    if .08 <= elapsed <= .14:
                        measured = (position-window[0][1])/elapsed
                        deviations.append(abs(measured-mean(s[2] for s in window)))
    pauses.append(flat)
    if len(deviations)<2 or len(offsets)<2:
        raise ValueError('No moving tracking interval in '+str(path))
    long_pauses = [seconds for seconds in pauses if seconds >= .100]
    return dict(follow_s=round(end-start,2) if end is not None else None,
                review_s=round(review_s,2), desk_torque=desk,
                moving_s=round(moving,2), pauses_100ms=len(long_pauses),
                longest_pause_ms=round(1000*max(pauses)), speed_error_median=round(median(deviations),1),
                speed_error_p90=round(quantiles(deviations,n=10)[8],1),
                center_median_px=round(median(offsets),1), center_p90_px=round(quantiles(offsets,n=10)[8],1),
                **encoder_speeds(times,positions), **turn_response(turns))


def wrist_motion(path):
    """Encoder pauses while the issued pitch trajectory moves at >=24 ticks/s."""
    window=deque()
    start=prior=None
    flat=active=0.
    pauses=[]
    speeds=[]
    errors=[]
    with path.open() as stream:
        for line in stream:
            row=json.loads(line)
            t=row['at']
            if start is None and row['stage']=='notice':
                start=t
            if start is None or not 2<t-start<50:
                continue
            if row['stage']!='notice' or (window and t-window[-1][0]>=.055):
                window.clear()
            if row['stage']=='notice':
                d=row['data']
                window.append((t,d['ticks'][3],d['goals'][3]))
            while window and t-window[0][0]>.12:
                window.popleft()
            commanded=0.
            if window and t-window[0][0]>.08:
                dt=t-window[0][0]
                _,old,goal=window[0]
                commanded=(d['goals'][3]-goal)/dt
            if abs(commanded)>=24:
                measured=(d['ticks'][3]-old)/dt
                speeds.append(abs(measured))
                errors.append(abs(measured-commanded))
                if prior and prior[2]*commanded>0 and t-prior[0]<.055:
                    active+=t-prior[0]
                    if d['ticks'][3]==prior[1]:
                        flat+=t-prior[0]
                    else:
                        pauses.append(flat)
                        flat=0.
                else:
                    pauses.append(flat)
                    flat=0.
                prior=t,d['ticks'][3],commanded
            else:
                pauses.append(flat)
                flat=0.
                prior=None
    pauses.append(flat)
    return dict(moving_s=round(active,2),pauses_100ms=sum(v>=.100 for v in pauses),
                longest_pause_ms=round(1000*max(pauses)),
                encoder_speed_median=round(median(speeds),1) if speeds else None,
                speed_error_median=round(median(errors),1) if errors else None)


def tracking_ripple(path):
    """Compare shaft and issued motion over identical windows on both axes."""
    axes={'base':0, 'wrist':3}
    errors={axis:[] for axis in axes}
    window=deque()
    origin=last_notice=hold_start=None
    hold_ms=[]
    with path.open() as stream:
        for line in stream:
            row=json.loads(line)
            t=row['at']
            stage=row['stage']
            if origin is not None and stage not in ('notice','recheck'):
                break
            if stage=='recheck' and origin is not None and hold_start is None:
                hold_start=last_notice
            if stage!='notice':
                window.clear()
                continue
            if hold_start is not None:
                hold_ms.append(round(1000*(t-hold_start)))
                hold_start=None
            last_notice=t
            if origin is None:
                origin=t
            if not 2<t-origin<50:
                continue
            if window and t-window[-1][0]>=.055:
                window.clear()
            d=row['data']
            window.append((t,d['ticks'],d['goals']))
            while t-window[0][0]>.12:
                window.popleft()
            old,positions,goals=window[0]
            dt=t-old
            if dt<.08:
                continue
            for name,i in axes.items():
                command=(d['goals'][i]-goals[i])/dt
                if abs(command)>=24:
                    measured=(d['ticks'][i]-positions[i])/dt
                    errors[name].append((measured-command)*(1 if command>0 else -1))
    motion={axis:dict(rms_error=round(mean(e*e for e in values)**.5,1),
                      overspeed_p90=round(quantiles([max(0.,e) for e in values],n=10)[8],1))
            for axis,values in errors.items() if len(values)>=2}
    motion['review_gaps']=dict(count=len(hold_ms),max_ms=max(hold_ms,default=0),
                               total_s=round(sum(hold_ms)/1000,2),incomplete=hold_start is not None)
    return motion


def inclusive_pauses(path):
    """Union of flat encoder intervals under demand and all full-arm review holds."""
    axes={'base':0,'wrist':3}
    spans={axis:[] for axis in axes}
    last_sample={}
    window=deque()
    reviews=[]
    last_notice=held_goals=hold=resumed=None
    for row in iter_follow_rows(path):
        t=row['at']
        d=row['data']
        if row['stage']=='recheck':
            if hold is None:
                resumed=None
                hold=dict(begin=last_notice,events={},next_goal_ms=None)
                last_sample.clear()
                window.clear()
            anomaly=d.get('last_anomaly') or {}
            if 'at' in anomaly:
                hold['events'][anomaly['at']]=anomaly['id']
            continue
        if hold is not None:
            hold['end']=t
            reviews.append(hold)
            for axis in axes:
                spans[axis].append((hold['begin'],t))
            resumed=hold
            hold=None
        if resumed is not None and d['goals']!=held_goals:
            resumed['next_goal_ms']=round(1000*(t-resumed['begin']))
            resumed=None
        held_goals=d['goals']
        last_notice=t
        if window and t-window[-1][0]>=.055:
            window.clear()
            last_sample.clear()
        window.append((t,d['goals']))
        while t-window[0][0]>.12:
            window.popleft()
        dt=t-window[0][0]
        for axis,i in axes.items():
            rate=(d['goals'][i]-window[0][1][i])/dt if dt>=.08 else 0.
            prior=last_sample.get(axis)
            pos=d['ticks'][i]
            if abs(rate)>=24:
                if prior and pos==prior[1] and prior[2]*rate>0:
                    spans[axis].append((prior[0],t))
                last_sample[axis]=(t,pos,rate)
            else:
                last_sample.pop(axis,None)
    def summarize(intervals):
        merged=[]
        for a,b in intervals:
            if merged and a<=merged[-1][1]:
                merged[-1]=(merged[-1][0],max(b,merged[-1][1]))
            else:
                merged.append((a,b))
        counted=[(a,b) for a,b in merged if b-a>=.100]
        overlap=sum(any(a<r['end'] and r['begin']<b for r in reviews) for a,b in counted)
        durations=[b-a for a,b in counted]
        return dict(count=len(durations),max_ms=round(1000*max(durations,default=0)),
                    total_s=round(sum(durations),2),with_review=overlap)
    result={axis:summarize(intervals) for axis,intervals in spans.items()}
    result['reviews']=[dict(axes=list(r['events'].values()),ms=round(1000*(r['end']-r['begin'])),
                            next_goal_ms=r['next_goal_ms'])
                       for r in reviews]
    result['incomplete']=hold is not None
    return result


def iter_follow_rows(path):
    started=False
    with path.open() as stream:
        for line in stream:
            row=json.loads(line)
            stage=row['stage']
            if stage=='notice':
                started=True
            if started:
                if stage not in ('notice','recheck'):
                    break
                yield row


def loaded_plateaus(path):
    """Measured shaft flat-lines while its own internal reference advances."""
    result={}
    for name,k in (('base',0),('wrist',3)):
        previous=start=None
        durations=[]
        jump=[]
        direction=0
        def finish(next_position=None):
            if start is None or previous is None:
                return
            elapsed=previous[0]-start[0]
            if elapsed>=.100 and abs(previous[2]-start[2])>=3:
                durations.append(elapsed)
                if next_position is not None:
                    jump.append(abs(next_position-previous[1]))
        for row in iter_follow_rows(path):
            d=row['data']
            if row['stage']!='notice' or not d.get('feedback'):
                finish()
                previous=start=None
                continue
            point=(row['at'],d['ticks'][k],d['feedback'][k][0])
            if previous is not None:
                dt=point[0]-previous[0]
                if not 0<dt<.055 or point[1]!=previous[1]:
                    finish(point[1] if 0<dt<.055 else None)
                    start=None
                elif point[2]!=previous[2]:
                    sign=1 if point[2]>previous[2] else -1
                    if start is None or sign!=direction:
                        finish()
                        start=previous
                    direction=sign
            previous=point
        finish()
        result[name]=dict(count=len(durations),max_ms=round(1000*max(durations,default=0)),
                          max_release_ticks=max(jump,default=None))
    return result


def short_wrist_turns(path):
    """Score the new excursion, including small reversals after a small stroke."""
    direction=0
    extreme=None
    pending=None
    turns=[]
    for row in iter_follow_rows(path):
        t=row['at']
        q=row['data']['goals'][3]
        p=row['data']['ticks'][3]
        if extreme is None:
            extreme=q
        if direction==0:
            if abs(q-extreme)>=3:
                direction=1 if q>extreme else -1
                extreme=q
            continue
        if pending and pending['response_ms'] is None and direction*(p-pending['shaft'])>=3:
            pending['response_ms']=round(1000*(t-pending['at']))
        if direction*(q-extreme)>0:
            extreme=q
        elif direction*(extreme-q)>=3:
            if pending:
                pending['travel']=abs(extreme-pending['origin'])
                turns.append(pending)
            pending=dict(at=t,shaft=p,origin=extreme,response_ms=None)
            direction=-direction
            extreme=q
    if pending:
        pending['travel']=abs(extreme-pending['origin'])
        turns.append(pending)
    return [(turn['travel'],turn['response_ms']) for turn in turns if 3<=turn['travel']<=24]


def small_target_response(path):
    """Measure shaft travel between opposite near-peaks of the 16-tick target."""
    side=0
    start=None
    cue=False
    sweeps=[]
    for row in iter_follow_rows(path):
        d=row['data']
        signal=d.get('short_pitch_goal')
        if signal is None:
            continue
        cue=cue or bool(d.get('head_cue'))
        new_side=1 if signal>=7.95 else -1 if signal<=-7.95 else 0
        if not new_side or new_side==side:
            continue
        pos=d['ticks'][3]
        if start is not None and not cue:
            sweeps.append(new_side*(pos-start))
        start=pos
        side=new_side
        cue=bool(d.get('head_cue'))
    return sweeps



def short_sweep_planner(path):
    """Time that the nominal pitch path stops during a moving 16-count stimulus."""
    history=deque()
    previous=None
    active=parked=0.
    for row in iter_follow_rows(path):
        t=row['at']
        d=row['data']
        signal=d.get('short_pitch_goal')
        planner=d.get('pitch_motion')
        if row['stage']!='notice' or signal is None or not planner or d.get('head_cue'):
            previous=None
            history.clear()
            continue
        if previous is None or not 0<t-previous<.055:
            history.clear()
        dt=0. if not history else t-previous
        previous=t
        history.append((t,signal))
        while t-history[0][0]>.20:
            history.popleft()
        span=t-history[0][0]
        if span>=.14 and abs(signal-history[0][1])>=2.*span:
            active+=dt
            if abs(planner['path_speed'])<.25:
                parked+=dt
    return dict(target_moving_s=round(active,2),planner_at_rest_s=round(parked,2))


def short_sweep_tracking_error(path):
    """Shape error in encoder counts on the steady 20–49 s part of the 16-count route."""
    first=previous=None
    seconds=total=squared=0.
    for row in iter_follow_rows(path):
        t=row['at']
        if first is None:
            first=t
        if t-first>49.:
            break
        data=row['data']
        target=data.get('short_pitch_goal')
        if t-first<20. or row['stage']!='notice' or target is None or data.get('head_cue'):
            previous=None
            continue
        error=data['ticks'][3]-target
        if previous is not None:
            last,old_error=previous
            dt=t-last
            if 0<dt<.055:
                seconds+=dt
                total+=dt*(old_error+error)/2
                squared+=dt*(old_error**2+old_error*error+error**2)/3
        previous=t,error
    if not seconds:
        return dict(sampled_s=0.,centered_rms_ticks=None)
    variance=squared/seconds-(total/seconds)**2
    return dict(sampled_s=round(seconds,2),centered_rms_ticks=round(max(0.,variance)**.5,2))


def speed_word_steps(path):
    """Rising speed words on consecutive same-direction tracking packets."""
    previous={}
    rises={1:[],4:[]}
    for row in iter_follow_rows(path):
        d=row['data']
        if row['stage']!='notice' or d.get('waiting_person'):
            previous.clear()
            continue
        if d.get('head_cue'):
            previous.pop(4,None)
        for axis,goal,speed in d.get('issued_speed_words') or []:
            if axis not in rises or (axis==4 and d.get('head_cue')):
                continue
            prior=previous.get(axis)
            delta=0 if prior is None else goal-prior[1]
            if prior is not None and 0.<row['at']-prior[0]<=.100 and delta*prior[3]>0:
                rises[axis].append(max(0,speed-prior[2]))
            previous[axis]=(row['at'],goal,speed,delta)
    return {name:dict(samples=len(rises[k]),up_20=sum(x>=20 for x in rises[k]),
                      largest_rise=max(rises[k],default=0))
            for k,name in ((1,'base'),(4,'wrist'))}


def moving_face_pauses(path):
    """Shaft flat-lines while the camera bearing itself is moving on the benchmark."""
    frames=deque()
    previous={}
    starts={}
    durations={'base':[], 'wrist':[]}
    origin=last_time=last_frame_time=None
    def finish(axis):
        start=starts.pop(axis,None)
        if start is not None and last_time-start>=.100:
            durations[axis].append(last_time-start)
    for row in iter_follow_rows(path):
        t=row['at']
        if origin is None:
            origin=t
        d=row['data']
        face=d.get('face_bearing') or {}
        if (row['stage']!='notice' or not 20.<t-origin<49. or d.get('head_cue')
                or d.get('tracking_input')!='generated_moving_face' or not face
                or last_time is not None and t-last_time>=.055):
            for axis in durations:
                finish(axis)
            frames.clear()
            previous.clear()
            last_time=t
            continue
        stamp=face['stamp']
        if not frames or frames[-1]['stamp']!=stamp:
            frames.append(face)
            last_frame_time=t
        while len(frames)>1 and stamp-frames[0]['stamp']>.22:
            frames.popleft()
        dt=stamp-frames[0]['stamp']
        for axis,i,key in (('base',0,'pan_ticks'),('wrist',3,'pitch_ticks')):
            rate=(face[key]-frames[0][key])/dt if dt>.10 and t-last_frame_time<.12 else 0.
            pos=d['ticks'][i]
            prior=previous.get(axis)
            if prior and abs(rate)>=18. and abs(prior[1])>=18. and rate*prior[1]>0. and prior[0]==pos:
                starts.setdefault(axis,last_time)
            else:
                finish(axis)
            previous[axis]=(pos,rate)
        last_time=t
    for axis in durations:
        finish(axis)
    return {axis:dict(count=len(items),max_ms=round(1000*max(items,default=0)),
                      total_s=round(sum(items),2)) for axis,items in durations.items()}


def face_sweep_accuracy(path):
    """Camera-frame angular error and measured excursion on the walking/squatting route."""
    samples={'base':[], 'wrist':[]}
    first=last_stamp=None
    for row in iter_follow_rows(path):
        t=row['at']
        if first is None:
            first=t
        if t-first>49.:
            break
        d=row['data']
        bearing=d.get('face_bearing') or {}
        stamp=bearing.get('stamp')
        if (t-first<20. or d.get('tracking_input')!='generated_moving_face'
                or row['stage']!='notice' or d.get('head_cue') or stamp is None or stamp==last_stamp):
            continue
        last_stamp=stamp
        for j,(axis,key) in enumerate((('base','pan_ticks'),('wrist','pitch_ticks'))):
            samples[axis].append((bearing[key],bearing['measured_ticks'][j]))
    result={}
    for axis,pairs in samples.items():
        if not pairs:
            continue
        targets,actual=zip(*pairs)
        result[axis]=dict(frames=len(pairs),rms_ticks=round(mean((x-y)**2 for x,y in pairs)**.5,2),
                          target_span=max(targets)-min(targets),encoder_span=max(actual)-min(actual),
                          beyond_low=min(targets)-min(actual),beyond_high=max(actual)-max(targets))
    return result


def turn_windows(rows,k,*,hold_through_review):
    """Indices from a three-count reversal until three counts of shaft travel."""
    direction=0
    origin=extreme=None
    pending=None
    windows=[]
    for j,row in enumerate(rows):
        if hold_through_review and row['stage']=='recheck':
            continue
        q=row['data']['goals'][k]
        p=row['data']['ticks'][k]
        if origin is None:
            origin=extreme=q
        if not direction:
            if abs(q-origin)>=12:
                direction=1 if q>origin else -1
                extreme=q
            continue
        if pending is not None and direction*(p-rows[pending]['data']['ticks'][k])>=3:
            windows.append((pending,j,True))
            pending=None
        if direction*(q-extreme)>0:
            extreme=q
        elif direction*(extreme-q)>=3:
            if pending is not None:
                windows.append((pending,j,False))
            pending=j if abs(extreme-origin)>=12 else None
            direction=-direction
            origin,extreme=extreme,q
    if pending is not None:
        windows.append((pending,len(rows)-1,False))
    return windows


def reversal_pauses(path):
    """Encoder plateaus and review holds from a command reversal to shaft response."""
    rows=list(iter_follow_rows(path))
    def measure_axis(k):
        windows=turn_windows(rows,k,hold_through_review=True)
        pauses=[]
        responses=[]
        incomplete=[]
        for begin,end,resolved in windows:
            observed=[]
            start=None
            for j in range(begin+1,end+1):
                left,right=rows[j-1],rows[j]
                dt=right['at']-left['at']
                review=left['stage']=='recheck' or right['stage']=='recheck'
                flat=0<dt<.055 and right['data']['ticks'][k]==left['data']['ticks'][k]
                if review or flat:
                    if start is None:
                        start=left['at']
                elif start is not None:
                    observed.append(left['at']-start)
                    start=None
            if start is not None:
                observed.append(rows[end]['at']-start)
            duration=rows[end]['at']-rows[begin]['at']
            if resolved:
                responses.append(duration)
                pauses.extend(observed)
            else:
                incomplete.append(dict(start_s=round(rows[begin]['at']-rows[0]['at'],2),
                        window_ms=round(1000*duration),pauses_100ms=sum(t>=.100 for t in observed),
                        longest_ms=round(1000*max(observed,default=0.))))
        return dict(turns=len(windows),unresolved=len(windows)-len(responses),
                    pauses_100ms=sum(t>=.100 for t in pauses),
                    longest_ms=round(1000*max(pauses,default=0.),1),
                    unresolved_windows=incomplete,
                    response_max_ms=round(1000*max(responses)) if responses else None)
    return {name:measure_axis(k) for name,k in (('base',0),('wrist',3))}


def wrist_turns(path):
    """Time from a three-count command reversal to three counts of shaft travel."""
    rows=list(iter_follow_rows(path))
    windows=turn_windows(rows,3,hold_through_review=False)
    delays=[round(1000*(rows[end]['at']-rows[start]['at'])) for start,end,done in windows if done]
    return dict(count=len(delays),unresolved=len(windows)-len(delays),
                median_ms=round(median(delays)) if delays else None,max_ms=max(delays,default=None))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logs', nargs='+', type=Path)
    parser.add_argument('--wrist',action='store_true',help='also measure moving pitch-wrist intervals')
    args=parser.parse_args()
    for log in args.logs:
        print(log.name, json.dumps(measure(log)))
        if args.wrist:
            print('wrist',json.dumps(wrist_motion(log)))
            print('speed_word_steps',json.dumps(speed_word_steps(log)))
            accuracy=face_sweep_accuracy(log)
            if accuracy:
                print('face_sweep_accuracy',json.dumps(accuracy))
                print('moving_face_pauses',json.dumps(moving_face_pauses(log)))
            print('ripple',json.dumps(tracking_ripple(log)))
            print('inclusive',json.dumps(inclusive_pauses(log)))
            print('wrist_turns',json.dumps(wrist_turns(log)))
            print('reversal_pauses',json.dumps(reversal_pauses(log)))
            print('loaded_plateaus',json.dumps(loaded_plateaus(log)))
            print('short_wrist_ticks_ms',json.dumps(short_wrist_turns(log)))
            small=small_target_response(log)
            if small:
                print('short_target_encoder_ticks',json.dumps(small))
                print('short_sweep_planner',json.dumps(short_sweep_planner(log)))
                print('short_sweep_tracking_error',json.dumps(short_sweep_tracking_error(log)))
