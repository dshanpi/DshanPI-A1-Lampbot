"""Replay pitch preload from recorded camera bearings and motor feedback. No hardware I/O."""
import argparse
import importlib.util
import json
import math
from pathlib import Path
from statistics import median
from types import SimpleNamespace

from contact_show4 import FromLook
from follow_metrics4 import iter_follow_rows


def replay(path, reference):
    rows = list(iter_follow_rows(path))
    origin = rows[0]['at']
    camera_stamp = None
    rate = accel = peak = 0.
    # Stored bearings are rounded to encoder ticks. The comparison uses the
    # same fixed feedback for both controllers and cannot predict new shaft travel.
    # Derive the neutral wrist angle from uncued commands on this run.
    window = [r['data'] for r in rows if 20 < r['at'] - origin < 49 and r['stage'] == 'notice'
              and not r['data'].get('head_cue') and r['data'].get('face_pitch')]
    if not window:
        raise ValueError(f'{path}: no uncued walking/squatting window')
    neutral = round(median(d['goals'][3] - d['face_pitch']['offset_ticks']
                           - d['face_pitch']['lead_ticks'] for d in window))
    clocks = [r['at'] - r['data']['face_bearing']['stamp'] for r in rows
              if (r['data'].get('face_bearing') or {}).get('stamp')]
    epoch = min(clocks)
    old = previous = None
    paths = [SimpleNamespace(), SimpleNamespace()]
    counts = [[0, 0], [0, 0]]
    progress = [[0, 0], [0, 0]]
    spans = [[], []]
    errors = []
    for row in rows:
        t = row['at']
        d = row['data']
        bearing = d.get('face_bearing') or {}
        stamp = bearing.get('stamp')
        if stamp is not None and stamp != camera_stamp:
            observed = bearing['pitch_ticks']
            dt = stamp - camera_stamp if camera_stamp is not None else 0.
            if 0. < dt < .24:
                pole = math.exp(-dt/.14)
                predicted = filtered + rate*dt
                residual = observed - predicted
                filtered = predicted + (1.-pole*pole)*residual
                prior_rate = rate
                rate = max(-70., min(70., rate+(1.-pole)**2*residual/dt))
                slope = max(-125., min(125., (rate-prior_rate)/dt))
                accel += dt/(.20+dt)*(slope-accel)
                peak = max(abs(rate), peak*math.exp(-dt/1.4))
            else:
                filtered, rate, accel, peak = observed, 0., 0., 0.
            camera_stamp = stamp
        if (not 20. < t-origin < 49. or row['stage']!='notice' or d.get('head_cue') or
                d.get('waiting_person') or stamp is None or not d.get('pitch_motion')):
            old = previous = None
            continue
        speed = d['pitch_motion']['path_speed']
        offset = d['face_pitch']['offset_ticks']
        if old is None or not 0. < t-old[0] < .055:
            for obj in paths:
                obj.pitch_lead=d['face_pitch']['lead_ticks']
                obj.pitch_lead_rate=d['pitch_motion']['lead_speed']
            old=(t,speed)
            previous=None
            continue
        dt=t-old[0]
        acceleration=(speed-old[1])/dt
        age=max(0.,t-epoch-stamp)
        demand=rate+2.8*(filtered+rate*min(.22,age+.14)-neutral-offset)
        q=[]
        for j,(obj,algorithm) in enumerate(zip(paths,(reference,FromLook))):
            obj.a=SimpleNamespace(pos=d['ticks'],feedback=d['feedback'])
            obj.face_solution,obj.filtered_pitch=bearing,filtered
            obj.face_speed,obj.face_acceleration,obj.face_offset=speed,acceleration,offset
            obj.subject_pitch_rate,obj.subject_pitch_accel,obj.pitch_rate_peak=rate,accel,peak
            obj.pitch_shaft_rate=d['pitch_motion']['shaft_speed']
            obj.cue_path,obj.waiting_person=None,False
            algorithm.update_pitch_lead(obj,dt,age,demand)
            q.append(round(neutral+offset+obj.pitch_lead))
            spans[j].append(q[-1])
        sign = 1 if speed>0 else -1
        eligible=(abs(speed)>=8 and speed*rate>0 and speed*acceleration>=0)
        if previous and previous[1]==sign and eligible:
            for j in range(2):
                delta=sign*(q[j]-previous[0][j])
                counts[j][sign>0]+=delta<0
                progress[j][sign>0]+=max(0,-delta)
        errors.append(abs(paths[0].pitch_lead-d['face_pitch']['lead_ticks']))
        old,previous=(t,speed),(q,sign)
    return dict(run=path.stem, samples=len(errors), neutral=neutral,
                median_baseline_lead_error=round(median(errors),2),
                p90_baseline_lead_error=round(sorted(errors)[int(.9*len(errors))],2),
                backsteps_negative_positive=counts, backward_ticks=progress,
                goal_span=[max(v)-min(v) for v in spans])


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--reference',type=Path,required=True)
    parser.add_argument('logs',type=Path,nargs='+')
    args=parser.parse_args()
    spec=importlib.util.spec_from_file_location('reference_show',args.reference)
    ref=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(ref)
    for log in args.logs:
        print(json.dumps(replay(log,ref.FromLook)))
