"""Fixed-window, read-only qualification on the already energized five-axis lamp."""
import hashlib
import json
import os
import time
from pathlib import Path

from lamp_arm import BASE, guard
from powerwatch4 import read_exact, sample

RECORDS = BASE / 'offline/v4/records'
DURATION = 123.0


def short_group(fd, axis, check, clock, reader):
    rows = []
    for _ in range(3):
        clock.sleep(.025)
        check()
        start = clock.time()
        try:
            data = reader(fd, axis, 62, 5)
        except (OSError, ValueError, RuntimeError) as exc:
            rows.append(dict(start=start, at=clock.time(), error=str(exc)))
            break
        rows.append(dict(start=start, at=clock.time(), payload=data.hex(),
                         values=[data[0]/10, data[1], data[3], data[4]]))
    return rows


def healthy_group(rows):
    if len(rows) != 3:
        return False
    for r in rows:
        if 'values' not in r:
            return False
        v, temp, status, moving = r['values']
        if not (5 <= v <= 5.9 and 0 < temp < 38 and status == moving == 0):
            return False
    return True


def inspect_round(r, goals):
    h = r['full']
    reasons = []
    if (h['goals'] != goals or h['raw_goals'] != goals or
            h['torque_on'] != [1]*5 or h['locked'] != [1]*5 or h['actual_caps'] != [1000]*5):
        reasons.append('changed_hold')
    if any(f[0] != q or f[1] or f[4] or f[5] for f,q in zip(h['feedback'],goals)):
        reasons.append('moving_or_status')
    if min(h['temps']) <= 0 or max(h['temps']) >= 38:
        reasons.append('temperature')
    if min(h['volts'][:3]) < 5 or min(h['volts'][3:]) < 4.5 or max(h['volts']) > 5.9:
        reasons.append('full_voltage')
    if not healthy_group(r['short5']):
        reasons.append('direct_5')
    if h['volts'][3] < 5 and not healthy_group(r.get('short4', [])):
        reasons.append('direct_4')
    return reasons


def analyze(rows, start, goals, duration):
    readings, events, reasons = [], [], set()
    previous, max_gap = None, 0.
    last_low = {}
    for r in rows:
        reasons.update(inspect_round(r, goals))
        h = r['full']
        at = h['at']
        if previous is not None:
            max_gap = max(max_gap, at-previous)
            if not 0 < at-previous <= .8:
                reasons.add('sampling_gap')
        previous = at
        for axis in (4,5):
            v = h['volts'][axis-1]
            if v >= 5:
                continue
            if at-last_low.get(axis, 0) < 2:
                reasons.add('recurring_full_low')
            last_low[axis] = at
            if axis == 5:
                replies = r['short5']
                events.append(dict(axis=5, at=at, raw_volts=v,
                                   replies=[s['values'] for s in replies if 'values' in s],
                                   result='recovered' if healthy_group(replies) else 'not_recovered'))
        readings.append([at,h['volts'][4],h['temps'][4],h['feedback'][4][4],
                         h['ticks'],h['goals'],h['load']])
    if not readings:
        return [],[],['no_data'],0.,0.
    last = readings[-1][0]
    seconds = last-readings[0][0]
    if seconds < duration-.8 or readings[0][0]-start > .8:
        reasons.add('incomplete_window')
    if any(last-t < 30 for t in last_low.values()):
        reasons.add('late_low')
    last_pose = readings[-1][4]
    if any(any(abs(a-b)>1 for a,b in zip(r[4],last_pose)) for r in readings if r[0]>=last-30):
        reasons.add('recent_pose_change')
    return readings,events,sorted(reasons),seconds,max_gap


def dump(path, obj):
    with path.open('x',encoding='utf8') as f:
        json.dump(obj,f,separators=(',',':'),allow_nan=False)


def capture_direct(fd, check, claim, initial_frame, *, directory=None, clock=time,
                   reader=read_exact, snapshot=sample, duration=DURATION):
    directory = Path(directory or RECORDS)
    trial = int(claim['seq'])
    source = int(claim.get('source_seq') or claim['witness_seq'])
    goals = initial_frame['raw_goals'][:]
    guard(claim.get('expected_goals',goals)==goals,'diagnostic held goals changed')
    raw = directory / f'direct-wrist-{trial}.jsonl'
    summary = directory / f'direct-wrist-{trial}.json'
    start, tick = clock.time(), clock.monotonic()
    capture = directory / f'voltage-retest-{int(start)}.json'
    records = []
    with raw.open('x', encoding='utf8', buffering=1) as log:
        def record(row):
            log.write(json.dumps(row,separators=(',',':'),allow_nan=False)+'\n')
        record(dict(kind='start',at=start,pid=os.getpid(),trial=trial,seq=source,goals=goals))
        try:
            while True:
                check()
                h = snapshot(fd,capture_wrist5=True)
                row = dict(kind='round',full=h,short5=short_group(fd,5,check,clock,reader))
                if not healthy_group(row['short5']):
                    row['repeat5'] = short_group(fd,5,check,clock,reader)
                if h['volts'][3] < 5:
                    row['short4'] = short_group(fd,4,check,clock,reader)
                record(row)
                records.append(row)
                if clock.monotonic()-tick >= duration:
                    break
                clock.sleep(.045)
        except Exception as exc:
            record(dict(kind='interrupted',at=clock.time(),reason=str(exc)))
            raise
    readings,events,reasons,seconds,gap = analyze(records,start,goals,duration)
    v = [r[1] for r in readings]
    d = dict(seconds=seconds,seq=source,pid=os.getpid(),start=start,samples=len(records),
             max_gap=gap,volts_range=[min(v),max(v)],last_frame=readings[-1][0],
             alarms=reasons,events=events,readings=readings)
    dump(capture,d)
    proof = dict(passed=not reasons,artifact=raw.name,summary=summary.name,capture=capture.name,
                 samples=len(records),seconds=seconds,reasons=reasons,seq=source,pid=os.getpid(),
                 last_at=readings[-1][0],sha256=hashlib.sha256(raw.read_bytes()).hexdigest())
    dump(summary,proof)
    return proof


def validate_direct(proof, h, now, *, directory=None):
    directory = Path(directory or RECORDS)
    name = proof['artifact']
    guard(Path(name).name==name and name.startswith('direct-wrist-') and name.endswith('.jsonl'),
          'unexpected direct diagnostic file')
    data = (directory/name).read_bytes()
    guard(hashlib.sha256(data).hexdigest()==proof['sha256'],'direct diagnostic file changed')
    head,*rows = (json.loads(line) for line in data.splitlines())
    guard(head['kind']=='start' and all(r['kind']=='round' for r in rows) and
          head['seq']==h['seq']==proof['seq'] and head['pid']==h['pid']==proof['pid'] and
          head['goals']==h['raw_goals']==h['goals'] and proof['passed'] is True,
          'direct diagnostic owner or hold changed')
    readings,_,reasons,seconds,_ = analyze(rows,head['at'],head['goals'],DURATION)
    guard(not reasons and seconds>=120 and len(rows)==proof['samples'] and
          0<=now-readings[-1][0]<=30 and all(abs(p-q)<=1 for p,q in zip(readings[-1][4],h['ticks'])),
          'direct diagnostic no longer qualifies')
    return dict(pid=h['pid'],seq=h['seq'],start=head['at'],last_at=readings[-1][0],
                artifact=proof['capture'],seconds=seconds,samples=len(rows),last_ticks=readings[-1][4])
