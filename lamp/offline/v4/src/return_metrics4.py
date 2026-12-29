"""Read desk-contact traces offline. Do not count a recovery as a full return."""
import argparse
from hashlib import sha256
from itertools import groupby
import json
from pathlib import Path

from desk_status4 import desk_pose


def holds(samples):
    """First-to-last time at an unchanged elbow encoder, in milliseconds."""
    durations = []
    for _, group in groupby(samples, key=lambda r: r['data']['ticks'][2]):
        group = list(group)
        durations.append((group[-1]['at'] - group[0]['at']) * 1000)
    return dict(max_ms=round(max(durations, default=0)),
                total_200ms=round(sum(v for v in durations if v >= 200)))


def longest_hold(samples):
    """Compare the encoder and the drive's own reference at a plateau."""
    spans = (list(group) for _, group in groupby(samples, key=lambda r: r['data']['ticks'][2]))
    span = max(spans, key=lambda s: s[-1]['at'] - s[0]['at'], default=None)
    if not span:
        return None
    endpoints = [span[0]['data'], span[-1]['data']]
    return dict(tick=endpoints[0]['ticks'][2], samples=len(span),
                duration_ms=round(1000*(span[-1]['at']-span[0]['at'])),
                reference=[s['feedback'][2][0] for s in endpoints],
                goal=[s['raw_goals'][2] for s in endpoints],
                load=[s['load'][2] for s in endpoints])


def measure(rows):
    stopped = next((r for r in rows if r['stage'] in ('tracking_interrupted','stopped')), None)
    verified = (not stopped and [r['stage'] for r in rows[-2:]] == ['desk_verified','final_readback']
                and all(desk_pose(r['data']) for r in rows[-2:]))
    recovery = any(r['stage'] == 'return_resume' for r in rows)
    start = next((i for i,r in enumerate(rows) if r['stage'] == 'return_entry'), None)
    info = dict(result='stopped' if stopped else 'desk_verified' if verified else 'unverified',
                reason=stopped['data'].get('reason') if stopped else None, return_only=recovery,
                completed_return=False)
    if recovery:
        # A return from a held scan can first pan back to LOOK. Report the
        # subsequent loaded diagonal separately, never as a passed demo.
        start = next((i for i,r in enumerate(rows) if r['stage']=='return_elbow_acceleration'),None)
        if start is None:
            # A direct mid-stroke recovery has a series of stationary
            # checks instead of the LOOK acceleration change.
            start = next((i for i,r in enumerate(rows) if r['stage']=='return_resume_check'),None)
    if start is None:
        return info
    samples = [r for r in rows[start:] if r['stage'] == 'coordinated']
    if not samples:
        return info
    data = [r['data'] for r in samples]
    first = data[0]['ticks'][2]
    start_time = samples[0]['at']
    middle = [r for r in samples if 2694 <= r['data']['ticks'][3] <= 3146]
    # Use fixed mechanical positions for the moving section even if a run
    # is truncated. Do not reframe the window around the point of failure.
    moving = [r for r in middle if 2054 <= r['data']['ticks'][2] <= 2160]
    torque = all(d['torque_on'] == [1]*5 for d in data)
    info.update(completed_return=bool(not recovery and verified and torque and data[0]['raw_goals']==[2217,1485,2160,2655,2592]
                                     and desk_pose(data[-1])),
                duration_s=round(samples[-1]['at'] - start_time,3), start_temp=data[0]['temps'][2],
                first_3_ms=next((round((r['at']-start_time)*1000) for r in samples
                                 if first-r['data']['ticks'][2] >= 3), None),
                middle=holds(middle), travel=holds(moving), longest_travel_hold=longest_hold(moving), torque_on=torque,
                max_sample_gap_ms=round(max(((r['at']-s['at'])*1000
                                             for s,r in zip(samples,samples[1:])), default=0)),
                peak_gap=max(abs(d['ticks'][2]-d['raw_goals'][2]) for d in data),
                peak_current_raw=max(d['feedback'][2][3] & 0x7fff for d in data),
                peak_load=max(d['load'][2] for d in data), min_elbow_v=min(d['volts'][2] for d in data))
    return info


def report(path):
    raw = path.read_bytes()
    return dict(log=path.name, sha256=sha256(raw).hexdigest(),
                **measure([json.loads(line) for line in raw.splitlines()]))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logs', nargs='+', type=Path)
    for log in parser.parse_args().logs:
        print(json.dumps(report(log),ensure_ascii=False))
