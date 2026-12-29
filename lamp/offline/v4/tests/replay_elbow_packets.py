"""Replay the elbow packet limit on recorded targets. Fixed feedback, no device I/O."""
import argparse
import json
from pathlib import Path

from contact_rise4 import return_elbow_goal


def samples(path):
    trace = []
    started = False
    with path.open('rb') as stream:
        for line in stream:
            if not any(s in line[:110] for s in (b'return_entry', b'return_elbow_acceleration', b'coordinated')):
                continue
            row = json.loads(line)
            if row['stage'] in ('return_entry', 'return_elbow_acceleration'):
                trace = []
                started = True
            elif started and row['stage']=='coordinated':
                d = row['data']
                trace.append((row['at'], d['ticks'][2], d['raw_goals'][2], d['load'][2],
                              d['feedback'][2][3] & 0x7fff))
    if len(trace)<2 or trace[0][2]!=2160:
        raise ValueError(f'No loaded diagonal in {path.name}')
    return trace


def compare(trace):
    previous = trace[0][2]
    last_step = 0
    old_max = new_max = difference = consecutive = changed = 0
    before = after = 0
    delayed = None
    longest = 0.
    for prior, current in zip(trace,trace[1:]):
        _, shaft, old, drive, amps = prior
        now, _, target, _, _ = current
        if not 0 < now-prior[0] < .24 or not 0 <= old-target <= 3:
            raise ValueError('Non-monotonic command, oversized packet or gap')
        goal = return_elbow_goal(previous, target, shaft, last_step, drive, amps)
        step = previous-goal
        if not target <= goal <= previous or shaft-goal > max(52,shaft-previous):
            raise ValueError('Added travel or exceeded pickup bound')
        before += int(old-target >= 3)
        after += int(step >= 3)
        consecutive += int(step >= 2 and last_step >= 2)
        old_max, new_max = max(old_max,old-target), max(new_max,step)
        difference = max(difference,goal-target)
        if goal != target:
            changed += 1
            if delayed is None:
                delayed = now
        if delayed is not None:
            longest = max(longest,now-delayed)
            if goal == target:
                delayed = None
        previous, last_step = goal, step
    return dict(frames=len(trace), max_step=[old_max,new_max], three_tick_packets=[before,after],
                consecutive_double=consecutive, max_difference=difference, changed=changed,
                longest_difference_ms=round(longest*1000), end_difference=previous-trace[-1][2])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logs', nargs='+', type=Path)
    for path in parser.parse_args().logs:
        print(json.dumps(dict(log=path.name, **compare(samples(path)))))
