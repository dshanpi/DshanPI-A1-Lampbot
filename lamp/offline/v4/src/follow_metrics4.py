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


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logs', nargs='+', type=Path)
    for log in parser.parse_args().logs:
        print(log.name, json.dumps(measure(log)))
