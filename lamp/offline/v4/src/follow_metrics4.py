"""Compare encoder motion during the moving portion of a --follow-check log."""
import argparse
from collections import deque
import json
from pathlib import Path
from statistics import mean, median, quantiles


def measure(path):
    deviations = []
    offsets = []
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
                if start is None:
                    start = t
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
    if not deviations or not offsets:
        raise ValueError('No moving tracking interval in '+str(path))
    long_pauses = [seconds for seconds in pauses if seconds >= .100]
    return dict(follow_s=round(end-start,2) if end is not None else None,
                review_s=round(review_s,2), desk_torque=desk,
                moving_s=round(moving,2), pauses_100ms=len(long_pauses),
                longest_pause_ms=round(1000*max(pauses)), speed_error_median=round(median(deviations),1),
                speed_error_p90=round(quantiles(deviations,n=10)[8],1),
                center_median_px=round(median(offsets),1), center_p90_px=round(quantiles(offsets,n=10)[8],1))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logs', nargs='+', type=Path)
    for log in parser.parse_args().logs:
        print(log.name, json.dumps(measure(log)))
