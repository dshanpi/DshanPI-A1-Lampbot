"""Offline examination of pitch-wrist telemetry. Never authorizes motion."""
import argparse
from collections import Counter
import json
from pathlib import Path


def frame(scan):
    """Extract ID 4 only from a complete, ordered five-axis sensor scan."""
    if not scan or not scan.get('complete'):
        return None
    replies = scan.get('replies') or []
    if [r.get('axis') for r in replies] != [1, 2, 3, 4, 5]:
        return None
    raw = replies[3].get('raw') or []
    if len(raw) != 31:
        return None
    return (scan['at'], raw[23], raw[22] / 10, raw[25])


def confirmation(event):
    """Classify recorded evidence only. Missing replies are never agreement."""
    full = (event.get('full_confirmation') or {}).get('payload') or []
    short = event.get('samples') or []
    if len(full) != 31:
        return 'missing_full'
    if full[25] or event.get('state'):
        return 'alarm'
    if full[22] < 50:
        return 'low_again_full'
    if len(short) != 3 or any(len(row) != 5 for row in short):
        return 'missing_short'
    if any(row[3] for row in short):
        return 'alarm'
    if any(row[1] < 5 for row in short):
        return 'low_again_short'
    if (full[0] != 1 or full[22] > 59 or not 0 < full[23] < 38 or
            any(row[1] > 5.9 or not 0 < row[2] < 38 for row in short)):
        return 'other_abnormal'
    return 'higher_on_rereads'


def audit(rows):
    seen = set()
    checks = Counter()
    prior = trigger = previous = peak = None
    counts = Counter()
    for row in rows:
        d = row['data']
        stage = row['stage']
        event = d.get('last_anomaly') or {}
        # Reports repeat the last event on subsequent control ticks.
        stamp = event.get('at')
        if (event.get('id') == 4 and stamp is not None and stamp not in seen
                and 0 < event.get('volts', 0) < 4.9):
            seen.add(stamp)
            checks[confirmation(event)] += 1
        if stage == 'tracking_interrupted':
            prior, trigger = frame(d.get('prior_scan')), frame(d.get('tick_scan'))
        if len(d.get('temps') or []) != 5 or len(d.get('volts') or []) != 5:
            previous = peak = None
            continue
        now = (row['at'], d['temps'][3], d['volts'][3])
        counts['frames'] += 1
        if previous and peak and 0 < now[0]-peak[0] <= .075 and 0 < peak[0]-previous[0] <= .075:
            counts['triples'] += 1
            if abs(now[1]-previous[1]) <= 1 and peak[1] >= max(now[1], previous[1])+4:
                counts['short_temperature_peaks'] += 1
        previous, peak = peak, now
        if stage == 'final_readback' and trigger and prior:
            counts['paired_stop'] += 1
            if (0 < trigger[0]-prior[0] <= .075 and 0 < now[0]-trigger[0] <= .075
                    and trigger[1] >= 40 and abs(now[1]-prior[1]) <= 1
                    and trigger[1]-max(now[1], prior[1]) >= 4
                    and not prior[3] and not trigger[3]):
                counts['isolated_high_stop'] += 1
            prior = trigger = None
    return counts, checks


def aggregate(paths):
    summary, reviews = Counter(), Counter()
    exceptions = {}
    for path in sorted(set(paths)):
        with path.open('rb') as f:
            counts, checks = audit(json.loads(line) for line in f)
        summary.update(counts)
        summary['logs'] += 1
        reviews.update(checks)
        if counts['isolated_high_stop'] or checks['low_again_full'] or checks['low_again_short']:
            exceptions[path.name] = dict(isolated_high_stop=counts['isolated_high_stop'], checks=checks)
    return dict(totals=summary, low_voltage_reviews=reviews, exceptions=exceptions)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logs', type=Path, nargs='+')
    print(json.dumps(aggregate(parser.parse_args().logs), indent=2))
