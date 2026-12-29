"""Audit complete unpowered bench captures offline. No hardware dependencies."""
import argparse
import csv
import hashlib
import json
from pathlib import Path


FIELDS = ('source', 'frame', 'axis', 'mono_s', 'pre_V', 'full_V', 'post_V',
          'reread1_V', 'reread2_V', 'reread3_V', 'recovered')
TEMPS = ('source', 'frame', 'axis', 'mono_s', 'pre_C', 'full_C', 'post_C')


def require(condition, message):
    if not condition:
        raise ValueError(message)


def audit(rows):
    events = []
    low = {'4': 0, '5': 0}
    minimum = {'4': 100., '5': 100.}
    temps = []
    jumps = []
    origin = first = previous = phase = None
    count = 0
    finished = False
    for row in rows:
        h, tag = row['data'], row['phase']
        require(not finished and tag in ('dark_power', 'passive_power', 'verified', 'final'),
                'unexpected or interrupted recording')
        if origin is None:
            origin, first, phase = h['ticks'], row['mono'], tag
        require(len(origin) == 5 and h['ticks'] == origin
                and h['torque_on'] == h['raw_goals'] == h['load'] == [0]*5
                and h['locked'] == [1]*5 and h['actual_caps'] == [1000]*5
                and len(h['feedback']) == len(h['temps']) == len(h['volts']) == 5
                and all(len(r) == 6 and r[0] == p and not r[1] and r[4:] == [0, 0]
                        for r, p in zip(h['feedback'], origin)), 'rest state changed')
        require(previous is None or previous < row['mono'], 'out-of-order frame')
        previous = row['mono']
        if tag in ('verified', 'final'):
            require(count == 1200, 'truncated capture')
            finished = tag == 'final'
            continue
        require(tag == phase, 'mixed captures')
        count += 1
        temps.extend(h['temps'])
        raw = bytes.fromhex(h['wrist5_payload'])
        require(len(raw) == 31 and raw[22]/10 == h['volts'][4] and raw[23] == h['temps'][4],
                'wrist 5 payload mismatch')
        expected = set()
        for key in low:
            pre, post = h['before'][key], h['after'][key]
            require(all(len(r) == 5 and 0 < r[1] < 38 and r[3:] == [0, 0]
                        for r in (pre, post)), 'invalid short reply')
            temps.extend([pre[1], post[1]])
            probe = [pre[1], h['temps'][int(key)-1], post[1]]
            if max(probe)-min(probe) >= 3:
                jumps.append((count, int(key), round(row['mono'], 6), *probe))
            triplet = [pre[0]/10, h['volts'][int(key)-1], post[0]/10]
            minimum[key] = min(minimum[key], *triplet)
            if min(triplet) >= 5:
                continue
            expected.add(key)
            low[key] += 1
            reads = h['rereads'].get(key, [])
            require(len(reads) == 3 and all(len(r) == 4 for r in reads), 'missing confirmation')
            ok = all(5 <= v <= 5.9 and 0 < t < 38 and alarm == moving == 0
                     for v, t, alarm, moving in reads)
            events.append((count, int(key), round(row['mono'], 6), *triplet,
                           *(r[0] for r in reads), ok))
        require(set(h['rereads']) == expected, 'unpaired confirmation')
    require(finished, 'no final readback')
    rereads = [v for e in events for v in e[6:9]]
    return dict(phase=phase, frames=count, ticks=origin, seconds=round(previous-first, 3),
                min_V=minimum, below_5V=low, temperature_C=[min(temps), max(temps)],
                low_frames=len({e[0] for e in events}), triplets_recovered=sum(e[-1] for e in events),
                temp_span_ge_3C={k: sum(e[1] == int(k) for e in jumps) for k in low},
                reread_range_V=[min(rereads), max(rereads)] if rereads else None), events, jumps


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('files', type=Path, nargs='+')
    parser.add_argument('--csv', type=Path, help='create a new event table')
    parser.add_argument('--temps', type=Path, help='create a new temperature spread table')
    args = parser.parse_args()
    summaries, table, temperatures = [], [], []
    for path in args.files:
        content = path.read_bytes()
        try:
            summary, events, jumps = audit(map(json.loads, content.splitlines()))
        except (KeyError, IndexError, TypeError, ValueError) as exc:
            parser.error(f'{path.name}: {exc}')
        summaries.append(dict(source=path.name, sha256=hashlib.sha256(content).hexdigest(),
                              **summary))
        table.extend((path.name, *e) for e in events)
        temperatures.extend((path.name, *e) for e in jumps)
    for target, fields, data in [(args.csv, FIELDS, table), (args.temps, TEMPS, temperatures)]:
        if not target:
            continue
        with target.open('x', encoding='utf8', newline='') as out:
            writer = csv.writer(out)
            writer.writerow(fields)
            writer.writerows(data)
    print(json.dumps(summaries, indent=2))


if __name__ == '__main__':
    main()
