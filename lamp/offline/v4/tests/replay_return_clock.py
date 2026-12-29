"""Compare scaling on identical historic frames. No bus writes or simulated motion."""
import argparse
import json
from pathlib import Path

from contact_rise4 import return_scale


def compare(rows):
    index = next((i for i, row in enumerate(rows) if row['stage']=='return_entry'), None)
    if index is None:
        raise ValueError('No full return entry')
    previous = [1., 1.]
    worst = [0., 0.]
    count = [0, 0]
    last = None
    frames = 0
    for row in rows[index:]:
        if row['stage'] != 'coordinated':
            continue
        d = row['data']
        q, p = d['raw_goals'], d['ticks']
        gap = [abs(a-b) for a,b in zip(q,p)]
        dt = 0. if last is None else row['at']-last
        last = row['at']
        frames += 1
        if not 0 <= dt < .24:
            raise ValueError('Unexpected feedback interval')
        baseline = max(.30,min(1.,(50-max(gap[1:4]))/15.))
        if q[2]<p[2] and gap[2]>=59 and max(gap[1],gap[3])<=37:
            baseline = 0.
        trial = baseline
        if q[2]<=p[2] and gap[2]<59:
            if max(gap[1],gap[3])<=37:
                baseline = max(.30,min(1.,(50-max(gap[1],gap[3]))/15.))
            trial = return_scale(gap)
        for i, target in enumerate((baseline,trial)):
            scale = min(target,previous[i]+2.5*dt)
            drop = previous[i]-scale
            worst[i] = max(worst[i],drop)
            count[i] += int(drop>.25)
            previous[i] = scale
    if frames < 2:
        raise ValueError('Too few samples')
    return {'frames':frames,'drops_over_025':count,'largest_drop':[round(v,3) for v in worst]}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logs',nargs='+',type=Path)
    for path in parser.parse_args().logs:
        data = [json.loads(line) for line in path.read_bytes().splitlines()]
        print(json.dumps(dict(log=path.name,**compare(data))))
