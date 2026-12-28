"""Compare measured pan cruise rates in a --pan-smooth-check JSONL log."""
import argparse
from bisect import bisect_left
import json
import math
import statistics


def score(samples, rate):
    times=[t for t,_ in samples]
    speeds=[]
    for i,(start,a) in enumerate(samples):
        end=start+.100
        j=bisect_left(times,end,i+1)
        if j==len(samples):
            break
        window=samples[i:j+1]
        if (any(abs(r['velocity']-rate)>.01 for _,r in window) or
                any(t1-t0>.060 for (t0,_),(t1,_) in zip(window,window[1:]))):
            continue
        t0,b=samples[j-1]
        t1,c=samples[j]
        position=b['actual']+(c['actual']-b['actual'])*(end-t0)/(t1-t0)
        speeds.append((position-a['actual'])*10.)
    if not speeds:
        raise ValueError(f'No steady samples at {rate} ticks/s')
    return (len(speeds),statistics.mean(speeds),
            math.sqrt(statistics.mean((v-rate)**2 for v in speeds)),
            100*statistics.mean(abs(v)<2.5 for v in speeds))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log')
    rows=[]
    with open(parser.parse_args().log, encoding='utf8') as source:
        rows=[json.loads(line) for line in source]
    print('stage   rate   windows   mean(ticks/s)   RMS error(ticks/s)   near-still(%)')
    for n in (1,2):
        for mode in ('ref','new'):
            stage=f'pan_{mode}_{n}'
            samples=[(r['at'],r['data']) for r in rows if r['stage']==stage+'_sample']
            slow=sum(abs(r['velocity']-12)<.01 for _,r in samples)>=8
            rates=(12,-12,24,-24,-48,48) if slow else (24,-24,-48,48)
            for rate in rates:
                cnt,mean,rms,still=score(samples,rate)
                print(f'{stage:10} {rate:4} {cnt:7} {mean:15.1f} {rms:19.1f} {still:15.1f}')
