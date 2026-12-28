"""Score encoder motion from --pan-smooth-check or --reverse-crawl-check."""
import argparse
from bisect import bisect_left
import json
import math
import statistics


def cruise_speeds(samples, rate, interval=.100):
    times=[t for t,_ in samples]
    speeds=[]
    for i,(start,a) in enumerate(samples):
        end=start+interval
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
        speeds.append((position-a['actual'])/interval)
    if not speeds:
        raise ValueError(f'No steady samples at {rate} ticks/s')
    return speeds


def score(samples,rate):
    speeds=cruise_speeds(samples,rate)
    return (len(speeds),statistics.mean(speeds),
            math.sqrt(statistics.mean((v-rate)**2 for v in speeds)),
            100*statistics.mean(abs(v)<2.5 for v in speeds))


def reverse_report(rows):
    groups={}
    for row in rows:
        stage=row['stage']
        if stage.startswith('reverse_') and stage.endswith('_sample'):
            groups.setdefault(stage[:-7],[]).append((row['at'],row['data']))
    results={'ref':[],'new':[]}
    print('pass  windows  mean_rate  speed_SD  RMS_error  near_still_pct  longest_flat_s  SD_60ms  backtrack_ticks')
    for stage,samples in groups.items():
        speeds=cruise_speeds(samples,-12)
        longest=0.
        start=previous=None
        last_pos=None
        reverse_ticks=0
        for t,r in samples:
            continuous=start is not None and previous is not None and t-previous<=.060
            if continuous and abs(r['velocity']+12)<=.01:
                reverse_ticks+=max(0,r['actual']-last_pos)
            if abs(r['velocity']+12)>.01:
                start=None
            elif start is None or previous is None or t-previous>.060 or r['actual']!=last_pos:
                start=t
            else:
                longest=max(longest,t-start)
            last_pos=r['actual']
            previous=t
        mean=statistics.mean(speeds)
        sd=statistics.pstdev(speeds)
        values=(mean,sd,math.hypot(mean+12,sd),100*statistics.mean(abs(v)<2.5 for v in speeds),
                longest,statistics.pstdev(cruise_speeds(samples,-12,.060)),reverse_ticks)
        results[stage.split('_')[-1]].append(values)
        print(stage,len(speeds),*(f'{x:.3f}' for x in values))
    if not all(len(results[key])==4 for key in results):
        raise ValueError('Expected four complete passes per controller')
    for key,passes in results.items():
        print('mean_'+key,'-',*(f'{statistics.mean(col):.3f}' for col in zip(*passes)))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log')
    rows=[]
    with open(parser.parse_args().log, encoding='utf8') as source:
        rows=[json.loads(line) for line in source]
    if any(r['stage'].startswith('reverse_') for r in rows):
        if rows[-1]['stage']!='final_readback' or not any(r['stage']=='desk_verified' for r in rows):
            raise SystemExit('Incomplete reverse comparison')
        reverse_report(rows)
        raise SystemExit(0)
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
