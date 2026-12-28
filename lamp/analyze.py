"""Analyse the captured 12-bit encoder data, allowing a wrap through zero."""
import json, statistics, sys
from pathlib import Path
from servo import names
d=Path(__file__).resolve().parent/'calibration'
info=json.loads((d/'progress.json').read_text())
source=d/info['file']
with source.open() as f: samples=[json.loads(l) for l in f if l.endswith('\n')]
c=json.loads((d/info['center']).read_text())
mids=[int(statistics.median(a)) for a in zip(*c)]
print('recording',info['running'],'duration',samples[-1][0],'samples',len(samples),'read errors',info['errors'])
proposed={}
checks=[]
for j in range(5):
    motion=[row[2][j] for row in samples]
    # Ignore isolated, single-sample extremes.
    filtered=[sorted(motion[k-2:k+3])[2] for k in range(2,len(motion)-2)]
    low,high=min(filtered),max(filtered)
    width=high-low
    mid=mids[j]
    # On a crossing of the centred encoder boundary, recenter on measured travel.
    correction=(low+high)//2 if (low < -2047 or high > 2048 or not low<0<high) else 0
    zero=(mid+correction)%4096
    if zero==4095:zero=4094
    offset=zero-2047
    lo=2047+low-correction+(1 if (mid+correction)%4096==4095 else 0)
    hi=lo+width
    end=2047+motion[-1]-correction+(1 if (mid+correction)%4096==4095 else 0)
    stable=max(motion[-25:])-min(motion[-25:])
    print(j+1,'center',mid,'delta',low,high,'deg',round(width*360/4096,1),'drift',stable,'correction',correction,'limits',lo,hi,'end',end,'offset',offset)
    if not (0<=lo<2047<hi<=4095 and width>=120 and lo+10<=end<=hi-10 and stable<30):
        checks.append(j+1)
    proposed[names[j+1]]=dict(id=j+1,drive_mode=0,homing_offset=offset,range_min=lo,range_max=hi)
print('needs review',checks)
if '--save' in sys.argv:
    if info['running'] or checks:raise SystemExit('Capture still active or review required')
    (d/'proposed.json').write_text(json.dumps(proposed,indent=2)+'\n')
