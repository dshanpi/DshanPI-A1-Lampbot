"""Set the ID of ONE isolated STS3215. No motion or calibration commands."""
import argparse, time, json, os
from servo import bus, read, request, detect, status, names

def change(fd, target, expected):
    ids=detect(fd)
    if ids != [expected]:
        raise RuntimeError(f'Expected one isolated servo ID {expected}, got {ids}')
    src=ids[0]
    states=[status(fd,src) for _ in range(5)]
    before=states[-1]
    print('before',before,flush=True)
    for s in states:
        if s['id']!=src or s['model']!=777 or s['baud']!=0 or s['state'] or s['moving'] or s['torque']:
            raise RuntimeError('Unexpected model, ID, baud, state, motion or torque')
    temp, vmax, vmin=read(fd,src,13,3)
    if any(not (vmin < s['volts']*10 < vmax and s['temp']<temp and s['lock']==1) for s in states):
        raise RuntimeError('Check supply, temperature and EEPROM lock')
    if src!=target:
        request(fd,src,3,[55,0])
        time.sleep(.04)
        try:
            if read(fd,src,55,1)!=bytes([0]):raise RuntimeError('unlock failed')
            request(fd,src,3,[5,target])
            time.sleep(.12)
        finally:
            for i in (target,src):
                if read(fd,i,3,2)==bytes([9,3]):
                    request(fd,i,3,[55,1])
                    time.sleep(.03)
    ids=detect(fd)
    if ids!=[target]:raise RuntimeError(f'Unexpected IDs after operation: {ids}')
    for _ in range(5):
        s=status(fd,target)
        if s['id']!=target or s['model']!=777 or s['baud'] or not s['lock'] or s['torque'] or s['state']:
            raise RuntimeError(s)
    print(names[target],'verified',s)
    with open("recheck.jsonl","a") as f:
        print(json.dumps(dict(timestamp=time.time(),name=names[target],changed=src!=target,before=before,after=s)),file=f)
        f.flush()
        os.fsync(f.fileno())

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--isolated',required=True,choices=names[1:])
    p.add_argument('--expected',type=int,choices=range(1,7),required=True)
    a=p.parse_args()
    with bus() as fd:change(fd,names.index(a.isolated),a.expected)
