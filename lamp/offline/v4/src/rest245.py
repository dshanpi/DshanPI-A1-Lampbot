"""Offline analysis of two unpowered captures. No I/O to the arm or lamp."""
import argparse
import hashlib
import json
from pathlib import Path

# Observation only. No change to exit4.identified or to servo offsets.
OBSERVED = (2012, 1026, 3155, 2867, 2586)


def require(ok, why):
    if not ok:
        raise ValueError(why)


def summarize(lines, phase, size):
    first = last = pose = None
    issues = []
    vmin, vmax = 100., 0.
    count = 0
    for count, row in enumerate(lines, 1):
        require(row['phase'] == phase and row['frame'] == count, 'invalid frame sequence')
        h = row['data']
        if count == 1:
            first = row['mono']
            pose = h['ticks']
        else:
            require(0 < row['mono']-last < .5, 'missing sample')
        last = row['mono']
        require(h['ticks'] == pose and len(pose) == 5
                and all(type(p) is int and 0 <= p < 4096 for p in pose)
                and h['torque_on'] == h['raw_goals'] == h['load'] == [0]*5
                and h['locked'] == [1]*5 and h['actual_caps'] == [1000]*5
                and len(h['feedback']) == len(h['volts']) == len(h['temps']) == 5
                and all(len(r) == 6 and r[0] == p and not r[1] and r[4:] == [0,0]
                        for r,p in zip(h['feedback'],pose)), 'pose, torque or feedback changed')
        raw = bytes.fromhex(h['wrist5_payload'])
        require(len(raw) == 31 and raw[22]/10 == h['volts'][4]
                and raw[23] == h['temps'][4], 'wrist payload mismatch')
        for axis in range(1,6):
            key = str(axis)
            v, t = [h['volts'][axis-1]], [h['temps'][axis-1]]
            if axis in (4,5):
                a,b = h['before'][key], h['after'][key]
                require(all(len(r)==5 and r[3:]==[0,0] for r in (a,b)), 'wrist alarm')
                v,t = [a[0]/10,*v,b[0]/10], [a[1],*t,b[1]]
            vmin, vmax = min(vmin,*v), max(vmax,*v)
            require(0 < min(t) <= max(t) < 38, 'temperature outside cold range')
            low = not (5 <= min(v) <= max(v) <= 5.9)
            jump = max(t)-min(t) >= 3
            if low or jump:
                reread = h['rereads'].get(key, [])
                if axis in (4,5):
                    require(len(reread)==3 and all(len(r)==4 for r in reread), 'incomplete reread')
                ok = bool(reread) and all(5 <= x <= 5.9 and 0 < y < 38 and s == m == 0
                                          for x,y,s,m in reread)
                issues.append(dict(frame=count, axis=axis, seconds=round(last-first,3),
                                   voltage=v, temperature=t, voltage_outlier=low, temp_jump=jump,
                                   reread=reread, reread_in_range=ok))
    require(count == size and last-first >= 60, 'incomplete capture')
    return dict(phase=phase, frames=count, span=round(last-first,3), measured=pose,
                voltage_range=[vmin,vmax], voltage_events=sum(x['voltage_outlier'] for x in issues),
                temperature_events=sum(x['temp_jump'] for x in issues), events=issues)


def derive(bright, dark):
    from exit4 import REBOOT_REST, pose_mismatches
    captures = []
    for path, phase, n in ((bright,'passive245',500), (dark,'dark245',1200)):
        raw = path.read_bytes()
        capture = summarize(map(json.loads,raw.splitlines()), phase, n)
        captures.append(dict(sha256=hashlib.sha256(raw).hexdigest(), **capture))
    pose = captures[0]['measured']
    require(pose == captures[1]['measured'], 'different rest positions')
    require(pose_mismatches(pose)['B'] == [2,4,5], 'different calibration set')
    return dict(commissioned=False, profile='natural-245', base='B',
                measured=pose, reference=[REBOOT_REST[0],pose[1],REBOOT_REST[2],*pose[3:]],
                changed={str(i):pose[i-1] for i in (2,4,5)}, captures=captures)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bright', type=Path)
    parser.add_argument('dark', type=Path)
    args = parser.parse_args()
    print(json.dumps(derive(args.bright,args.dark), indent=2))
