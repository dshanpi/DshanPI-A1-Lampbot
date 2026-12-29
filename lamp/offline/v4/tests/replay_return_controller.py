"""Replay a fixed series of shaft samples through the loaded return controller.

Traffic goes to a local packet sink. Only the command echo is simulated.
The historical mechanism does not respond to the new targets in this test.
"""
import argparse
import json
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import contact_rise4 as controller
from contact_show4 import look_return_curve, return_support
from servo import position_packet
from trajectory4 import HIGH, READ


def extract(path):
    rows = []
    active = False
    with path.open('rb') as stream:
        for line in stream:
            if not any(k in line[:100] for k in (b'return_entry',b'return_elbow_acceleration',b'coordinated')):
                continue
            row = json.loads(line)
            if row['stage'] in ('return_entry','return_elbow_acceleration'):
                active = True
                rows = []
            elif active and row['stage']=='coordinated':
                rows.append(row)
    if not rows or rows[0]['data']['raw_goals'] != HIGH:
        raise ValueError('expected full return from LOOK')
    return rows


def replay(rows, metered):
    first = rows[0]['data']
    fraction = .64 if first['ticks'][2]-HIGH[2]>=20 else .66
    curve = look_return_curve(HIGH,return_support(HIGH,fraction,shoulder_lead=True))
    q = HIGH[:]
    commands = []
    start = rows[0]['at']
    when = 0.
    def advance(_):
        nonlocal when
        if len(commands) < len(rows):
            when = rows[len(commands)]['at']-start
        else:
            raise EOFError('end of recorded feedback')
    def capture(stage):
        if stage!='coordinated':
            raise AssertionError(stage)
        commands.append(q[:])
        return dict(rows[len(commands)-1]['data'],raw_goals=q[:])
    def sink(fd,changes,speeds):
        if fd is not None or not set(changes).issubset({1,2,3,4,5}):
            raise AssertionError('unexpected bus or joint')
        position_packet(changes,speeds)
        for axis,val in changes.items():
            q[axis-1] = val
        commands[-1] = q[:]
    clock = SimpleNamespace(monotonic=lambda:when,sleep=advance)
    previous = lambda old,target,pos,*args:min(old,max(target,pos-52))
    limit = controller.return_elbow_goal if metered else previous
    status = 'settled'
    with patch.object(controller,'time',clock), patch.object(controller,'sync_positions',sink), \
         patch.object(controller,'return_elbow_goal',limit), \
         patch.object(controller.Arm,'put',side_effect=AssertionError('unexpected register write')), \
         patch.object(controller,'read',side_effect=AssertionError('unexpected serial read')):
        try:
            controller.coordinated(None,first,capture,lambda:None,lambda *args:None,curve,
                                   full=True,pickup=True,pickup_gap=59,rolling=True,desk_stroke=True)
        except (EOFError,RuntimeError) as exc:
            status = str(exc)
    deltas = [a[2]-b[2] for a,b in zip([HIGH]+commands,commands)]
    return dict(result=status,frames=len(commands),end_goal=q==READ,
                max_jump=max(deltas),reverse=sum(d<0 for d in deltas),
                double_pairs=sum(a>=2 and b>=2 for a,b in zip(deltas,deltas[1:]))), commands


def compare(path):
    rows = extract(path)
    old,a = replay(rows,False)
    new,b = replay(rows,True)
    return dict(log=path.name,baseline=old,candidate=new,
                other_axis_changes=sum(any(x[i]!=y[i] for i in (0,1,3,4)) for x,y in zip(a,b)),
                max_goal_difference=max(abs(x[2]-y[2]) for x,y in zip(a,b)))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logs',nargs='+',type=Path)
    for path in parser.parse_args().logs:
        print(json.dumps(compare(path)))
