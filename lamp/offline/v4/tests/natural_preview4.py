"""Offline-only geometry rehearsal. No serial, controller or deployment entry."""
import json
from functools import partial
from types import SimpleNamespace
from contact_preview4 import CONTACT, REST
from rest245 import OBSERVED
from lamp_arm import guard, within
from scene4 import Show, cold_lift_points
from simulate import Arm, simulate
from exit4 import END, identified
from trajectory4 import Curve, diff, rise


def inward_preview(rest=REST):
    # This idealized change of the elbow angle assumes 1:1 following. It is
    # not a measured breakaway or evidence of clearance from the table.
    guard(tuple(rest) in (REST, OBSERVED), 'unrecognized capture')
    p = list(rest)
    path = []
    for elbow in range(CONTACT[2], END-1, -1):
        q = [rest[0], rest[1], elbow, rest[3], rest[4]]
        guard(diff(p,q)==1 and q[2]==p[2]-1 and 3080<=elbow<=3154, 'elbow preview')
        path.append(q)
        p = q
    guard(within(p), 'cannot hand off to working envelope')
    return path


def candidate_points(origin,rest=REST):
    guard(origin == inward_preview(rest)[-1], 'unrecognized preview')
    points = cold_lift_points(origin, True)
    if tuple(rest) == OBSERVED:
        # Unwind the extra wrist pitch by the last fixed-elbow waypoint.
        # Keeping the old five-waypoint blend left the wrist above 2650
        # when the elbow started to move.
        taught = rise()
        for i in range(5):
            points[i][0][3] = taught[i][0][3] + round((origin[3]-2768)*max(0,2-i)/3)
    # Keep pan and roll at the captured values while the head could still
    # touch the table. Blend them back after the shoulder/wrist clearance.
    for i in range(5):
        pose = points[i][0]
        weight = max(0., (i-2)/3.)
        for axis in (0,4):
            pose[axis] = round(origin[axis]+weight*(points[5][0][axis]-origin[axis]))
    return points


class VirtualLift(Show):
    def accepts_extra_start(self, a):
        return type(a) is Arm and a.goal==inward_preview(a.preview_rest)[-1] and within(a.pos)

    def lift(self, t):
        guard(type(self.a) is Arm, 'simulation only')
        self.plan('rise', candidate_points(self.a.goal,self.a.preview_rest), t)


def initial(style, fold, folded, seconds, *, rest=REST):
    guard(not fold and not folded and style=='greet', 'single natural start')
    a = Arm()
    a.preview_rest = rest
    a.goal = inward_preview(rest)[-1]
    a.initial = a.goal[:]
    a.update()
    c = SimpleNamespace(a=a, phase='read', queue=[], reason='')
    return a,c,VirtualLift(c,0.,style,seconds,False)


def preview(rest=REST, observer=None):
    guard(not identified(rest), 'review preview when rest is commissioned')
    steps = inward_preview(rest)
    origin = steps[-1]
    curve = Curve(origin, candidate_points(origin,rest), .84)
    previous = origin
    first_clearance = None
    for n in range(int(curve.duration/.02)+2):
        q = curve.sample(.02*n)
        guard(diff(previous,q)<=3 and within(q), 'preview slew')
        if q[1]>=1200 and q[3]<2650 and first_clearance is None:
            first_clearance = q
        if first_clearance is None:
            guard(all(q[k]==origin[k] for k in (0,2,4)), 'early pan/roll/elbow')
        previous = q
    guard(first_clearance and previous==curve.finish,'preview incomplete')
    def run(person):
        watch = observer() if observer else None
        result = simulate(initial=partial(initial,rest=rest), person=person, observe=watch)
        if watch:
            result['startup'] = watch.result()
        return result
    return dict(offline_only=True, measured_origin=rest, ideal_inward_steps=len(steps),
                first_clearance_target=first_clearance, rise_seconds=round(curve.duration,3),
                absent=run(False), followed=run(True))


if __name__=='__main__':
    print(json.dumps(preview(),indent=2))
