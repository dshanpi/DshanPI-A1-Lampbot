"""Offline replay of the initial contact proposal. No hardware transport."""
from lamp_arm import guard, pack, plan
from natural4 import REST, matches
from powerwatch4 import IDS
from servo import names

ELBOW_TOP = plan['elbow_flex']['range_max']
CONTACT = (REST[0], REST[1], ELBOW_TOP, REST[3], REST[4])
ORDER = (1, 2, 4, 5, 3)
LOW = (25,)*5


def verify_pairs(h):
    for i in ('4','5'):
        for side in ('before','after'):
            r = h[side][i]
            guard(len(r)==5 and 50 <= r[0] <= 59 and 0 < r[1] < 38
                  and abs(r[1]-h['temps'][int(i)-1]) <= 1 and r[3:]==[0,0],
                  ('independent wrist sample', i, side, r))


def check_static(h, axes, limits, goals=CONTACT, *, gap=2, max_load=30):
    guard(h['locked'] == [1]*5 and tuple(h['actual_caps']) == tuple(limits)
          and h['torque_on'] == [int(i in axes) for i in IDS]
          and len(h['feedback']) == len(h['ticks']) == len(h['volts']) == len(h['temps']) == 5
          and 0 < min(h['temps']) <= max(h['temps']) < 38
          and 5.0 <= min(h['volts']) <= max(h['volts']) <= 5.9, 'support status')
    for k, i in enumerate(IDS):
        p, r = h['ticks'][k], h['feedback'][k]
        guard(not r[4] and not r[5] and not r[1] and h['load'][k] <= max_load,
              ('support not quiet', i))
        if i in axes:
            guard(h['raw_goals'][k] == goals[k] == r[0] and abs(goals[k]-p) <= gap
                  and (i != 3 or p <= REST[2]), ('support tracking', i))
        else:
            guard(p == REST[k] == r[0] and h['raw_goals'][k] == h['load'][k] == 0,
                  ('unpowered drift', i))


class Takeup:
    """Validate a synthetic transition and emit proposed packets into a test sink."""
    ids = IDS

    def __init__(self, clock, snapshot, propose):
        self.clock, self.sample, self.propose = clock, snapshot, propose
        self.limits = [1000]*5
        self.axes = []
        self.last = None

    def capture(self, quiet=True):
        h = self.sample()
        t = self.clock.monotonic()
        verify_pairs(h)
        guard(self.last is None or 0 <= t-self.last < .25, 'sampling gap')
        self.last = t
        if quiet:
            check_static(h, self.axes, self.limits)
        else:
            guard(matches(h), 'unrecognized natural rest or cold feedback')
        return h

    def run(self):
        guard(ELBOW_TOP == 3154 and REST[2] == ELBOW_TOP+1, 'different elbow')
        start = self.clock.monotonic()
        for count in range(1, 1251):
            self.capture(quiet=False)
            if count >= 500 and self.last-start >= 60:
                break
            self.clock.sleep(.12)
        else:
            raise RuntimeError('review timeout')
        for i in ORDER:
            self.capture()
            self.propose(i, 48, pack(LOW[i-1]))
            self.limits[i-1] = LOW[i-1]
            self.capture()
            q = CONTACT[i-1]
            spec = plan[names[i]]
            guard(spec['range_min'] <= q <= spec['range_max'] and
                  REST[i-1]-q == int(i == 3), 'outward or unsupported target')
            self.propose(i, 41, bytes([2])+pack(q)+pack(0)+pack(16))
            self.axes.append(i)
            self.clock.sleep(.10)
            self.capture()
        for _ in range(24):
            self.clock.sleep(.04)
            h = self.capture()
        return h
