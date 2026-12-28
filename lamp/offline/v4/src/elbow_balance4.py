"""Test whether reducing elbow preload changes the supported configuration."""
import time
from collections import deque

from lamp_arm import guard
from servo import sync_positions
from support_rebalance4 import read_frame
from trajectory4 import ramp


START = [2037,1739,2183,3146,2588]
END = 2195


def run(fd, check, publish, frame, source):
    guard(source.get('elbow_balance') and frame['goals'] == frame['raw_goals'] == START,
          'elbow balance requires the confirmed 2183 support')
    q = START[:]
    f = read_frame(fd, check, publish, q, independent_axes=(2,3,4,5))
    start, effort = f['ticks'][:], f['load'][:]
    start_temp = f['temps'][2]
    start_current = f['raw_current_234'][:]
    guard(max(abs(a-b) for a,b in zip(start,frame['ticks'])) <= 2 and
          1756 <= start[1] <= 1761 and 2225 <= start[2] <= 2229 and 3141 <= start[3] <= 3151 and
          0 <= effort[1] <= 200 and 300 <= effort[2] < 400 and effort[3] <= 115,
          'changed starting pose or drive effort for elbow balance')
    observed = start[:]
    confirmed = q[:]
    intended = q[:]
    hot = 0
    began = previous = time.monotonic()
    elapsed = 0.
    moves = 0

    def emit(phase, reason=''):
        f['elbow_balance'] = dict(origin=START[:], start_ticks=start, initial_load=effort,
            initial_current=start_current, displacement=f['ticks'][2]-start[2],
            elbow_unloaded=effort[2]-f['load'][2], sustained_seconds=round(time.monotonic()-began,3),
            expected_elbow_goal=intended[2], confirmed_goals=confirmed[:], moves=moves)
        publish(f, phase, reason)

    def inspect():
        nonlocal observed,hot
        p = f['ticks']
        guard(all(abs(p[k]-start[k]) <= limit for k,limit in ((0,2),(1,3),(3,4),(4,2))) and
              start[2]-2 <= p[2] <= min(2236,start[2]+10) and abs(p[2]-observed[2]) <= 4 and
              (f['feedback'][2][1]&32767) <= 60 and p[2]-q[2] >= 30,
              'elbow balance support moved or followed faster than its command')
        guard(all(f['load'][k] <= effort[k]+max_rise for k,max_rise in enumerate((16,16,16,24,16))) and
              (f['raw_current_234'][1]&32767) <= (start_current[1]&32767)+18,
              'elbow balance drive effort increased')
        hot = hot+1 if f['temps'][2] > start_temp+1 else 0
        guard(hot < 3, 'elbow temperature rose during unloaded support')
        observed = p[:]

    try:
        inspect()
        emit('elbow_balance_start')
        while q[2] < END:
            check()
            now = time.monotonic()
            guard(now-began < 25., 'elbow balance timing')
            # A delayed sensor review does not cause a jump in the curve.
            elapsed += min(.08,max(0.,now-previous))
            previous = now
            waypoint = START[2] + round((END-START[2])*ramp(min(1.,elapsed/3.)))
            feedback = f['feedback'][2]
            ready = feedback[0] == q[2] and not feedback[1] and not feedback[5]
            if waypoint > q[2] and ready:
                target = min(waypoint,q[2]+1)
                guard(f['ticks'][2]-target >= 30, 'elbow would lose its supporting margin')
                intended = q[:]
                intended[2] = target
                check()
                sync_positions(fd, {3: target}, {3: 16})
                q = intended[:]
                moves += 1
            time.sleep(.035)
            f = read_frame(fd, check, publish, q, require_quiet=False)
            inspect()
            if f['feedback'][2][0] == q[2]:
                confirmed = q[:]
            emit('elbow_balance')
        check()
        endpoint_at = time.monotonic()
        last_stable = endpoint_at
        window = deque()
        while True:
            f = read_frame(fd, check, publish, q, independent_axes=(2,3,4), require_quiet=False)
            inspect()
            now = time.monotonic()
            held_seconds = now-endpoint_at
            guard(now-last_stable < 12. and held_seconds < 87., 'new elbow support did not settle')
            quiet = all(r[0] == g and not r[1] and not r[5] for r,g in zip(f['feedback'],q))
            short = f['independent_support']
            quiet = quiet and all(not r[3] for axis in (2,3,4) for r in short[axis][-1])
            if not quiet or window and now-window[-1][0] > 1.:
                window.clear()
            if quiet:
                confirmed = q[:]
                window.append((now, f['ticks'][2], f['load'][2]))
                while len(window)>1 and window[1][0] <= now-3.:
                    window.popleft()
            f['elbow_balance_held_seconds'] = round(held_seconds,3)
            emit('elbow_balance_settle')
            if len(window) >= 6 and now-window[0][0] >= 3.:
                # Only actual, sustained encoder change qualifies for the
                # next stage; a reduced PWM or updated target alone cannot.
                positions = [r[1] for r in window]
                stable = max(positions)-min(positions) <= 1
                if stable:
                    last_stable = now
                gain = min(positions)-start[2]
                unloaded = effort[2]-max(r[2] for r in window)
                qualified = gain >= 4 and unloaded >= 32
                if stable and (qualified or held_seconds >= 75.):
                    f['elbow_balance_shifted'] = qualified
                    f['elbow_balance_start_ticks'] = start[:]
                    f['elbow_balance_start_load'] = effort[:]
                    f['elbow_balance_settled_seconds'] = round(now-window[0][0],3)
                    f['elbow_balance_stable_gain'] = gain
                    f['elbow_balance_unloaded'] = unloaded
                    emit('elbow_balance_complete')
                    check()
                    return f, qualified
            time.sleep(.12)
    except Exception as exc:
        emit('elbow_balance_held', str(exc))
        raise
