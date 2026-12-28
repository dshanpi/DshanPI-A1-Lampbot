"""One observed shoulder stroke on the recorded, energized 2195 elbow support."""
import time
from collections import deque

from lamp_arm import guard
from servo import sync_positions
from support_rebalance4 import read_frame
from trajectory4 import ramp


SUPPORT = [2037, 1739, 2195, 3146, 2588]


def run(fd, check, publish, frame, source):
    guard(source.get('watch_shoulder') is True and frame['raw_goals'] == frame['goals'] == SUPPORT,
          '侧视试验没有当前肘部承重目标')
    q = SUPPORT[:]
    f = read_frame(fd, check, publish, q, independent_axes=(2,3,4,5), active=True)
    start = f['ticks'][:]
    effort = f['load'][:]
    guard(max(abs(a-b) for a,b in zip(start,frame['ticks'])) <= 2 and
          1757 <= start[1] <= 1761 and 2225 <= start[2] <= 2229 and
          3142 <= start[3] <= 3150 and 120 <= effort[1] <= 200 and
          216 <= effort[2] <= 300 and effort[3] < 100, '当前肩、肘、腕承重姿势发生变化')
    history = [q[:]]
    confirmed = q[:]
    minimum = start[1]
    peak = effort[1]
    stable = deque(maxlen=3)
    began = previous = time.monotonic()
    elapsed = 0.
    stopped_at = None
    loaded_since = None
    loaded_position = start[1]
    reason = '肩部未实际向内跟随'

    def emit(phase):
        f['watch_shoulder'] = dict(start_ticks=start[:],minimum_shoulder=minimum,
                inward_ticks=start[1]-f['ticks'][1],peak_duty=peak,packet=q[1],
                reference=f['feedback'][1][0],echoed_goals=confirmed[:],
                current_raw=f['feedback'][1][3],elapsed=round(time.monotonic()-began,3))
        publish(f,phase)

    def scan(phase, *, stationary=False):
        nonlocal f, confirmed, minimum, peak
        f = read_frame(fd,check,publish,q,independent_axes=(2,3,4) if stationary else (),
                       active=True,require_quiet=stationary)
        minimum=min(minimum,f['ticks'][1])
        peak=max(peak,f['load'][1])
        if f['feedback'][1][0] == q[1]:
            confirmed=q[:]
        emit(phase)

    def change(target):
        guard(abs(target-q[1])==1 and 1709<=target<=SUPPORT[1], '肩指令变化超出本次观察行程')
        check()
        sync_positions(fd,{2:target},{2:24})
        q[1]=target

    def consistent_support():
        # A small shift in the other axes can result from a real shoulder
        # stroke. A new goal, alarm or untrustworthy supply is checked by
        # read_frame and never authorizes an automatic rollback.
        return (all(abs(f['ticks'][i]-start[i]) <= limit for i,limit in ((0,3),(2,6),(3,6),(4,3)))
                and f['load'][2]<=effort[2]+40 and f['load'][3]<=effort[3]+48)

    def finish(min_travel):
        if not min_travel<=start[1]-f['ticks'][1]<=24 or f['load'][1]>=265:
            return None
        # Confirm the attained angle on one packet, without pulling further.
        initial=f['ticks'][1]
        quiet_rounds=0
        deadline=time.monotonic()+1.6
        while time.monotonic()<deadline:
            time.sleep(.055)
            scan('watch_shoulder_settle')
            if (not consistent_support() or f['load'][1]>=265 or (f['feedback'][1][3]&32767)>32
                or not min_travel<=start[1]-f['ticks'][1]<=24 or abs(f['ticks'][1]-initial)>2):
                return None
            quiet=(confirmed==q and not f['feedback'][1][1] and not f['feedback'][1][5])
            quiet_rounds=quiet_rounds+1 if quiet else 0
            if quiet_rounds>=3:
                scan('watch_shoulder_confirmed',stationary=True)
                if (min_travel<=start[1]-f['ticks'][1]<=24 and abs(f['ticks'][1]-initial)<=2
                    and f['load'][1]<265 and (f['feedback'][1][3]&32767)<=32 and consistent_support()):
                    return dict(ok=True,frame=f,reason='2号编码器已确认内收',packets=history,restored=False)
                return None
        return None

    emit('watch_shoulder_start')
    while time.monotonic()-began < 18.:
        check()
        now=time.monotonic()
        elapsed+=min(.085,now-previous)
        previous=now
        p=f['ticks'][1]
        duty=f['load'][1]
        stable.append(start[1]-p)
        if not consistent_support() or p>start[1]+2 or p<start[1]-24 or (f['feedback'][1][1]&32767)>180:
            reason='肩部方向、行程或邻轴承重实位超出本次观察范围'
            break
        if duty>284 or (f['feedback'][1][3]&32767)>32 or p-q[1]>34:
            reason='肩部实际驱动或电流超过原支撑试验的起动范围'
            break
        if p-q[1]>31 or duty>260:
            # Real taught starts passed 272 duty at 34 counts of error.
            # The separate case reaching 304 at 38 counts is outside this
            # trial. No repeated pulses are permitted at a stationary shaft.
            if loaded_since is None or loaded_position-p>=3:
                loaded_since=now
                loaded_position=p
            if now-loaded_since>=.60:
                if len(stable)==3 and min(stable)>=8 and confirmed==q:
                    done=finish(8)
                    if done:return done
                reason=f'2号在起动负载下未持续内收，目标{q[1]}、实位{p}、驱动{duty}'
                break
        elif loaded_since is not None and loaded_position-p>=3:
            loaded_since=None
        if len(stable)==3 and min(stable)>=16 and confirmed==q:
            done=finish(16)
            if done:return done
            reason='2号短时内收后未在支点持续跟上'
            break
        # Advance only one confirmed count per packet. In the brief starting
        # window, use measured drive and current rather than extrapolating
        # from the previous count's PWM.
        course=SUPPORT[1]-round(30*ramp(min(1.,elapsed/5.)))
        next_q=max(course,q[1]-1,p-34)
        if len(stable)<3 or min(stable)<3:
            next_q=max(next_q,start[1]-34)
        if next_q<q[1] and confirmed==q and duty<=280:
            change(next_q)
            stopped_at=None
        elif course<q[1] or course==1709:
            if stopped_at is None: stopped_at=now
            if now-stopped_at>=2.5:
                if len(stable)==3 and min(stable)>=8 and confirmed==q:
                    done=finish(8)
                    if done:return done
                reason=f'2号目标{q[1]}、内部参考{f["feedback"][1][0]}，编码器从{start[1]}到{p}，未完成内收'
                break
        time.sleep(.038)
        scan('watch_shoulder_inward')
        if confirmed==q and history[-1]!=q:
            history.append(q[:])

    # With healthy telemetry undo just the added shoulder error. Loss of
    # feedback, a stop request or a mismatched reference leaves torque on.
    guard(confirmed==q and history[-1]==q, '肩部最后位置包未确认，保持扭矩')
    for original in reversed(history[:-1]):
        target=original[1]
        guard(abs(f['ticks'][1]-target)<=max(34,abs(f['ticks'][1]-q[1])) and
              (abs(f['ticks'][1]-target)<=abs(f['ticks'][1]-q[1]) or
               f['load'][1]+8<=260) and consistent_support(), '原支点撤回时承重状态变化，保持已确认的目标')
        change(target)
        deadline=time.monotonic()+.8
        while True:
            time.sleep(.055)
            scan('watch_shoulder_retrace')
            if confirmed==q: break
            guard(time.monotonic()<deadline,'肩部撤回目标未获得内部参考确认')
    deadline=time.monotonic()+2.
    while f['feedback'][1][1] or f['feedback'][1][5]:
        guard(time.monotonic()<deadline,'肩部撤回后未停稳')
        time.sleep(.055)
        scan('watch_shoulder_retrace')
    scan('watch_shoulder_restored',stationary=True)
    guard(confirmed==SUPPORT and consistent_support(), '肩部撤回后的承重包未确认')
    return dict(ok=False,frame=f,reason=reason,packets=history,restored=True)
