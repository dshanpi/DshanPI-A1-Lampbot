"""Coordinated shoulder/elbow/wrist clearance from a loaded desktop start."""
import time
from collections import deque
from math import ceil

from lamp_arm import Arm, guard, pack, within
from desk_thermal4 import valid_desk_temperatures
from powerwatch4 import IDS
from servo import FoldRiseSpeeds,SceneSpeeds,read,sync_positions,word
from trajectory4 import Curve


def clearance(h):
    q,p=h['raw_goals'],h['ticks']
    guard(h['torque_on']==[1]*5 and within(p) and within(q)
          and h['actual_caps'][0]==240 and h['actual_caps'][4]==300
          and all(v in (300,360,400) for v in h['actual_caps'][1:4]),
          'unexpected loaded support')
    guard(1965<=q[0]<=1985 and 2580<=q[4]<=2600 and
          1300<=q[1]<1484 and 2910<=q[2]<=3012 and 2610<q[3]<=2870 and
          abs(q[0]-p[0])<=5 and abs(q[4]-p[4])<=5 and
          all(abs(q[k]-p[k])<=45 for k in (1,2,3)), 'outside desktop departure corridor')
    # Let the shoulder and wrist lead while the elbow is carrying the head.
    # All three stay on a common clock. The second knot joins the taught rise.
    end=[q[0],1484, min(q[2],2954),2610,q[4]]
    mid=[q[0],max(q[1],1372), q[2]-round(.22*(q[2]-end[2])),min(q[3],2760),q[4]]
    return Curve(q,[(mid,34),(end,38)])


def raised_arc(h):
    from trajectory4 import GAZE
    p,q=h['ticks'],h['raw_goals']
    guard(h['torque_on']==[1]*5 and h['actual_caps']==[240,300,360,300,300]
          and within(p) and within(q) and abs(q[1]-1484)<=2 and abs(q[2]-2955)<=3
          and abs(q[3]-2610)<=3 and abs(p[1]-q[1])<=6 and 0<=p[2]-q[2]<=36
          and abs(p[3]-q[3])<=16 and abs(p[0]-q[0])<=6 and abs(p[4]-q[4])<=6,
          'raised desktop entry')
    # Tuck the wrist and shift the shoulder over the base before requesting
    # the steeper part of the elbow stroke. Yaw and roll stay fixed.
    end=[q[0],*GAZE[1:4],q[4]]
    mid=[q[0],1520,q[2]-12,2480,q[4]]
    return Curve(q,[(mid,37),(end,38)])


def to_look(h):
    from trajectory4 import from_raised_wrist
    p,q=h['ticks'],h['raw_goals']
    guard(h['torque_on']==[1]*5 and h['actual_caps']==[240,300,400,300,300]
          and within(p) and within(q) and max(abs(a-b) for a,b in
          zip(q,[1975,1522,2945,2465,2590]))<=3 and max(abs(a-b) for a,b in
          zip(p,[1973,1525,2978,2479,2589]))<=5,'raised arc hold changed')
    return Curve(q,[([q[0],1540,2928,2360,q[4]],32)]+from_raised_wrist())


def central_arc(h):
    from trajectory4 import HIGH
    p,q=h['ticks'],h['raw_goals']
    guard(h['torque_on']==[1]*5 and h['actual_caps']==[240,300,440,300,300]
          and within(p) and within(q) and max(abs(a-b) for a,b in
          zip(q,[2041,1580,2805,2338,2619]))<=3 and max(abs(a-b) for a,b in
          zip(p,[2039,1586,2830,2341,2621]))<=6,'loaded elbow handoff')
    # Start retracting the shoulder before extending the elbow, instead of
    # leaving the shoulder parked throughout the highest-leverage segment.
    return Curve(q,[([2048,1560,2784,2370,2613],33),([2052,1540,2690,2408,2608],38),
                    ([2084,1530,2510,2492,2597],42),([2154,1500,2280,2600,2592],44),(HIGH,40)])


def support_transfer(h):
    from trajectory4 import HIGH
    q,p=h['raw_goals'],h['ticks']
    guard(h['torque_on']==[1]*5 and within(p) and within(q) and
          h['actual_caps']==[240,300,480,300,300] and
          max(abs(a-b) for a,b in zip(q,[2048,1558,2793,2375,2612]))<=3 and
          max(abs(a-b) for a,b in zip(p,[2043,1584,2820,2378,2615]))<=6,'support transfer entry')
    # Leave enough travel on the first segment for the shoulder to take up
    # its measured dead travel before asking the elbow for a longer stroke.
    return Curve(q,[([2049,1524,2788,2394,2611],30),([2052,1505,2690,2408,2608],35),
                    ([2084,1500,2510,2492,2597],38),([2154,1500,2280,2600,2592],40),(HIGH,38)])


def supported_pickup(h):
    from trajectory4 import HIGH
    p,q=h['ticks'],h['raw_goals']
    guard(h['torque_on']==[1]*5 and h['actual_caps']==[240,300,480,300,300] and
          within(q) and within(p) and max(abs(a-b) for a,b in
          zip(q,[2050,1517,2772,2399,2610]))<=3 and max(abs(a-b) for a,b in
          zip(p,[2047,1548,2805,2402,2615]))<=6 and h['load'][2]<300,'support pickup entry')
    return Curve(q,[([2052,1500,2720,2425,2608],33),([2084,1495,2510,2492,2597],38),
                    ([2154,1495,2280,2600,2592],40),(HIGH,38)])


def shoulder_led_lift(h):
    from trajectory4 import HIGH
    p,q=h['ticks'],h['raw_goals']
    guard(h['torque_on']==[1]*5 and h['actual_caps'][2]==480 and within(p) and within(q)
          and max(abs(a-b) for a,b in zip(p,[2059,1525,2709,2448,2609]))<=6
          and max(abs(a-b) for a,b in zip(q,[2062,1498,2676,2446,2605]))<=3
          and h['load'][2]<300,'preload at shoulder-led entry')
    # Rotate the whole forearm with the shoulder before extending the elbow.
    # Avoid the former elbow-heavy line through the nearly horizontal forearm.
    return Curve(q,[([2065,1440,2671,2470,2605],32),([2078,1380,2600,2510,2602],32),
                    ([2105,1395,2420,2560,2596],38),([2154,1445,2280,2600,2592],40),(HIGH,38)])


def pitch_rebalance(h):
    p,q=h['ticks'],h['raw_goals']
    guard(within(p) and within(q) and h['torque_on']==[1]*5 and
          h['actual_caps']==[240,360,480,300,300] and max(abs(a-b) for a,b in
          zip(q,[2068,1426,2676,2480,2604]))<=3 and max(abs(a-b) for a,b in
          zip(p,[2063,1451,2709,2483,2609]))<=6,'side-view balance entry')
    # Keep the elbow command constant while changing the orientation of its
    # distal mass. This lets encoder and effort show whether the load fell.
    return Curve(q,[([q[0],1300,q[2],2640,q[4]],33)])


def balanced_lift(h):
    from trajectory4 import HIGH
    q,p=h['raw_goals'],h['ticks']
    guard(within(p) and within(q) and h['torque_on']==[1]*5
          and h['actual_caps']==[240,360,480,300,300] and
          max(abs(a-b) for a,b in zip(q,[2068,1300,2676,2640,2604]))<=3 and
          max(abs(a-b) for a,b in zip(p,[2064,1322,2709,2642,2609]))<=6,
          'balanced support handoff')
    return Curve(q,[([2078,1288,2600,2652,2602],34),([2105,1360,2430,2640,2599],38),
                    ([2165,1430,2250,2642,2594],40),(HIGH,38)])


def unload_excess(fd,cancelled,record):
    from powerwatch4 import sample
    for _ in range(5):
        cancelled()
        h=sample(fd,capture_wrist5=True)
        record('relief_review',h)
        guard(valid_desk_temperatures(h.get('temps')), 'temperature outside demo range')
        if min(h['volts'])>=4.9:
            break
        time.sleep(.03)
    p,q=h['ticks'],h['raw_goals']
    if (h['torque_on']!=[1]*5 or not within(p) or not within(q) or
        h['locked']!=[1]*5 or any(r[4] for r in h['feedback']) or
        min(h['volts'])<4.9 or not 34<p[2]-q[2]<=61):
        return False
    # Retain the existing supporting bias. Remove only the extra startup demand.
    relief=p[2]-33
    cancelled()
    sync_positions(fd,{3:relief},{3:24})
    time.sleep(.05)
    fresh=sample(fd)
    record('relieved_hold',fresh)
    guard(fresh['torque_on']==[1]*5 and fresh['raw_goals'][2]==relief,'hold relief readback')
    return True


def latest_descending_elbow(fd,position):
    # Other axes were sampled after ID 3. Use the newer measured position
    # only when it agrees with the observed downhill movement.
    raw=read(fd,3,56,2)
    if raw:
        fresh=word(raw)
        if 0<=position-fresh<=4:
            return fresh
    return position


class DeskReturnSpeeds(SceneSpeeds):
    """Only for the monitored diagonal from the taught look pose to the desk."""
    ceilings={2:88,3:74,4:146}


def rolling_packet(curve, clock, scale, previous, feedback, elbow_offset=0.,fold_rise=False,desk_stroke=False):
    """Keep a short reference ahead of the drive, at the joint's actual path speed."""
    lead=min(curve.duration,clock+.085*scale)
    predicted,velocity=curve.evaluate(lead)
    changes={}
    speeds={}
    if fold_rise:
        speeds=FoldRiseSpeeds()
    elif desk_stroke:
        speeds=DeskReturnSpeeds()
    for k,(value,v,old,r) in enumerate(zip(predicted,velocity,previous,feedback)):
        if k==2 and abs(v)>1e-6:
            fade=min(1.,abs(v)*scale/10.)
            correction=elbow_offset*fade
            # Stay on the local stroke. A balancing waypoint can legitimately
            # pass the final angle before the wrist returns to the taught pose.
            ahead=curve.evaluate(min(curve.duration,lead+.30))[0][k]
            if fold_rise and v>0 and old>predicted[k]+2:
                # The load guard may have held the last packet above the
                # planned turning point. Close that lag as the path unwinds.
                # Otherwise the elbow holds until the whole curve has ended.
                value=max(predicted[k],old-2)
            elif v>0:
                value=max(old,min(max(old,value,ahead),value+correction))
            else:
                value=min(old,max(min(old,value,ahead),value+correction))
        delta=round(value)-old
        if (k==2 and delta==1 and v*scale>=12 and
                lead<curve.duration and abs(curve.finish[k]-old)>3):
            # Stream two-count spans at cruise. The drive interpolates them
            # at the path speed instead of restarting on each integer count.
            continue
        step=4 if fold_rise and k==2 and v*scale<-145 else 3
        target=old+max(-step,min(step,delta))
        if old==target:
            continue
        # Catch up only a lagging internal reference. Loaded encoder offsets
        # belong to the existing mechanical feedback checks, not the speed word.
        direction=1 if target>old else -1
        deficit=max(0,(old-r[0])*direction-abs(v)*scale*.085)
        changes[k+1]=target
        ceiling=speeds.ceilings.get(k+1,74) if isinstance(speeds,SceneSpeeds) else 74
        speeds[k+1]=min(ceiling,max(6,ceil(abs(v)*scale+deficit/.12)))
    return changes,speeds


def return_scale(gap):
    # The elbow carries a static load on this diagonal. Let the wrist and
    # shoulder brake progressively through normal wrist interpolation lag.
    # Preserve full braking for abnormal shoulder, wrist or elbow error.
    if gap[1]>37 or gap[3]>41 or gap[2]>52:
        return max(.30,min(1.,(50-max(gap[1:4]))/15.))
    error=max(gap[1],gap[3],gap[2]-18)
    return max(.30,min(1.,(50-error)/15.))


def return_elbow_goal(old, target, position, last_step, drive, current):
    """Meter catch-up after the loaded elbow starts moving again."""
    # A breakaway can free several counts of the 52-count allowance in
    # one tick. Do not immediately refill all of it, or bank unused steps.
    loaded = position-old >= 47 or drive > 404 or current > 64
    step = 1 if loaded or last_step >= 2 else 2
    return min(old, max(target, old-step, position-52))


def coordinated(fd,h,capture,cancelled,record,curve,full=False,breakaway=False,transfer=False,pickup=False,
                pickup_gap=55,rolling=False,loaded_clock=False,desk_stroke=False):
    arm=Arm.__new__(Arm)
    arm.fd,arm.ids=fd,IDS
    q=curve.start[:]
    caps=h['actual_caps'][:]
    if breakaway:
        # The prior loaded trace reached the 44% cap. Take up the additional
        # headroom at the relieved goal, before putting the elbow under load.
        guard(caps[2]==440 and h['load'][2]<280 and (h['feedback'][2][3]&0x7fff)<48,
              'elbow has not unloaded')
        cancelled()
        Arm.put(arm,3,48,pack(480))
        record('drive_limit',dict(axis=3,prior=440,limit=480,drive=h['load'][2],
                                  current=h['feedback'][2][3]&0x7fff))
        caps[2]=480
    samples=deque()
    last=time.monotonic()
    clock=0.
    scale=1.
    stable=0
    last_gain=last
    high_since=None
    no_progress=None
    best=h['ticks'][2]
    shoulder_origin=h['ticks'][1]
    elbow_bias=h['ticks'][2]-q[2]
    elbow_speed=0.
    last_elbow=h['ticks'][2]
    last_return_step=0
    while True:
        t=time.monotonic()
        dt=t-last
        last=t
        h=capture('coordinated')
        p=h['ticks']
        if rolling:
            elbow_speed=(elbow_speed+(p[2]-last_elbow-elbow_speed*dt)/(.055+dt)
                         if .008<=dt<=.065 else 0.)
            last_elbow=p[2]
        guard(h['torque_on']==[1]*5 and h['actual_caps']==caps and h['raw_goals']==q,'unexpected hold')
        guard(all(abs(p[k]-q[k])<=(18 if full else 7) for k in (0,4)), 'pan or roll tracking error')
        guard(dt<.24, 'control feedback gap')
        samples.append((t,p[:],q[:]))
        while len(samples)>1 and t-samples[1][0]>=.64:
            samples.popleft()
        age=t-samples[0][0]
        gap=[abs(a-b) for a,b in zip(q,p)]
        guard(max(gap)<=(60 if full else 50),'excess group tracking error')
        if full:
            if h['load'][2]>404 or (h['feedback'][2][3]&0x7fff)>64:
                if high_since is None:high_since=t
                guard(t-high_since<.65,'elbow high-drive window elapsed')
            else:high_since=None
            if p[2]<best-1:
                best=p[2]
                no_progress=None
            if curve.finish[2]<curve.start[2] and gap[2]>=47 and q[2]<p[2]:
                if no_progress is None:no_progress=t
                guard(t-no_progress<.65,'elbow failed to break away')
            else:no_progress=None
        for k in (1,2,3):
            previous=samples[0][1][k]
            progress=(p[k]-previous)*(1 if q[k]>=p[k] else -1)
            if age<.64 or gap[k]<24:
                continue
            drive=h['load'][k]
            current=h['feedback'][k][3]&0x7fff
            ceiling=480 if full and k==2 else 400
            if drive>=caps[k]-20 and caps[k]<ceiling and current<(64 if full and k==2 else 48) and t-last_gain>=.64:
                limit=min(ceiling,caps[k]+(40 if caps[k]>=400 else 60))
                cancelled()
                Arm.put(arm,k+1,48,pack(limit))
                record('drive_limit',dict(axis=k+1,prior=caps[k],limit=limit,drive=drive,current=current))
                caps[k]=limit
                last_gain=t
                samples.clear()
                samples.append((t,p[:],q[:]))
                break
            commanded=abs(q[k]-samples[0][2][k])
            threshold=41 if full and k==1 and q[k]<p[k] else 35
            if not (full and k==2) and gap[k]>=threshold and progress<=1 and commanded>=3:
                # Remove only the extra demand accumulated while stalled.
                # Never cross the actual position, disturb another axis or release torque.
                relief=samples[0][2][k]
                if min(q[k],p[k])<=relief<=max(q[k],p[k]) and relief!=q[k]:
                    cancelled()
                    sync_positions(fd,{k+1:relief},{k+1:20})
                raise RuntimeError(f'joint {k+1} no measured advance at gap {gap[k]}, drive {drive}, current {current}')
        if transfer and q[2]<curve.start[2]-6:
            guard(shoulder_origin-p[1]>=12,'shoulder did not take up support')
        speed=max(.30,min(1.,(50-max(gap[1:4]))/15.))
        if pickup and q[2]<p[2] and 40<=gap[2] and max(gap[1],gap[3])<=37:
            # The old slow clock spent the startup window creeping toward
            # the required command. Reach the bounded reference at the
            # original curve speed; freeze the group there until it moves.
            speed=1. if gap[2]<pickup_gap else 0.
        if desk_stroke and q[2]<=p[2] and gap[2]<pickup_gap:
            speed=return_scale(gap)
        if loaded_clock:
            # A held elbow carries a static encoder offset; crossing that offset
            # should not abruptly brake and restart the other joints.
            support_error=max(gap[1],gap[3],max(0,gap[2]-18))
            speed=max(.32,min(1.,(50-support_error)/15.))
            scale+=max(-1.8*dt,min(1.8*dt,speed-scale))
        else:
            scale=min(speed,scale+2.5*dt) if rolling else speed
        clock+=min(dt,.065)*scale
        if rolling and scale>0:
            pose,velocity=curve.evaluate(clock)
            residual=p[2]-pose[2]
            if abs(velocity[2])*scale<10 or dt>.065:
                elbow_bias=residual
            else:
                elbow_bias+=dt/(dt+.27)*(residual-elbow_bias)
            # Remove the slowly changing gravity offset. A brief encoder
            # advance then softens the drive's spring-like position response.
            offset=max(-4.,min(4.,.85*(residual-elbow_bias)))
            if velocity[2]<0:
                offset=max(-3.,min(3.,.08*(velocity[2]*scale-elbow_speed)))
            if desk_stroke:
                # Keep advancing the return reference through a brief breakaway.
                # Retarding it after each burst makes the next static interval longer.
                offset=0.
            if loaded_clock and velocity[2]<0:
                # Near breakaway the shaft can advance in a burst. Removing
                # that velocity spike from the reference avoids a command
                # pause immediately after the joint starts to move.
                blend=max(0.,min(1.,(3020-pose[2])/50.,(pose[2]-2740)/50.))
                offset*=1.-blend
            changes,speeds=rolling_packet(curve,clock,scale,q,h['feedback'],offset,
                                          fold_rise=loaded_clock,desk_stroke=desk_stroke)
            if (loaded_clock or desk_stroke or pickup) and 3 in changes and changes[3]<q[2]:
                # Maintain supporting bias without winding up at a stationary
                # encoder. Shoulder and wrist can still reach the next support.
                shaft=p[2]
                gap_limit=55 if loaded_clock else 52
                if loaded_clock and changes[3]<shaft-gap_limit and elbow_speed<-45. and h['load'][2]<400:
                    shaft=latest_descending_elbow(fd,shaft)
                if desk_stroke:
                    changes[3]=return_elbow_goal(q[2],changes[3],shaft,last_return_step,
                                                 h['load'][2],h['feedback'][2][3]&0x7fff)
                else:
                    changes[3]=min(q[2],max(changes[3],shaft-gap_limit))
                if changes[3]==q[2]:
                    del changes[3],speeds[3]
            if desk_stroke:
                last_return_step=q[2]-changes.get(3,q[2])
            if changes:
                cancelled()
                sync_positions(fd,changes,speeds)
                for axis,value in changes.items():q[axis-1]=value
        elif not rolling and (target:=curve.sample(clock))!=q:
            guard(max(abs(a-b) for a,b in zip(target,q))<=3,'excess packet travel')
            cancelled()
            axes=IDS if full else (2,3,4)
            sync_positions(fd,{j:target[j-1] for j in axes},{1:60,2:54,3:48,4:60,5:32})
            q=target
        if clock>=curve.duration:
            from trajectory4 import READ, DESK, HIGH, LOOK, diff
            if curve.finish==READ:measured=diff(p,DESK)<=22 and not any(r[1] for r in h['feedback'])
            elif curve.finish==HIGH:measured=diff(p,LOOK)<=28
            else:measured=max(gap)<=36
            stable=stable+1 if measured and h['raw_goals']==curve.finish and not any(r[5] for r in h['feedback']) else 0
            if stable>=8:
                record('clearance_arrived',h)
                return
            guard(clock<=curve.duration+2,'clearance did not settle')
        time.sleep(max(.001,t+(.020 if rolling else .036)-time.monotonic()))
