"""Remove the last unproductive deflection along recorded, loaded positions."""
import time

from cold_resume4 import single_wrist4_low
from lamp_arm import guard, within
from powerwatch4 import independent, sample
from scene4 import valid_joint_temperatures
from servo import sync_positions


def read_frame(fd, check, publish, q, *, independent_axes=(), active=False, require_quiet=True,base_anchor=None,relieving_elbow=False):
    """Return a fresh full scan. A disputed wrist supply holds the same goal through requalification."""
    axes = tuple(dict.fromkeys(independent_axes))
    guard(set(axes) <= {2, 3, 4, 5}, 'invalid support review axes')
    reviews = {}
    recovered = False
    wrist4_short_reviewed = False
    clean = 0
    thermal = None
    base_review=None
    base_quiet=0
    elbow_limit = 47 if active else 50
    deadline = time.monotonic() + 5.
    h = {}
    try:
        while True:
            check()
            h = sample(fd, capture_wrist5=True)
            check()
            h['raw_current_234'] = [row[3] for row in h['feedback'][1:4]]
            guard(h['raw_goals'] == h['goals'] == q and h['locked'] == h['torque_on'] == [1]*5
                  and h['actual_caps'] == [1000]*5 and within(q) and within(h['ticks']),
                  'support position, torque or RAM limit changed')
            # One outlying elbow reading cannot authorize a write. Confirm it
            # at the held command using two new complete/independent pairs.
            full_high = not valid_joint_temperatures(h['temps'], True, not active)
            if full_high:
                guard(thermal is None and len(h['temps']) == 5 and
                      elbow_limit <= h['temps'][2] <= elbow_limit+1 and
                      all(0 < t < 38 for k,t in enumerate(h['temps']) if k != 2),
                      'support joint temperature')
                thermal = dict(trigger_full=h['temps'][2], trigger_ticks=h['ticks'][:], confirmations=[])
            quiet = all(r[0] == g and not r[1] and not r[5] for r,g in zip(h['feedback'], q))
            base_tick=(base_anchor is not None and require_quiet and 0<(h['feedback'][0][1]&32767)<=50 and
                       abs(h['ticks'][0]-base_anchor)<=1 and all(r[0]==g and not r[5] for r,g in zip(h['feedback'],q))
                       and all(not r[1] for r in h['feedback'][1:]))
            guard(len(h['feedback']) == len(h['volts']) == len(h['load']) == 5 and
                  all(len(r) == 6 and not r[4] and r[2]&1023 == effort and abs(r[0]-g) <= 12
                      for r, g, effort in zip(h['feedback'], q, h['load'])) and
                  (quiet or base_tick or not require_quiet or thermal is not None),
                  'invalid servo feedback or unsettled reference')
            low = [k for k, v in enumerate(h['volts'], 1) if v < 5.]
            guard(max(h['volts']) <= 5.9 and len(low) <= 1 and
                  all((k in (4,5) and h['volts'][k-1]>=(4.1 if k==5 else 4.5))
                      or (k==3 and relieving_elbow and quiet and k not in reviews and h['volts'][2]>=4.9)
                      for k in low),
                  'joint voltage outside support review')
            wanted = [k for k in axes if k not in reviews]
            wanted.extend(k for k in low if k not in wanted)
            if thermal is not None:
                h['thermal_review'] = thermal
                guard(max(abs(x-y) for x,y in zip(h['ticks'],thermal['trigger_ticks'])) <= 3,
                      'joint moved during elbow temperature review')
                if not quiet:
                    thermal['confirmations'].clear()
                elif not low and len(thermal['confirmations']) < 2 and 3 not in wanted:
                    wanted.append(3)
            for k in wanted:
                check()
                rows = independent(fd, k)
                reviews.setdefault(k, []).append(rows)
                h['independent_support'] = reviews
                for attempt in range(2):
                    limit = elbow_limit if k == 3 else 38
                    guard(len(rows) == 3 and all(len(r) == 4 and 0 < r[1] and not r[2] for r in rows),
                          f'ID {k} independent support temperature or alarm')
                    hot = [r[1] for r in rows if r[1] >= limit]
                    if hot:
                        guard(k == 3 and thermal is None and len(hot) == 1 and hot[0] <= limit+1,
                              f'ID {k} independent support temperature or alarm')
                        thermal = dict(trigger_full=h['temps'][2], trigger_short=rows,
                                       trigger_ticks=h['ticks'][:], confirmations=[])
                        h['thermal_review'] = thermal
                    guard(not require_quiet or all(not r[3] for r in rows) or k == 3 and thermal is not None,
                          f'ID {k} independent support servo in motion')
                    volts = [r[0] for r in rows]
                    if all(5. <= v <= 5.9 for v in volts):
                        if k==4 and attempt:
                            guard(all(r[2:]==[0,0] for r in rows), 'ID 4 independent recovery is not stationary')
                        if k == 3 and thermal is not None and not hot and not full_high and not low:
                            if quiet and all(not r[3] for r in rows):
                                guard(all(abs(r[1]-h['temps'][2]) <= 1 for r in rows) and
                                      max(r[1] for r in rows)-min(r[1] for r in rows) <= 1,
                                      'elbow temperature independent readings disagree')
                                thermal['confirmations'].append(dict(full=h['temps'][2], short=rows))
                            else:
                                thermal['confirmations'].clear()
                        break
                    if k == 4:
                        guard(attempt==0 and not wrist4_short_reviewed, 'ID 4 repeated low supply')
                        guard(single_wrist4_low(rows), 'ID 4 independent supply outside single-dip review')
                        wrist4_short_reviewed = True
                    else:
                        guard(k == 5 and attempt == 0 and sum(v < 5 for v in volts) == 1 and
                              min(volts) >= 4.1 and max(volts) <= 5.9, f'ID {k} repeated low supply')
                    recovered, clean = True, 0
                    publish(h, 'rebalance_wrist_review')
                    check()
                    rows = independent(fd, k)
                    reviews[k].append(rows)
                check()
            h['independent_support'] = reviews
            if base_tick:
                if base_review is None:
                    base_review=dict(at=time.monotonic(),ticks=h['ticks'][:],speed=h['feedback'][0][1])
                base_quiet=0
                publish(dict(h,base_speed_review=base_review),'base_settling')
            elif base_review is not None:
                guard(abs(h['ticks'][0]-base_anchor)<=1,'光学回程后底座离开原持位')
                base_quiet=base_quiet+1 if quiet else 0
                h['base_speed_review']=dict(base_review,quiet_frames=base_quiet)
            if base_review is not None and base_quiet<3:
                guard(time.monotonic()-base_review['at']<.8,'光学回程后底座速度未连续恢复静止')
            if thermal is not None:
                publish(h, 'rebalance_thermal_review')
            if low:
                publish(h, 'rebalance_wrist_review')
                recovered, clean = True, 0
            elif wanted and recovered and clean==0:
                # This full frame preceded the short-frame dip and cannot
                # serve as the first post-recovery observation.
                pass
            elif thermal is not None and (not quiet or len(thermal['confirmations']) < 2):
                guard(time.monotonic() < deadline, 'elbow temperature did not settle')
            elif base_review is not None and base_quiet<3:
                pass
            elif not recovered or clean + 1 >= 12:
                check()
                if wanted:
                    # Independent reads take longer than a control frame. Re-read
                    # the actual pose and goal after them, immediately before use.
                    continue
                return h
            else:
                clean += 1
            guard(time.monotonic() < deadline, 'wrist supply did not settle')
            time.sleep(.015)
    except Exception as exc:
        if h:
            publish(h, 'support_review_failed', str(exc))
        raise


def run(fd, check, publish, frame, source):
    proof = source['support_rebalance']
    packets, origin = proof['packets'], proof['origin']
    p, load = proof['ticks'], proof['load']
    index = proof.get('resume_index', 0)
    guard(2 <= len(packets) <= 24 and all(within(row) for row in packets)
          and type(index) is int and 0 <= index < len(packets)
          and len(p) == len(load) == 5 and packets[0] == origin
          and 5 <= packets[-1][2] - origin[2] <= 12 and
          all(sum(b-a for a, b in zip(left, right)) == 1 and
              all(right[k] >= left[k] for k in (1,2,3)) and
              left[0] == right[0] and left[4] == right[4] for left, right in zip(packets, packets[1:]))
          and all(15 <= p[k]-packets[-1][k] for k in (1, 2)),
          'unverified loaded relief packet chain')
    q = packets[index]
    candidate_p = proof.get('resume_ticks', p) if not index else proof.get('resume_ticks')
    candidate_load = proof.get('resume_load', load) if not index else proof.get('resume_load')
    guard(q == frame['raw_goals'] == proof.get('resume_goals', None if index else origin) and
          isinstance(candidate_p, list) and isinstance(candidate_load, list) and
          len(candidate_p) == len(candidate_load) == 5, 'missing confirmed relief checkpoint')
    baseline = read_frame(fd, check, publish, q, independent_axes=(2,3,4,5))
    guard(max(abs(x-y) for x, y in zip(candidate_p, baseline['ticks'])) <= 2 and
          all(abs(candidate_load[k]-baseline['load'][k]) <= 16 for k in (1,2,3)) and
          all(baseline['load'][k] <= load[k]+16 for k in (1,2,3)),
          'changed before unloading the stalled segment')
    initial = load
    effort_floor = baseline['load'][:]
    current_before = baseline['raw_current_234']
    h = baseline
    h['rebalance_confirmed_index'] = index
    publish(h, 'rebalance_start')

    def verify_support():
        guard(all(abs(h['ticks'][k]-p[k]) <= limit for k, limit in enumerate((2,3,3,6,2))) and
              h['ticks'][2] < p[2]+3 and h['ticks'][2]-q[2] >= 30,
              'arm shifted during loaded relief')
        guard(all(h['load'][k] <= effort_floor[k]+16 for k in (1,2,3)) and
              all(h['load'][k] < limit for k, limit in enumerate((156,265,485,245,145))),
              'drive effort increased during loaded relief')
        for k in (1,2,3):
            effort_floor[k] = min(effort_floor[k], h['load'][k])

    confirmed_index = index
    target = q
    try:
        verify_support()
        for next_index in range(index+1, len(packets)):
            target = packets[next_index]
            changes = {k+1: target[k] for k in (1,2,3) if q[k] != target[k]}
            check()
            sync_positions(fd, changes, {axis: 16 for axis in changes})
            q = target
            time.sleep(.08)
            settled_by = time.monotonic() + 1.
            while True:
                h = read_frame(fd, check, publish, q, require_quiet=False)
                verify_support()
                settled = all(r[0] == goal and not r[1] and not r[5] for r, goal in zip(h['feedback'], q))
                if settled:
                    confirmed_index = next_index
                h['rebalance_confirmed_index'] = confirmed_index
                publish(h, 'rebalance_retrace')
                if settled:
                    break
                guard(time.monotonic() < settled_by, 'loaded support reference did not settle')
                time.sleep(.025)
        for _ in range(3):
            h = read_frame(fd, check, publish, q, independent_axes=(2,3,4))
            verify_support()
            guard(h['load'][2] <= initial[2]-40, 'elbow relief not confirmed')
            publish(h, 'rebalance_settle')
        has_original_current = bool(index and proof.get('current_before'))
        h.update(rebalance_complete=True, rebalance_confirmed_index=confirmed_index,
                 original_goals=origin, relaxed_goals=q, current_before_goals=origin if has_original_current else packets[index],
                 load_before=initial, load_after=h['load'][:], current_before=current_before,
                 current_after=h['raw_current_234'])
        if has_original_current:
            h['resume_current_before'] = current_before
            h['current_before'] = proof['current_before']
        publish(h, 'rebalance_complete')
        return h
    except Exception as exc:
        # A write can fail after bytes have left the host. Report its intended
        # target separately from the last frame with actual register readback.
        publish(dict(h, last_intended_goal=target, rebalance_confirmed_index=confirmed_index,
                     write_unconfirmed=target != packets[confirmed_index]), 'rebalance_held', str(exc))
        raise
