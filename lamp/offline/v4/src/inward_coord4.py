"""Test measured wrist-then-shoulder inward support at the relaxed elbow target."""
import time
from collections import deque

def smooth(u):
    u = min(1., max(0., u))
    return u**3 * (10. + u * (-15. + 6. * u))


def proposal(home, t):
    # In the taught lift the wrist advanced before the shoulder broke away.
    # Both polynomials join with zero velocity and acceleration at their edges.
    u = t / 4.
    q = home[:]
    q[3] -= round(58 * smooth(u))
    q[1] -= round(18 * smooth((u - .43) / .57))
    return q


def write_pair(fd, check, before, after):
    from servo import sync_positions
    if (len(after) != 5 or before[::2] != after[::2] or
            max(abs(a-b) for a,b in zip(before,after)) > 2):
        raise RuntimeError('inward support packet exceeds the measured pair')
    changes = {i:after[i-1] for i in (2,4) if after[i-1] != before[i-1]}
    if changes:
        check()
        sync_positions(fd, changes, {2:26, 4:40})


def blocked(f, q, old, *, witnessed=False):
    # The limit applies to increasing encoder error. Releasing an existing
    # inward command is still allowed when restoring the support we started on.
    shoulder_limits=(1,32,260) if witnessed else (1,30,252)
    for k, max_error, max_load in (shoulder_limits,(3,29,224)):
        error = abs(f['ticks'][k]-q[k])
        old_error = abs(f['ticks'][k]-old[k])
        if error > old_error:
            predicted = f['load'][k]+8*(error-old_error)
            if error > max_error or predicted > max_load:
                return True
    return False


class WristWitness:
    """One breakaway at the observed inward wrist crossing; never retry a stuck shoulder."""
    def __init__(self,w):
        self.wrist=w
        self.crossed=False
        self.spent=False
        self.followed=False
        self.attempt=None
        self.samples=deque()

    def observe(self,t,f,home,effort,start):
        p=f['ticks']
        self.crossed|=self.wrist>3138>=p[3]
        self.wrist=p[3]
        self.samples.append((t,p[3]))
        while self.samples and self.samples[0][0]<t-.65:self.samples.popleft()
        progressing=bool(self.samples and self.samples[0][1]-p[3]>=3)
        healthy=(start[1]-3<=p[1]<=start[1]+1 and 3099<=p[3]<3138 and
                 f['temps'][2]<47 and p[2]<=start[2]+1 and f['load'][2]<=effort[2]+8 and
                 f['load'][2]<400 and f['feedback'][2][0]==home[2] and not f['feedback'][2][1]
                 and not any(f['feedback'][2][4:]) and f['load'][3]<=160)
        if self.attempt:
            began,shoulder,duty=self.attempt
            # More pressure is only evidence of breakaway if the encoder
            # follows. Reserve up to two counts once, never on repeated stalls.
            if shoulder-p[1]>=3:self.followed=self.spent=True
            rising=(p[1]>=shoulder-1 and f['load'][1]>=duty+8)
            if (not progressing or not healthy or f['load'][1]>260 or p[1]>shoulder+1 or
                    t-began>=.45 and rising or t-began>=.8 and p[1]>=shoulder-1):
                self.spent=True
            if rising:return False
        return not self.spent and self.crossed and progressing and healthy

    def used(self,t,f):
        if self.attempt is None:self.attempt=(t,f['ticks'][1],f['load'][1])


def elbow_temperatures(f):
    groups=f.get('independent_support',{})
    readings=groups.get(3,groups.get('3',[]))
    return [f['temps'][2]]+[r[1] for r in readings[-1]] if readings else [f['temps'][2]]


def temperature_pause(fd,check,publish,q,trigger,deadline,shoulder_limit=252):
    """Requalify one unchanged packet; time spent here is not motion time."""
    from support_rebalance4 import read_frame
    f=trigger
    start=time.monotonic()
    deadline=min(deadline,start+8.)
    clean=0
    hot=0
    confirmed_since=None
    driver_current=trigger['feedback'][2][3]&32767
    while True:
        check()
        temps=elbow_temperatures(f)
        quiet=all(r[0]==g and not r[1] and not r[4] and not r[5] for r,g in zip(f['feedback'],q))
        if (f['ticks'][2]>trigger['ticks'][2]+2 or f['load'][2]>trigger['load'][2]+20 or
                (f['feedback'][2][3]&32767)>driver_current+24):
            return f,'elbow encoder, duty or current worsened during temperature hold'
        if f['load'][1]>shoulder_limit or f['load'][3]>224:
            return f,'shoulder or wrist duty exceeded its limit during temperature hold'
        now=time.monotonic()
        # Require the *same* independent group and a fresh quiet full frame.
        # A lone 47 in either observation restarts the confirmations.
        confirmed=(len(temps)==4 and max(temps)<47 and max(temps)-min(temps)<=1 and quiet and
                   max(abs(x-y) for x,y in zip(trigger['ticks'],f['ticks']))<=3)
        hot=hot+1 if len(temps)==4 and min(temps)>=47 else 0
        clean=clean+1 if confirmed else 0
        if clean==1:confirmed_since=now
        f['inward_temperature_review']=dict(trigger=elbow_temperatures(trigger),readings=temps,
            quiet=quiet,confirmed=clean,hot_groups=hot,seconds=round(now-start,3),goals=q[:])
        publish(f,'inward_coord_thermal_hold')
        if now>=deadline:
            return f,'elbow temperature did not requalify within the held-packet window'
        if hot>=4 and now-start>=.6:
            return f,'full and independent elbow temperatures stayed at or above 47 C'
        if clean>=3 and now-confirmed_since>=.4:
            return f,None
        time.sleep(.12)
        f=read_frame(fd,check,publish,q,independent_axes=(3,),active=False,require_quiet=False)


def run(fd,check,publish,frame,source):
    from support_rebalance4 import read_frame
    home = list(frame['goals'])
    proof = source['support_rebalance']
    support=[2037,1739,2183,3146,2588]
    allowed=support[:]
    changed=source.get('elbow_balance')
    if changed:
        if (changed['origin']!=support or changed['end_goal']!=2195 or
                frame.get('elbow_balance_shifted') is not True):
            raise RuntimeError('elbow support geometry not confirmed before shoulder motion')
        allowed[2]=changed['end_goal']
    source_goal=(allowed if source.get('elbow_balance_late') and changed else
                 proof.get('resume_goals',proof['origin']))
    if (proof['packets'][-1] != support or home != allowed or
            proof['origin'] != [2037,1737,2174,3141,2588] or
            source['goals'] != source_goal):
        raise RuntimeError('inward coordination requires the confirmed elbow relief packets')
    # All comparisons below use a freshly read baseline at the same 2183
    # target. The decrease from undoing the 2174 pull cannot qualify a lift.
    f = read_frame(fd,check,publish,home,independent_axes=(2,3,4),active=False)
    if max(elbow_temperatures(f))>=47:
        f,reason=temperature_pause(fd,check,publish,home,f,time.monotonic()+8.)
        if reason:
            return dict(ok=False,frame=f,packets=[home[:]],reason=reason)
    start = f['ticks'][:]
    effort = f['load'][:]
    if (max(abs(a-b) for a,b in zip(start,frame['ticks'])) > 2 or
            start[1]-home[1] not in range(0,26) or start[2]-home[2] not in range(0,47) or
            abs(start[3]-home[3]) > 14 or effort[1]>200 or effort[2]>=400 or effort[3]>160 or
            f['temps'][2]>=47):
        raise RuntimeError('relaxed support has not stabilized for inward coordination')
    history = [home[:]]
    witness = WristWitness(start[3])
    q = home[:]
    reason = 'paired inward motion did not unload the elbow'
    phase = 'inward_coord'

    def emit(h, stage):
        h['inward_coord'] = dict(start=start,initial_load=effort,shoulder_inward=start[1]-h['ticks'][1],
            wrist_inward=start[3]-h['ticks'][3],elbow_gain=start[2]-h['ticks'][2],
            elbow_unloaded=effort[2]-h['load'][2],packets=len(history)-1,
            wrist_crossed_3138=witness.crossed,shoulder_breakaway_used=witness.attempt is not None,
            shoulder_breakaway_spent=witness.spent)
        publish(h,stage)

    def result(ok):
        return dict(ok=ok,frame=f,packets=history,reason=reason)

    def measured(h):
        p, load = h['ticks'], h['load']
        return (start[1]-p[1]>=3 and start[3]-p[3]>=6 and start[2]-p[2]>=8 and
                -2<=p[2]-home[2]<=46 and effort[2]-load[2]>=60 and
                load[2]<400 and h['temps'][2]<47)

    emit(f,phase)
    t = time.monotonic()
    last = t
    end = t+24.
    thermal_deadline=end+18.
    elapsed = 0.
    wait_since = None
    settle_since = None
    confirmed = 0
    while t<end:
        check()
        dt = min(.060,max(0.,t-last))
        last = t
        p, load = f['ticks'], f['load']
        shoulder = start[1]-p[1]
        wrist = start[3]-p[3]
        good = measured(f)
        if max(elbow_temperatures(f))>=47:
            f,thermal_reason=temperature_pause(fd,check,publish,q,f,thermal_deadline,
                                              260 if witness.attempt is not None else 252)
            now=time.monotonic()
            if thermal_reason:
                reason=thermal_reason
                emit(f,'inward_coord_thermal_stopped')
                return result(False)
            paused=now-t
            end=min(thermal_deadline,end+paused)
            if wait_since is not None:wait_since+=paused
            if settle_since is not None:settle_since+=paused
            confirmed=0
            last=t=now
            continue
        if p[2]>start[2]+2 or load[2]>effort[2]+20:
            reason = 'elbow moved outward or its duty increased while shoulder and wrist moved inward'
            break
        if p[1]>start[1]+2 or p[3]>start[3]+2:
            reason = 'shoulder or wrist encoder moved outward during the inward support curve'
            break
        eligible=witness.observe(t,f,home,effort,start)
        if load[1]>(260 if witness.attempt is not None else 252) or load[3]>224:
            reason = 'shoulder or wrist duty exceeded its inward support limit'
            break
        if good:
            if settle_since is None:
                settle_since = t
        if settle_since is not None:
            phase = 'inward_coord_settle'
            # Read independent samples at one unchanged packet before transfer.
            done = (good and all(f['feedback'][k][0]==q[k] and f['feedback'][k][1]==0 and
                                 f['feedback'][k][5]==0 for k in (1,2,3)))
            confirmed = confirmed+1 if done else 0
            if confirmed>=4 and t-settle_since>=.50:
                reason = 'shoulder and wrist moved inward and the fixed elbow caught up'
                return result(True)
            if t-settle_since>=12.:
                reason = 'paired support held; elbow catch-up not confirmed'
                break
        else:
            n = min(4.,elapsed+dt)
            next_q = proposal(home,n)
            next_q[1] = max(next_q[1],q[1]-1)
            # Shoulder authority is conditional on real wrist travel. Keep
            # that wrist ahead as both axes advance, including at breakaway.
            wrist_ready = (wrist>=4 and load[1]<=effort[1]+16 and load[2]<=effort[2]+8)
            first_shoulder = q[1]==home[1] and next_q[1]<q[1]
            losing_support = (q[1]<home[1] and wrist < max(4,(home[3]-q[3])//3))
            shoulder_only = q[:]
            shoulder_only[1]=next_q[1]
            extra=blocked(f,shoulder_only,q)
            wait_shoulder = ((first_shoulder and not wrist_ready) or losing_support or
                             witness.spent and not witness.followed or blocked(f,shoulder_only,q,witnessed=eligible))
            if wait_shoulder:
                # A stationary shoulder must not force the wrist to stop at
                # an ineffective lever angle. Let its still-inward curve run
                # under the existing shoulder target, subject to wrist load.
                next_q[1]=q[1]
            stalled = blocked(f,next_q,q,witnessed=eligible) or wait_shoulder and n>=4.
            if stalled or n>=4. and q==next_q:
                if wait_since is None:
                    wait_since=t
                if t-wait_since>=1.25:
                    if shoulder>=3 and wrist>=6 and (start[2]-p[2]>=2 or effort[2]-load[2]>=20):
                        # We used the available motion; preserve the improved
                        # support to let the elbow settle at its unchanged goal.
                        settle_since=t
                    else:
                        reason = 'measured wrist or shoulder did not follow the inward support curve'
                        break
            else:
                wait_since=None
                elapsed=n
                if q!=next_q:
                    if extra and next_q[1]!=q[1]:witness.used(t,f)
                    write_pair(fd,check,q,next_q)
                    q=next_q
        time.sleep(.025)
        f = read_frame(fd,check,publish,q,independent_axes=(2,3,4) if settle_since is not None else (),
                       active=False,require_quiet=False)
        if q!=history[-1]:
            history.append(q[:])
        emit(f,phase)
        t=time.monotonic()

    # Replay only confirmed packets, including genuine mixed shoulder/wrist
    # writes. An unexpected fault or external stop never starts a blind return.
    for previous in reversed(history[:-1]):
        start_wait=time.monotonic()
        while True:
            f=read_frame(fd,check,publish,q,active=False,require_quiet=False)
            if ((f['ticks'][2]>start[2]+4 or f['load'][2]>effort[2]+36) or
                    time.monotonic()-start_wait>=1.5):
                raise RuntimeError('inward support return cannot follow; holding current packet')
            if not blocked(f,previous,q):
                break
            time.sleep(.04)
        write_pair(fd,check,q,previous)
        q=previous
        time.sleep(.045)
        f=read_frame(fd,check,publish,q,active=False,require_quiet=False)
        emit(f,'inward_coord_retrace')
    end = time.monotonic()+2.
    while True:
        f=read_frame(fd,check,publish,home,independent_axes=(2,3,4),active=False,require_quiet=False)
        emit(f,'inward_coord_restored')
        if all(f['feedback'][k][0]==home[k] and f['feedback'][k][1]==0 and
               f['feedback'][k][5]==0 for k in (1,2,3)):
            return result(False)
        if time.monotonic()>=end:
            raise RuntimeError('inward coordination restored target; settling not verified')
        time.sleep(.04)
