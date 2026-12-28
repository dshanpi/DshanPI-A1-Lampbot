"""Single authorized LOOK/READ trial on the measured loaded five-axis arm."""
import json
import os
import time

from bridge4 import Session
from lamp_arm import BASE, guard, load, pack, store
from owner4 import Held
from powerwatch4 import IDS, sample
from scene4 import DESK, LOOK, READ, diff, health
from scenes import Controller
from servo import read
from unwind4 import relieve
from witness_path4 import WitnessShow


class WitnessArm(Held):
    def __init__(self, fd, snapshot, check):
        self.snapshot = snapshot
        self.cancel = check
        super().__init__(fd)

    def preflight(self):
        # The entry worker has identified all five axes and verified this
        # directly acquired snapshot while already holding the serial lock.
        self.cancel()
        h = self.snapshot
        guard(h['torque_on'] == h['locked'] == [1]*5 and
              h['actual_caps'] == [1000]*5 and h['goals'] == h['raw_goals'], 'entry registers')
        self.goal = h['raw_goals'][:]
        self.start = h['ticks'][:]
        self.pos = self.start[:]
        self.runtime_caps = dict(zip(IDS, h['actual_caps']))
        self.original = {axis:pack(1000) for axis in IDS}
        self.coordinated = self.stock_verified = True
        self.elbow_window = 80
        self.last = time.monotonic()
        self.check_entry(h)
        health(self)
        self.cancel()
        self.witness_verified = True

    def check_entry(self,h):
        self.check()

    def allow(self):
        self.cancel()
        return True


class WitnessSession(Session):
    def __init__(self, arm, command, show_type):
        self.command = command.copy()
        self.clock = time.monotonic
        self.sensor = read
        self.finished = False
        self.motion_io = {}
        self.c = Controller(arm, self.clock(), load('options.json'))
        self.c.phase = self.c.mode = 'read'
        self.show = show_type(self.c, self.clock())
        self.c.routine = self.show


def run(fd, claim, check, start_frame):
    return run_trial(fd,claim,check,start_frame,WitnessShow)


def run_retry(fd, claim, check, start_frame):
    from witness_return4 import ReturnShow
    guard(claim['cmd']=='witness_retry4','invalid approach continuation')
    return run_trial(fd,claim,check,start_frame,ReturnShow)


def run_group(fd, claim, check, start_frame):
    from witness_group4 import GroupShow
    guard(claim['cmd']=='witness_group4' and claim['mode'] in ('relieve','coordinated','free-start'),
          'invalid coordinated trial')
    return run_trial(fd,claim,check,start_frame,GroupShow)


def run_trial(fd, claim, check, start_frame, show_type):
    check()
    arm = WitnessArm(fd, start_frame, check)
    arm.group_review_verified = claim.get('cmd')=='witness_reviewed4' and claim.get('mode')=='resume-lift'
    arm.group_transfer_verified = claim.get('cmd')=='witness_transfer4' and claim.get('mode')=='transfer-lift'
    arm.group_clear = arm.group_review_verified or arm.group_transfer_verified or (claim.get('cmd')=='witness_group4' and
                                                   claim.get('mode') in ('coordinated','free-start'))
    arm.group_free_verified = arm.group_clear and claim.get('mode')=='free-start'
    session = WitnessSession(arm, claim, show_type)
    c, show = session.c, session.show
    path = BASE/'offline/v4/records'/('witness-'+str(claim['seq'])+'.jsonl')
    reached = False
    last_publish = -1.
    previous_phase = ''
    last_logged_anomaly = arm.last_anomaly

    def current():
        check()
        return claim

    with path.open('x', encoding='utf8', buffering=1) as log:
        def record(h, phase, reason='', fresh=True):
            nonlocal last_publish, previous_phase, last_logged_anomaly
            now = time.monotonic()
            mode={'read':'read','fault_hold':'pause','recheck':'pause'}.get(phase,'supervised')
            state = dict(h, active=True, five_only=True, ready4=False, controller='witness4',
                         ids=list(IDS), mode=mode,
                         phase=phase, reason=reason, feedback_valid=fresh, seq=claim['seq'],
                         session=claim['session'], moves=arm.steps, look_reached=reached,
                         tracking=False, following=False, light='full', at=time.time())
            state['pid'] = os.getpid()
            state['torque_on'] = h['torque_on'][:5] if fresh else []
            keys = ('at','phase','ticks','goals','feedback','torque_on','actual_caps',
                    'load','volts','temps','moves','reason','look_reached','feedback_valid')
            row = {k:state[k] for k in keys}
            # The driver retains this object through later healthy frames.
            # Record each acquisition once, including the one that stopped
            # the trial. Its independent reads do not validate a fault row.
            anomaly = arm.last_anomaly
            if anomaly is not None and anomaly is not last_logged_anomaly:
                row['sensor_anomaly'] = anomaly
                last_logged_anomaly = anomaly
            if session.motion_io and fresh and phase not in ('relieve','fault_hold'):
                row['motion_io'] = session.motion_io
            print(json.dumps(row,separators=(',',':'),ensure_ascii=False), file=log)
            if now-last_publish >= .10 or phase!=previous_phase:
                store('scene-state.json',state)
                last_publish,previous_phase = now,phase

        try:
            while not session.finished:
                then = time.monotonic()
                session.tick(current, dict)
                phase = 'recheck' if show.confirm else c.phase
                if phase=='witness_look':
                    guard(diff(arm.pos,LOOK)<=22, 'look arrival drift')
                    reached = True
                record(c.report(time.monotonic()), phase, c.reason if phase=='group_relieved' else '')
                if not session.finished:
                    time.sleep(max(.001,then+.020-time.monotonic()))
            if c.phase=='group_relieved' and claim['cmd'] in ('witness_group4','witness_reviewed4','witness_transfer4'):
                check()
                health(arm)
                if claim.get('mode') in ('free-start','resume-lift','transfer-lift'):
                    guard(arm.goal==getattr(show,'settled_targets',None) and
                          arm.goal[::4]==start_frame['goals'][::4], 'unconfirmed supported position')
                else:
                    guard(arm.goal[1:3]==[1558,2898], 'withdrawal target mismatch')
                guard(arm.torque[:5]==[1]*5 and
                      all(f[0]==g and not f[1] and not f[4] and not f[5]
                          for g,f in zip(arm.goal,arm.feedback)), 'withdrawal not verified')
                return dict(phase='pause',reason=c.reason,moves=arm.steps,look_reached=False)
            guard(reached and c.phase=='read' and arm.goal==READ and diff(arm.pos,DESK)<=22,
                  'desktop arrival unverified')
            check()
            return dict(phase='read',reason='',moves=arm.steps,look_reached=True)
        except Exception as exc:
            reason = str(exc)
            record(c.report(time.monotonic()), 'fault_hold', reason, fresh=False)
            candidate = getattr(show,'relief_candidate',None)
            if candidate:
                try:
                    check()
                    h = sample(fd)
                    baseline = candidate['prior_target']
                    guard(h['raw_goals']==arm.goal==candidate['held_goals'] and
                          h['goals'][2]==candidate['stopped_target'] and
                          baseline==start_frame['goals'][2] and 0<baseline-arm.goal[2]<=16 and
                          abs(h['ticks'][2]-candidate['pull_position'])<=2 and
                          abs(h['ticks'][2]-candidate['position'])<=1 and
                          h['load'][2]>=candidate['pull_load']+40 and
                          h['ticks'][2]-baseline>=10, 'unconfirmed relief')
                    def sent(target):
                        arm.goal[2]=target
                        arm.steps+=1
                    relieve(fd,h,baseline,check,record,sent=sent)
                    reason+='；已撤回肘部新增偏差并保持扭矩'
                except Exception as relief_error:
                    reason+='；减载复核：'+str(relief_error)
            return dict(phase='fault_hold', reason=reason, moves=arm.steps, look_reached=reached)
