"""Opt-in boot adapter around the existing cold owner and V4 greeting."""
import json
import os
import time
from pathlib import Path

from arm_startup import revision, show_options
from cold4 import clear, sample
from desk_dispatch4 import dispatch
from exit4 import ELBOW_COMMAND_MAX, identified, pose_mismatches
from rest245 import OBSERVED
from lamp_arm import BASE, guard, load, store
from powerwatch4 import identify, resting
from servo import bus
import start4


def read(name):
    try:
        return load(name)
    except FileNotFoundError:
        return {}


def idle(request, state):
    # A fault, an interrupted lift or a new operator request must not be
    # converted into a new movement by cycling the LED service or the board.
    if type(request.get('seq')) is not int or request['seq'] != state.get('seq'):
        return False
    if state.get('phase') == 'pause':
        return request.get('cmd') == 'pause' and state.get('controller') == 'cold-observer4'
    return (request.get('cmd') == 'show4' and bool(request.get('session'))
            and request['session'] == state.get('session') and state.get('phase') == 'read'
            and not state.get('reason') and state.get('controller') == 'V4'
            and state.get('show_outcome') in ('no_person', 'followed', 'lost_person'))


def available():
    guard(not start4.unit_occupied(), '已有控制服务，本轮不接管')


def check_lease(get, token, version, now, *, camera=False):
    status = get('state.json')
    guard(status.get('arm_boot') == token and 0 <= now-status.get('arm_at', -10) < 1.5
          and revision(BASE/'options.json') == tuple(version), '灯控迎宾已取消或心跳过期')
    if camera:
        target = get('target.json')
        guard(status.get('camera_open') and not status.get('camera_fault')
              and status.get('frames', 0) > 0 and target.get('frame', 0) > 0
              and 0 <= now-target.get('stamp', -10) < .45, '上扭矩前未收到新鲜灯头画面')


def owner_view(get, token, version, clock):
    """Present a temporary show to this owner only. Leave saved settings intact."""
    def view(name):
        value = get(name)
        if name == 'options.json':
            q = get(start4.REQUEST)
            if q.get('cmd') == 'show4' and q.get('arm_boot') == token:
                check_lease(get, token, version, clock.monotonic())
                return show_options(value, q)
        return value
    return view


def launch(arm):
    # This thread lives under the desk service. Serial access remains exclusive
    # to the normal transient V4 worker, which has Restart=no.
    runtime = Path('/run/user') / str(os.getuid())
    os.environ.setdefault('XDG_RUNTIME_DIR', str(runtime))
    while not (runtime/'bus').is_socket():
        guard(time.monotonic()-arm.start < 25 and not arm.done.wait(.1),
              '用户服务未就绪或启动已取消')
    guard(idle(arm.previous, read(start4.STATE)), '上一次动作未确认结束')
    private = None

    def get(name):
        if name == 'options.json' and private is not None:
            return private
        return read(name)

    def put(name, value):
        nonlocal private
        if name == 'options.json':
            private = value
            return
        if name == start4.REQUEST and value.get('cmd') == 'show4':
            check_lease(read, arm.origin, arm.version, time.monotonic(), camera=True)
            guard(not arm.done.is_set() and value['style'] == 'greet' and not value['fold_first']
                  and arm.command is None, '迎宾已取消或重复')
            value['arm_boot'] = arm.origin
            arm.command = dict(value)
        store(name, value)

    def run(job):
        guard(job['previous'] == arm.previous and idle(arm.previous, read(start4.STATE))
              and not arm.done.is_set()
              and time.monotonic()-arm.start < 30, '开机请求已变化或超时')
        arm.origin = job['claim']['session']
        # Wait for the LED owner's first *black* frame and fresh status.
        while read('state.json').get('arm_boot') != arm.origin:
            guard(time.monotonic()-job['claim']['stamp'] < 2 and not arm.done.wait(.04),
                  '启动灯控未确认')
        check_lease(read, arm.origin, arm.version, time.monotonic())
        # The board reports submitted brightness. The LED chain has no optical feedback.
        guard(read('state.json').get('brightness') == 0, '灯控尚未确认全黑帧')
        job['boot_revision'] = arm.version
        start4.launch(job)

    def occupied():
        if not arm.origin:
            available()
            return False
        return start4.unit_occupied()

    start4.attended(get, put, 'greet', 60, False, dispatch=dispatch,
                    occupied=occupied, run=run)


def inspect():
    """One direct read, no worker, no requests, no torque or target writes."""
    available()
    with bus() as fd:
        identity = identify(fd)
        h = sample(fd)
    return dict(ids=[row[0] for row in identity], ticks=h['ticks'], torque=h['torque_on'],
                raw_goals=h['raw_goals'], volts=h['volts'], temps=h['temps'],
                alarms=[r[4] for r in h['feedback']], pose_ok=identified(h['ticks']),
                pose_mismatch_ids=pose_mismatches(h['ticks']), elbow_inward_max=ELBOW_COMMAND_MAX,
                measured_245_match=tuple(h['ticks']) == OBSERVED,
                cold_sample_ok=clear(h), idle=idle(read(start4.REQUEST), read(start4.STATE)))


def observe_rest(clock=time):
    """Measure an unpowered resting pose. Never teach it or issue a command."""
    available()
    previous = read(start4.REQUEST)
    low, high = [4096]*5, [-1]*5
    vmin, vmax, peak = 100., 0., 0
    eligible = 0
    with bus() as fd:
        identity = identify(fd)
        start = clock.monotonic()
        for n in range(500):
            guard(read(start4.REQUEST) == previous, '有人接管，结束只读观察')
            h = sample(fd)
            guard(resting(h) and h['raw_goals'] == [0]*5, '断扭矩静止条件改变，结束观察')
            low = list(map(min, low, h['ticks']))
            high = list(map(max, high, h['ticks']))
            eligible += int(identified(h['ticks']))
            vmin, vmax = min(vmin, *h['volts']), max(vmax, *h['volts'])
            peak = max(peak, *h['temps'])
            if n < 499:
                clock.sleep(.12)
    return dict(ids=[r[0] for r in identity], frames=n+1, seconds=round(clock.monotonic()-start, 2),
                minimum=low, maximum=high, last=h['ticks'], torque=h['torque_on'],
                raw_goals=h['raw_goals'], volts_range=[vmin, vmax], max_temperature=peak,
                matched_frames=eligible)


if __name__ == '__main__':
    import sys
    if sys.argv[1:] == ['--observe-rest']:
        print(json.dumps(observe_rest()))
        raise SystemExit(0)
    if sys.argv[1:] != ['--check']:
        raise SystemExit('usage: boot4.py --check | --observe-rest')
    result = inspect()
    print(json.dumps(result))
    raise SystemExit(0 if result['cold_sample_ok'] and result['idle'] else 2)
