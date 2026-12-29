"""Read-only capture at the unsupported rest. No boot hook or motion requests."""
import argparse
import json
import time
from pathlib import Path

from lamp_arm import guard, load
from powerwatch4 import identify, independent, read_exact, resting, resting_registers, sample
from servo import bus

# Repeated 500-frame capture at this rest. Never command this vector.
REST = (2068, 1066, 3155, 2812, 2587)


def paired_sample(fd):
    before = {str(i):list(read_exact(fd,i,62,5)) for i in (4,5)}
    h = sample(fd, capture_wrist5=True)
    after = {str(i):list(read_exact(fd,i,62,5)) for i in (5,4)}
    return dict(h, before=before, after=after)


def matches(h):
    return (tuple(h['ticks']) == REST and h['raw_goals'] == [0]*5
            and all(type(x) is int for x in h['ticks']) and resting(h))


def unpowered(h, origin):
    guard(tuple(h['ticks']) == origin and h['raw_goals'] == [0]*5
          and resting_registers(h), '姿态或断扭矩状态已改变，结束采集')


def record(path):
    import start4
    from boot4 import available, idle
    available()
    request = load(start4.REQUEST)
    guard(request.get('cmd') == 'pause' and idle(request, load(start4.STATE)), '控制未暂停')
    with bus() as fd, path.open('x', encoding='utf8') as out:
        def save(phase, h):
            row = dict(phase=phase, at=time.time(), mono=time.monotonic(), data=h)
            print(json.dumps(row, separators=(',', ':')), file=out, flush=True)

        identify(fd)
        # Observe the initial pose without registering it as a motion start.
        initial = sample(fd)
        origin = tuple(initial['ticks'])
        guard(len(origin)==5 and all(type(x) is int and 0<=x<4096 for x in origin), '编码器异常')
        unpowered(initial, origin)
        for n in range(1200):
            guard(load(start4.REQUEST) == request, '控制已切换')
            h = paired_sample(fd)
            unpowered(h, origin)
            h['rereads'] = {}
            for key in ('4', '5'):
                pre, post = h['before'][key], h['after'][key]
                guard(all(r[3:] == [0, 0] and 0 < r[1] < 38 for r in (pre, post)),
                      '短读反馈异常')
                if min(pre[0]/10, h['volts'][int(key)-1], post[0]/10) < 5:
                    h['rereads'][key] = independent(fd, int(key))
            save('passive_power', h)
            if n < 1199:
                time.sleep(.07)
        guard(load(start4.REQUEST) == request, '控制已切换')
        identify(fd)
        last = sample(fd)
        unpowered(last, origin)
        save('final', last)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--record', required=True, type=Path, help='new JSONL file')
    record(parser.parse_args().record)
