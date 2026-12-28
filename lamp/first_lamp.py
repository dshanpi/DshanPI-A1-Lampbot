"""Teach and use a new five-axis lamp without importing the reference arm's calibration."""
import argparse
from bisect import bisect_right
from contextlib import contextmanager
import fcntl
import json
import math
import os
from pathlib import Path
import statistics
import threading
import time

from servo import bus, read, request, status, sync_positions, word

IDS = range(1, 6)
HERE = Path(__file__).resolve().parent
PROFILE = HERE / 'my-lamp.json'


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def snapshots(fd):
    rows = []
    for i in IDS:
        data = read(fd, i, 40, 31)
        require(data and not data[25], f'ID {i}: 缺少反馈或舵机告警')
        if not 50 <= data[22] <= 59:
            for _ in range(3):
                time.sleep(.025)
                short = read(fd, i, 62, 5)
                require(short and 50 <= short[0] <= 59 and not short[3], f'ID {i}: 供电复测异常')
        require(0 < data[23] < 45, f'ID {i}: 温度超范围')
        rows.append(data)
    return rows


def positions(rows):
    return [word(r[16:18]) for r in rows]


def stable_pose(fd):
    samples = []
    for _ in range(8):
        rows = snapshots(fd)
        require(all(r[0] == 0 and not r[26] for r in rows), '示教需要五轴卸力且已停稳')
        samples.append(positions(rows))
        time.sleep(.035)
    axes = list(zip(*samples))
    require(all(max(v)-min(v) <= 4 for v in axes), '姿势还在移动')
    return [round(statistics.median(v)) for v in axes]


def validate(profile):
    names = ('desk','via','look','left','right')
    for name in names:
        p = profile[name]
        require(len(p) == 5 and all(type(v) is int and 0 <= v < 4096 for v in p), name)
    left, center, right = [profile[n][0] for n in ('left','look','right')]
    require((left-center)*(right-center) < 0 and abs(left-right) < 2048, '左右界应在中心两侧且不跨编码器零点')
    for n in ('left','right'):
        require(max(abs(a-b) for a,b in zip(profile[n][1:],profile['look'][1:])) <= 30,
                '记录左右位置时请保持肩肘腕的看人姿势')
    for a,b in zip(names[:2],names[1:3]):
        require(max(abs(x-y) for x,y in zip(profile[a],profile[b])) < 1024, '示教跨度过大，请缩小动作范围')


def teach(fd):
    poses = {}
    for name, prompt in [('desk','正常桌面照明'),('via','抬头途中的中间姿势'),('look','朝正前方的看人姿势'),
                         ('left','从镜头向外看的左边界，仅转底座'),('right','从镜头向外看的右边界，仅转底座')]:
        input(f'托稳并摆到「{prompt}」，停稳后按回车：')
        poses[name] = stable_pose(fd)
        print(name, poses[name])
    validate(poses)
    temp = PROFILE.with_suffix('.tmp')
    temp.write_text(json.dumps(poses, indent=2)+'\n')
    temp.replace(PROFILE)
    print('示教已保存。下一步将灯臂放回刚记录的桌面照明位。')


class PathMotion:
    """Blend a constant-speed polyline using a symmetric finite-duration filter."""
    def __init__(self, points, speed):
        self.points, self.at = [points[0]], [0.]
        for p in points[1:]:
            d = max(abs(x-y) for x,y in zip(p,self.points[-1]))
            if d:
                self.points.append(p)
                self.at.append(self.at[-1] + d/speed)
        self.duration = self.at[-1] + .40

    def linear(self, t):
        if t <= 0: return self.points[0]
        if t >= self.at[-1]: return self.points[-1]
        k = bisect_right(self.at,t)-1
        u = (t-self.at[k])/(self.at[k+1]-self.at[k])
        return [x+(y-x)*u for x,y in zip(self.points[k],self.points[k+1])]

    def sample(self, t):
        # A raised cosine cross-fades corners without overshooting taught extrema.
        samples = [self.linear(t-i*.025) for i in range(17)]
        weights = [math.sin(math.pi*i/16)**2 for i in range(17)]
        return [round(sum(x*w for x,w in zip(axis,weights))/sum(weights)) for axis in zip(*samples)]


class Drive:
    def __init__(self, fd, profile):
        self.fd = fd
        rows = snapshots(fd)
        self.goal = positions(rows)
        require(max(abs(a-b) for a,b in zip(self.goal, profile['desk'])) <= 16, '从刚示教的桌面照明位启动')
        for i in IDS:
            info = status(fd,i)
            require(info['model'] == 777 and read(fd,i,33,1)==bytes([0]), '需要位置模式的 STS3215')
            require(all(info['min'] <= pose[i-1] <= info['max'] for pose in profile.values()),
                    f'ID {i} 示教位置超出舵机限位')
        # When already holding weight, keep the loaded setpoints instead of
        # replacing them with unloaded encoder positions.
        for k,r in enumerate(rows):
            if r[0]:
                target = word(r[2:4])
                require(abs(target-self.goal[k]) <= 45, '旧目标离实位太远')
                self.goal[k] = target
        for i,r in zip(IDS,rows):
            if not r[0]:
                q = self.goal[i-1]
                sync_positions(fd,{i:q},{i:30})
                require(word(read(fd,i,42,2)) == q, '原位目标未写入')
                if read(fd,i,40,1) == bytes([0]):
                    request(fd,i,3,[40,1])
        require(all(r[0] == 1 for r in snapshots(fd)), '原位上力未确认')

    def write(self, q):
        rows = snapshots(self.fd)
        for k,r in enumerate(rows):
            require(r[0] == 1 and word(r[2:4]) == self.goal[k], '扭矩或目标发生变化')
            require(abs(word(r[16:18])-self.goal[k]) < 62 and (word(r[20:22]) & 1023) < 500,
                    f'ID {k+1} 没有跟上或负载过大，保持当前目标')
        changes = {i:v for i,v in zip(IDS,q) if v != self.goal[i-1]}
        require(all(abs(v-self.goal[i-1]) <= 3 for i,v in changes.items()), '目标跳变')
        if changes:
            sync_positions(self.fd,changes,dict.fromkeys(changes,68))
            self.goal = list(q)

    def travel(self, points, speed=42, detect=None):
        path = PathMotion([self.goal,*points],speed)
        elapsed = 0.
        while True:
            start = time.monotonic()
            self.write(path.sample(elapsed))
            if detect and detect(): return True
            if elapsed >= path.duration: break
            time.sleep(max(0.,start+.020-time.monotonic()))
            elapsed += min(.036,time.monotonic()-start)
        return False

    def arrived(self, pose):
        deadline = time.monotonic()+1.5
        while time.monotonic()<deadline:
            rows = snapshots(self.fd)
            if all(r[0] and not r[26] and abs(v-word(r[16:18])) <= 24 for r,v in zip(rows,pose)):return
            time.sleep(.05)
        raise RuntimeError('未确认到达示教姿势，保持当前目标')


class Camera(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)
        self.stop = threading.Event()
        self.ready = threading.Event()
        self.latest = (0.,None)
        self.error = None

    def run(self):
        cam = model = None
        try:
            import cv2
            from desk_lamp import People
            from vision import CAM
            model = People()
            cam = cv2.VideoCapture(str(Path(CAM).resolve()),cv2.CAP_V4L2)
            require(cam.isOpened(), '无法打开灯头相机')
            cam.set(cv2.CAP_PROP_BUFFERSIZE,1)
            while not self.stop.is_set():
                ok,frame = cam.read()
                require(ok,'相机断流')
                stamp = time.monotonic()
                xy,confidence,_,_ = model.predict(frame,attention=True)
                dim = int(os.environ.get('LAMP_IMAGE_AXIS','0'))
                self.latest = (stamp,float(xy[dim]) if xy is not None and confidence>=.65 else None)
                self.ready.set()
        except Exception as exc:
            self.error = exc
            self.ready.set()
        finally:
            if cam is not None:cam.release()
            if model is not None:model.r.release()

    def observation(self):
        if self.error:raise self.error
        stamp,x = self.latest
        require(time.monotonic()-stamp < .8,'没有新鲜的灯头画面')
        return stamp,x


@contextmanager
def light():
    with open('/dev/ws2812-leds','wb',buffering=0) as f:
        fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
        def set_level(pct):
            frame = bytes(round(c*pct/100) for c in (171,255,90))*35
            require(f.write(frame)==len(frame),'灯带写入失败')
        yield set_level


def demo(fd, profile):
    validate(profile)
    camera = Camera()
    camera.start()
    try:
        require(camera.ready.wait(20),'相机启动超时')
        camera.observation()
        with light() as level:
            arm = Drive(fd,profile)
            level(12)
            print('抬头',flush=True)
            arm.travel([profile['via'],profile['look']])
            arm.arrived(profile['look'])
            for i in range(41):
                level(15-12*math.sin(math.pi*i/20)**2)
                time.sleep(.025)
            seen,last = 0,0.
            def found():
                nonlocal seen,last
                stamp,x = camera.observation()
                if stamp!=last:
                    seen = seen+1 if x is not None and stamp-last<.45 else int(x is not None)
                    last = stamp
                return seen>=3
            yaw = lambda x:[x,*profile['look'][1:]]
            left,right = profile['left'][0],profile['right'][0]
            print('搜索',flush=True)
            if arm.travel([yaw(left),yaw(right),profile['look']],40,found):
                print('跟随',flush=True)
                end = time.monotonic()+60
                last_hit = last
                waiting = False
                pos,vel,acc = float(arm.goal[0]),0.,0.
                while time.monotonic()<end:
                    tick = time.monotonic()
                    stamp,x = camera.observation()
                    if tick-last_hit>=.42 and not waiting:
                        waiting,seen = True,0
                    if stamp>last:
                        seen = seen+1 if x is not None and stamp-last<.4 else int(x is not None)
                        last = stamp
                        if x is not None and tick-stamp<.21:
                            last_hit = stamp
                            if seen>=3:waiting=False
                    demand = 0.
                    if x is not None and tick-stamp<.21 and not waiting:
                        err = x-.5
                        if abs(err)>.045:
                            demand = max(-52.,min(52.,err*145))*math.copysign(1,right-left)
                    wanted = max(-120.,min(120.,(demand-vel)*5))
                    acc += max(-12.,min(12.,wanted-acc))
                    previous = vel
                    vel = max(-55.,min(55.,vel+acc*.02))
                    if demand==0. and (previous*vel<=0 or abs(vel)<.5):
                        vel=acc=0.
                    target = pos+vel*.02
                    pos = max(min(left,right),min(max(left,right),target))
                    if pos!=target:vel=acc=0.
                    arm.write(yaw(round(pos)))
                    time.sleep(max(0.,tick+.02-time.monotonic()))
            print('回到桌面照明',flush=True)
            arm.travel([profile['look'],profile['via'],profile['desk']])
            arm.arrived(profile['desk'])
            level(15)
            print('已确认照明位，1–5 号保持扭矩。')
    finally:
        camera.stop.set()
        camera.join(2)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('command',choices=['check','teach','plan','demo'])
    args=p.parse_args()
    if args.command=='plan':
        conf=json.loads(PROFILE.read_text())
        validate(conf)
        print('抬头规划时间',round(PathMotion([conf[n] for n in ('desk','via','look')],42).duration,2),'秒')
        return
    with bus() as fd:
        if args.command=='check':
            for i in IDS: print(status(fd,i))
        elif args.command=='teach':teach(fd)
        else:demo(fd,json.loads(PROFILE.read_text()))

if __name__=='__main__':main()
