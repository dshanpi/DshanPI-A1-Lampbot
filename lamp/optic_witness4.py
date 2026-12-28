"""Read-only, in-memory lamp-head camera displacement measurement."""
import json
import math
import os
from contextlib import contextmanager
from pathlib import Path
import socket
import struct
import sys
import threading
import time

try:
    import cv2
except ModuleNotFoundError:
    # Both board interpreters use the same Python ABI. The motion service
    # runs system Python; the camera dependencies live in the lamp venv.
    version=f'python{sys.version_info.major}.{sys.version_info.minor}'
    packages=Path('/home/baiwen/a1-lamp/runtime/lib')/version/'site-packages'
    if not packages.is_dir():
        raise
    sys.path.append(str(packages))
    import cv2
import numpy as np


SOCKET = Path('/home/baiwen/a1-lamp/.optic-witness.sock')
SIZE = (576, 324)
HEADER = struct.Struct('!d')


class CameraTap:
    """The lighting daemon supplies frames from its single camera owner."""
    def __init__(self):
        SOCKET.unlink(missing_ok=True)
        self.server = socket.socket(socket.AF_UNIX)
        self.server.bind(str(SOCKET))
        os.chmod(SOCKET, 0o600)
        self.server.listen(2)
        self.server.setblocking(False)
        self.client = None
        self.until = self.deadline = 0.

    def demand(self, now):
        if self.client is not None and now >= self.deadline:
            self.client.close()
            self.client = None
        if self.client is None:
            try:
                self.client, _ = self.server.accept()
            except BlockingIOError:
                pass
            else:
                self.client.settimeout(.08)
                self.deadline = now + 3.
                # Bridge the interval between separate frame requests.
                self.until = now + 1.
        return self.client is not None or now < self.until

    def send(self, frame):
        if self.client is None or frame is None:
            return
        stamp, color = frame
        if not 0 <= time.monotonic() - stamp < .40:
            return
        gray = cv2.cvtColor(cv2.resize(color, SIZE, interpolation=cv2.INTER_AREA),
                            cv2.COLOR_BGR2GRAY)
        try:
            self.client.sendall(HEADER.pack(stamp) + gray.tobytes())
        except OSError:
            pass
        finally:
            self.client.close()
            self.client = None
            self.until = time.monotonic() + 1.

    def close(self):
        if self.client is not None:
            self.client.close()
        self.server.close()
        SOCKET.unlink(missing_ok=True)


def _capture(label):
    with socket.socket(socket.AF_UNIX) as stream:
        stream.settimeout(4.)
        stream.connect(str(SOCKET))
        with stream.makefile('rb') as source:
            data = source.read(HEADER.size + SIZE[0] * SIZE[1])
    if len(data) != HEADER.size + SIZE[0] * SIZE[1]:
        raise RuntimeError('incomplete camera observation')
    stamp, = HEADER.unpack_from(data)
    if not 0 <= time.monotonic() - stamp < .65:
        raise RuntimeError('stale camera observation')
    gray = np.frombuffer(data, np.uint8, offset=HEADER.size).reshape(SIZE[::-1])
    return dict(stamp=stamp, gray=gray, label=label)

@contextmanager
def keep_camera():
    """Keep focus/exposure settled between observations; release on exit."""
    stop = threading.Event()
    def poll():
        while not stop.wait(.45):
            try:
                _capture('keepalive')
            except (OSError, RuntimeError):
                # Measurements themselves report an unavailable camera.
                return
    worker=threading.Thread(target=poll,daemon=True)
    worker.start()
    try:
        yield
    finally:
        stop.set()
        worker.join(timeout=4.5)


def _cells(pts):
    x, y = pts.T
    return (np.minimum(3, (4*x/SIZE[0]).astype(int))
            + 4*np.minimum(2, (3*y/SIZE[1]).astype(int)))


def _rounded(value):
    return [round(float(n), 3) for n in value]


def compare(first, last):
    """Fit broad, mutually consistent feature motion; return metrics only."""
    cv2.setNumThreads(1)
    result = dict(ok=False, start=first['stamp'], end=last['stamp'])
    if last['stamp'] <= first['stamp']:
        return dict(result, reason='repeated or out-of-order capture')
    a, b = first['gray'], last['gray']
    tiles = []
    for y in range(3):
        for x in range(4):
            left, top = x*(SIZE[0]//4), y*(SIZE[1]//3)
            region = a[top:top+SIZE[1]//3,left:left+SIZE[0]//4]
            pts = cv2.goodFeaturesToTrack(region, 18, .02, 7, blockSize=5)
            if pts is not None:
                tiles.append(pts.reshape(-1, 2) + np.float32([left, top]))
    if not tiles:
        return dict(result, reason='no textured background')
    p = np.concatenate(tiles).astype(np.float32).reshape(-1, 1, 2)
    q, ok, _ = cv2.calcOpticalFlowPyrLK(a,b,p,None)
    if q is None:
        return dict(result, reason='feature tracking failed')
    rev, ok_rev, _ = cv2.calcOpticalFlowPyrLK(b,a,q,None)
    if rev is None:
        return dict(result, reason='backward feature tracking failed')
    keep = (ok.ravel()>0) & (ok_rev.ravel()>0) & (np.linalg.norm((p-rev)[:,0],axis=1)<.65)
    p, q = p[keep,0], q[keep,0]
    result['tracks'] = len(p)
    if len(p) < 35 or len(p) < .72 * sum(len(tile) for tile in tiles):
        return dict(result, reason='insufficient retained background tracks')
    matrix, mask = cv2.estimateAffinePartial2D(p,q,method=cv2.RANSAC,ransacReprojThreshold=1.0)
    if matrix is None:
        return dict(result, reason='no consistent camera transform')
    inliers = mask.ravel().astype(bool)
    coords = _cells(p)
    occupied = [i for i in range(12) if (coords==i).sum()>=3]
    reliable = [i for i in occupied if inliers[coords==i].mean()>=.80]
    result.update(inlier_fraction=round(float(inliers.mean()),3), tiles=len(reliable))
    if len(reliable)<8 or len(reliable)!=len(occupied) or inliers.mean()<.90:
        return dict(result, reason='local movement or insufficient spatial coverage')
    center = np.array(SIZE)*.5
    shift = matrix[:,:2] @ center + matrix[:,2] - center
    result.update(shift_px=_rounded(shift), rotation_deg=round(math.degrees(
        math.atan2(matrix[1,0], matrix[0,0])),3))
    # Reject lighting changes and foreground movement not represented by corners.
    aligned = cv2.warpAffine(a, matrix, SIZE, flags=cv2.INTER_LINEAR,
                             borderMode=cv2.BORDER_REPLICATE)
    delta = cv2.absdiff(aligned,b)
    fractions = [float(np.mean(row[:,i:i+SIZE[0]//4]>20)) for row in
                 np.array_split(delta,3,axis=0) for i in range(0,SIZE[0],SIZE[0]//4)]
    result['max_changed_fraction'] = round(max(fractions),3)
    if max(fractions)>.08 or np.mean(delta)>6:
        return dict(result, reason='appearance changed after alignment')
    return dict(result, ok=True, reason='')

def observe(label):
    """Return a verified, still three-frame capture. Never serialize it."""
    frames = []
    for i in range(3):
        if i:
            time.sleep(.12)
        frames.append(_capture(label))
    checks = [compare(frames[0],f) for f in frames[1:]]
    if not all(m['ok'] and math.hypot(*m['shift_px'])<.45
               and abs(m['rotation_deg'])<.08 for m in checks):
        raise RuntimeError('unstable camera observation: ' + json.dumps(checks))
    return dict(frames[-1],burst=frames)


def baseline():
    # The OV13850 takes several seconds to settle its initial focus and
    # exposure. Hold the stream open before measuring actual stillness.
    warm_start=time.monotonic()
    while time.monotonic()-warm_start<5.:
        _capture('camera warmup')
        time.sleep(.22)
    for attempt in range(1,4):
        observations = []
        for _ in range(6):
            time.sleep(.28)
            observations.append(_capture('still'))
        checks = [compare(observations[0],other) for other in observations[1:]]
        ok = all(m['ok'] and math.hypot(*m['shift_px'])<.45 and abs(m['rotation_deg'])<.08
                 for m in checks)
        if ok:break
    return dict(observations[-1],burst=observations[-3:]),dict(ok=ok,reason='' if ok else 'unstable or unobservable background',
                                attempts=attempt,start=observations[0]['stamp'],end=observations[-1]['stamp'],
                                samples=checks)

def inward_evidence(before,after,quality):
    """Measure one settled forward stroke. Direction is mechanical evidence."""
    result=dict(ok=False,kind='single_stroke',start=before['stamp'],end=after['stamp'])
    first,last=before.get('burst',()),after.get('burst',())
    if not (quality.get('ok') is True and quality.get('end')==before['stamp'] and
            len(first)==len(last)==3 and first[-1]['stamp']==before['stamp'] and
            last[-1]['stamp']==after['stamp']):
        return dict(result,reason='missing post-wrist baseline or endpoint burst')
    stamps=[f['stamp'] for f in (*first,*last)]
    if any(b<=a for a,b in zip(stamps,stamps[1:])):
        return dict(result,reason='non-consecutive endpoint observations')
    fits=[compare(a,b) for a,b in zip(first,last)]
    result['samples']=fits
    if not all(m['ok'] for m in fits):
        return dict(result,reason='background comparison inconclusive')
    shifts=np.array([m['shift_px'] for m in fits])
    center=np.median(shifts,axis=0)
    lengths=np.linalg.norm(shifts,axis=1)
    if (min(lengths)<1.35 or max(lengths)>18. or
            max(np.linalg.norm(shifts-center,axis=1))>.45):
        return dict(result,reason='one-way shift too small or inconsistent')
    return dict(result,ok=True,shift_px=_rounded(center),reason='consistent one-way camera displacement')


def evidence(before, outward, back):
    forward, reverse, closure = (compare(*pair) for pair in
                                 ((before,outward),(outward,back),(before,back)))
    result = dict(ok=False, forward=forward, reverse=reverse, closure=closure)
    if not all(m['ok'] for m in (forward,reverse,closure)):
        return dict(result, reason='background comparison inconclusive')
    f, r, c = (np.array(m['shift_px']) for m in (forward,reverse,closure))
    n, rev = np.linalg.norm(f), np.linalg.norm(r)
    if (min(n,rev)<1.35 or max(n,rev)>18 or f.dot(r)>-.90*n*rev
            or np.linalg.norm(c)>max(.55,.20*n)):
        return dict(result, reason='no resolved out-and-back camera displacement')
    return dict(result,ok=True,reason='coherent out-and-back camera displacement')


if __name__ == '__main__':
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('--baseline',required=True,action='store_true')
    parser.parse_args()
    _,quality=baseline()
    print(json.dumps(quality,ensure_ascii=False),flush=True)
