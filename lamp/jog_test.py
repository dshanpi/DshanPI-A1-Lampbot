"""One SO101 joint at a time, 23 encoder ticks toward midrange and back."""
from servo import bus, read, request, status, names, word
from pathlib import Path
import argparse, signal, time, math, json, hashlib, os
BASE=Path(__file__).resolve().parent
cal=(BASE/'calibration/lamp5.json').read_bytes()
if hashlib.sha256(cal).hexdigest()!='e36926c724385f4bef341ee73c0aec8c0a85125a323896d64730aa2e56287a6b':
    raise ValueError('Calibration changed')
plan=json.loads(cal)
DT=360/4096
def guard(ok,reason):
    if not ok: raise RuntimeError(reason)
def pack(n):return n.to_bytes(2,'little')
def safe_state(fd,i):
    s=status(fd,i)
    guard(s['id']==i and s['model']==777 and s['lock']==1 and not s['torque'] and not s['moving'] and not s['state'],s)
    guard(4.8<=s['volts']<=5.9 and s['temp']<46,s)
    if i<6:
        cfg=plan[names[i]]
        off=cfg['homing_offset']
        guard((s['min'],s['max'])==(cfg['range_min'],cfg['range_max']),s)
        guard(read(fd,i,31,3)==pack(abs(off)+(2048 if off<0 else 0))+b'\0','mode/offset changed')
        guard(s['min']+36<=s['pos']<=s['max']-36,s)
    return s
def stop(fd,i):
    for _ in range(4):
        try:
            request(fd,i,3,[40,0])
            if read(fd,i,40,1)==b'\x00':return
        except Exception:
            time.sleep(.04)
    raise RuntimeError('TORQUE OFF NOT CONFIRMED')
def jog(fd,i,report):
    guard(1<=i<=5,'axis')
    pre={j:safe_state(fd,j) for j in range(1,7)}
    s=pre[i]
    start=s['pos']
    direction=1 if start<(s['min']+s['max'])/2 else -1
    goal=start+direction*23
    old=word(read(fd,i,48,2))
    guard(0<old<=1000,'torque limit')
    cap=min(300,old)
    guard(abs(word(read(fd,i,56,2))-start)<=2,'not stationary')
    report.update(start=start,goal=goal,original_limit=old,cap=cap,samples=[])
    print('start',i,names[i],start,'->',goal,'->',start,flush=True)
    t0=time.monotonic()
    def write(addr,data):
        guard((addr,len(data)) in ((40,1),(41,7),(48,2)),addr)
        ack=request(fd,i,3,[addr,*data])
        guard(not ack or ack==bytes([255,255,i,2,0,253-i]),('write ack',ack.hex()))
        guard(read(fd,i,addr,len(data))==data,('write mismatch',addr))
    def position(p):
        guard(min(start,goal)<=p<=max(start,goal) and s['min']+35<p<s['max']-35,'target')
        write(41,bytes([3])+pack(p)+pack(0)+pack(60))
    def measure(target,phase):
        d=read(fd,i,56,17)
        guard(d is not None,'timeout')
        p=word(d[:2]);load=word(d[4:6])&1023
        cur=word(d[13:15])&32767
        report['samples'].append([round(time.monotonic()-t0,3),phase,target,p,d[6]/10,d[7],load,cur,d[9],word(d[11:13])])
        guard(abs(word(d[11:13])-target)<=5, ("internal target drift",report["samples"][-1]))
        guard(d[9]==0 and 46<=d[6]<=59 and d[7]<46 and load<480,report['samples'][-1])
        guard(-5<=(p-start)*direction<=30 and abs(target-p)<=24 and s['min']+20<p<s['max']-20,report['samples'][-1])
        guard(time.monotonic()-t0<10,'timeout')
        return p
    def watch(target,phase,secs):
        until=time.monotonic()+secs
        while True:
            p=measure(target,phase)
            if time.monotonic()>=until:return p
            time.sleep(.018)
    try:
        write(48,pack(25))
        position(start)
        if read(fd,i,40,1)==b'\x00':write(40,b'\x01')
        guard(read(fd,i,40,1)==b'\x01' and word(read(fd,i,48,2))<=cap,'enable/limit')
        watch(start,'hold',.20)
        write(48,pack(cap))
        watch(start,'hold',.12)
        for a,b,phase in ((start,goal,'out'),(goal,start,'back')):
            for k in range(1,13):
                p=round(a+(b-a)*k/12)
                position(p)
                watch(p,phase,.12)
            reached=watch(b,phase,.48)
            report[phase]=reached
            guard(abs(reached-b)<=21,('following error',phase,reached,b))
    finally:
        stop(fd,i)
        report['torque_off']=True
        if word(read(fd,i,48,2))!=old:write(48,pack(old))
    time.sleep(.55)
    final={j:safe_state(fd,j)['pos'] for j in range(1,7)}
    report['end']=final[i]
    report['other_delta']={j:final[j]-pre[j]['pos'] for j in final if j!=i}
    guard(max(abs(x) for x in report['other_delta'].values())<=22,report['other_delta'])
    guard(abs(final[i]-start)<=14,('released position',start,final[i]))
    report['passed']=abs(report['out']-goal)<=10 and abs(report['back']-start)<=10
    report['motion_ticks']=direction*(start*-1+report['out'])
def interrupt(*_):raise InterruptedError('stop')
if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('axis',type=int,choices=range(1,6))
    i=ap.parse_args().axis
    signal.signal(signal.SIGTERM,interrupt)
    report=dict(axis=i,passed=False)
    d=BASE/'jog-results'
    d.mkdir(exist_ok=True)
    f=d/f'{time.time_ns()}-axis{i}.json'
    try:
        with bus() as fd:jog(fd,i,report)
    except BaseException as e:
        report['error']=str(e)
        raise
    finally:
        f.write_text(json.dumps(report,indent=1))
        print(f.name,{k:v for k,v in report.items() if k!='samples'},flush=True)
        if report.get('samples'):
            rows=report['samples']
            print('pos min/max',min(x[3] for x in rows),max(x[3] for x in rows),'min voltage',min(x[4] for x in rows),'max load',max(x[6] for x in rows),'max current raw',max(x[7] for x in rows))
