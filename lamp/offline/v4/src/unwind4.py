"""Relieve new elbow deflection after a motion stall, while supporting the lamp."""
import json, os, signal, sys, time
from lamp_arm import BASE,guard,load,store,within
from powerwatch4 import IDS,identify,independent,sample
from servo import bus,sync_positions
from trajectory4 import diff,ramp

def infer(trace,h):
    events=[r for r in trace if r.get('seq')==h['seq']]
    guard(len(events)>20 and events[-1]['reason']==h['reason'] and events[-1]['phase']=='fault_hold'
          and events[-1]['goals']==h['goals'] and events[-1]['ticks']==h['ticks'],'incomplete stall trace')
    rise=[r for r in events if r['phase']=='rise']
    guard(h['reason']=='elbow did not catch up' and all(row['phase'] in ('rise','recheck') for row in events[:-1]),'not a continuous rise')
    guard(len(rise)>20,'missing rise frames')
    pos=h['ticks'][2]
    original=rise[0]['goals'][2]
    current=h['goals'][2]
    guard(all(r['ticks'][2]==pos and r['torque_on']==[1]*5 and r['actual_caps']==[1000]*5 for r in rise)
          and 5<=original-current<=22 and 12<=pos-original<=32
          and h['load'][2]>=rise[0]['load'][2]+50,'not a stationary increase in load')
    return original
def measured_stall(arm,status,frame,trace):
    guard(arm.stock_verified and status['torque_on']==[1]*5,'relief configuration')
    guard(frame['goals']==status['goals'] and frame['ticks']==status['ticks'],'changed pose')
    guard(any(diff(frame['ticks'],measured)<=3 for measured in
              ([2025,1576,2923,2324,2633],[2019,1491,2942,2616,2645])),
          'unmeasured relief posture')
    return infer(trace,status)

def authorize(h, fresh=True):
    guard(h.get('active') and h.get('feedback_valid') and h.get('five_only') and h['stock_verified']
          and h['phase']=='fault_hold' and h['reason']=='elbow did not catch up' and h['controller']=='V4'
          and (not fresh or 0<=time.time()-h['at']<1.8) and h['torque_on']==[1]*5 and h['actual_caps']==[1000]*5,
          'needs supervised stationary feedback')
def validate(h,pose,q):
    guard(h['torque_on']==h['locked']==[1]*5 and h['actual_caps']==[1000]*5 and h['raw_goals']==q
          and h['goals']==q and within(h['ticks']) and within(q) and diff(h['ticks'],pose)<=3
          and 0<min(h['temps'])<=max(h['temps'])<39 and 4.9<=min(h['volts'])<=max(h['volts'])<=5.9
          and h['load'][2]<415 and all(v<=m for v,m in zip(h['load'],[150,235,415,225,100]))
          and all(not r[4] and abs(r[0]-g)<=1 for r,g in zip(h['feedback'],q)),'changed while relieving')
def relieve(fd,prev,goal,cancel,publish,sent=None):
    identify(fd)
    q=prev['goals'][:]
    pose=prev['ticks']
    start=q[2]
    began=last=time.monotonic()
    rest=None
    while time.monotonic()-began<5:
        cancel()
        h=sample(fd)
        if min(h['volts'])<4.9:
            publish(h,'recheck','')
            axis=1+h['volts'].index(min(h['volts']))
            guard(axis in (4,5) and min(h['volts'])>=4.5,'supply')
            guard(all(5<=v<=5.9 and 0<t<38 and not e for v,t,e,_ in independent(fd,axis)),'supply repeated')
            continue
        validate(h,pose,q)
        now=time.monotonic()
        publish(h,'relieve','')
        allowed=start+round((goal-start)*ramp((now-began-.35)/2.4))
        if q[2]<allowed and h['feedback'][2][0]==q[2]:
            cancel()
            target=q[2]+1
            guard(target<=goal and target<=h['ticks'][2]-10,'holding margin')
            sync_positions(fd,{3:target},{3:16})
            q[2]=target
            if sent:sent(target)
        elif (q[2]==goal and now-began>=3 and h['load'][2]<prev['load'][2]-40 and
              all(row[0]==g and not row[1] and not row[5] for row,g in zip(h['feedback'],q))):
            if rest is None:rest=now
            if now-rest>=.25:
                cancel()
                return
        else:rest=None
        time.sleep(max(.002,now+.025-time.monotonic()))
    raise RuntimeError('relief not confirmed')
def main():
    request=load('scene-request.json')
    prev=load('offline/v4/records/unwind-source.json')
    reviewing=request.get('review') is True
    authorize(prev,fresh=not reviewing)
    guard(request['cmd']=='unwind4' and request['prior']==prev['seq'] and
          0<=time.monotonic()-request['stamp']<4,'expired')
    prior=load('scene-state.json')
    if reviewing:
        guard(prior['controller']=='unwind4' and prior['reason']=='supply' and prior['moves']==0
              and prior['seq']==request['stopped_seq'] and prior['goals']==prev['goals']
              and prior['phase']=='fault_hold' and 0<=time.time()-prior['at']<1.5
              and diff(prior['ticks'],prev['ticks'])<=2 and not os.path.exists('/proc/'+str(prior['pid'])),
              'earlier relief already moved or state changed')
    else:
        guard(not prior['active'] and prior['reason']==prev['reason'] and prior['seq']==prev['seq']
              and prior['pid']==prev['pid'],'previous owner')
    log=[json.loads(line) for line in (BASE/'offline/v4/records'/('show-'+str(int(request['trace']))+'.jsonl')).read_text().splitlines()]
    goal=infer(log,prev)
    stopped=False
    def stop(*args):
        nonlocal stopped
        stopped=True
    signal.signal(signal.SIGINT,stop)
    signal.signal(signal.SIGTERM,stop)
    def cancel():guard(not stopped and load('scene-request.json')==request,'cancelled')
    dest=BASE/'offline/v4/records'/('unwind-'+str(request['seq'])+'.jsonl')
    with bus() as fd,dest.open('x') as stream:
        def publish(h,phase,reason):
            data=dict(h,pid=os.getpid(),controller='unwind4',active=True,five_only=True,feedback_valid=True,
                phase=phase,reason=reason,mode='pause',ids=list(IDS),moves=h['goals'][2]-prev['goals'][2],
                seq=request['seq'],session=request['session'],light='sensor',tracking=False,following=False)
            store('scene-state.json',data)
            if phase in ('relieve','recheck'):
                print(json.dumps({k:v for k,v in data.items() if k!='session'},separators=(',',':')),file=stream)
        try:
            if reviewing:
                identify(fd)
                for i in (4,5):
                    guard(all(5<=v<=5.9 and 0<t<38 and not e and not m
                              for v,t,e,m in independent(fd,i)),'wrist confirmation')
                for _ in range(36):
                    cancel()
                    snapshot=sample(fd)
                    validate(snapshot,prev['ticks'],prev['goals'])
                    guard(min(snapshot['volts'])>=5 and all(not row[5] for row in snapshot['feedback']),'review')
                    time.sleep(.05)
            relieve(fd,prev,goal,cancel,publish)
            message='已减小肘部偏差，保持承重'
        except Exception as exc:message=str(exc)
        stream.flush()
        while not stopped:
            try:publish(sample(fd),'fault_hold',message)
            except Exception:pass
            time.sleep(.12)
if __name__=='__main__':main()
