"""Exclusive owner for an already supported, energized five-axis lamp.
No power-up, no torque/cap/profile writes, no reconnection and no motion on launch.
"""
import os,time,signal,secrets
from servo import bus,read,status,word,names
from jog_test import guard,pack,plan
from lamp_arm import Arm,load,store
from scenes import Controller
from station4 import Station
from powerwatch4 import identify
from scene4 import raised_wrist_entry,health,DESK,FOLDED,FOLD,READ,diff

class Held(Arm):
    five_only=True
    def __init__(self,fd):
        super().__init__(fd,ids=(1,2,3,4,5))
    def preflight(self):
        self.goal=[]
        self.pos=[]
        self.coordinated=True
        self.elbow_window=80
        for i in self.ids:
            s=status(self.fd,i)
            spec=plan[names[i]]
            guard(s['id']==i and s['model']==777 and s['torque']==1 and s['lock']==1
                and not s['moving'] and not s['state'] and 5<=s['volts']<=5.9 and 0<s['temp']<40,'hardware status')
            offset=spec['homing_offset']
            guard(s['min']==spec['range_min'] and s['max']==spec['range_max']
                and read(self.fd,i,31,3)==pack(abs(offset)+(2048 if offset<0 else 0))+bytes(1),'calibration changed')
            ceiling=read(self.fd,i,16,2)
            limit=word(read(self.fd,i,48,2))
            guard(limit in (900,1000) and limit<=word(ceiling)<=1000,'unexpected torque limit')
            self.original[i]=ceiling
            self.runtime_caps[i]=limit
            self.goal.append(word(read(self.fd,i,42,2)))
            self.pos.append(s['pos'])
        guard(len(set(self.runtime_caps.values()))==1,'mixed torque limits')
        self.stock_verified=False
        if self.runtime_caps[3]==1000:
            # Read back the complete factory tuple, not just the RAM cap.
            identify(self.fd)
            self.stock_verified=True
        self.start=self.pos[:]
        self.last=time.monotonic()
        self.check()
        health(self)
        guard(diff(self.start,self.pos)<=3 and
              (diff(self.goal,FOLD)<=5 and diff(self.pos,FOLDED)<=16 or raised_wrist_entry(self) or
               diff(self.goal,READ)<=18 and diff(self.pos,DESK)<=22),'cannot resume from this pose')
    def disabled(self,*a,**kw):
        raise RuntimeError('power and individual register operations are unavailable')
    put=send=engage=release=disabled
    def step(self,dest,amount,caps):
        health(self)
        guard(self.allow() and diff(self.goal,dest)<=3,'cancelled before sync')
        return super().step(dest,amount,caps)

def eligible(previous):
    guard(not previous.get('active') and previous.get('phase') not in
        ('fault','fault_hold','recheck','thermal_review','unmonitored') and
        not previous.get('reason'),'prior owner or fault still present')

def serve(fd,get=load,save=store,clock=time.monotonic,sleep=time.sleep,abort=lambda:False):
    a=Held(fd)
    return serve_held(a,get,save,clock,sleep,abort)
def serve_held(a,get=load,save=store,clock=time.monotonic,sleep=time.sleep,abort=lambda:False,trace=None,on_stall=None):
    c=Controller(a,clock(),get('options.json'))
    c.mode=c.phase='read'
    def current():
        return get('scene-request.json')
    station=Station(c,secrets.token_hex(12),current,lambda:get('options.json'),lambda:get('target.json'),clock)
    def allow():
        cfg=get('options.json')
        return (not abort() and not station.tripped and station.run and not station.run.finished
                and current()==station.run.command and cfg['mode']=='auto' and cfg['intent']=='show4'
                and cfg.get('show4_token')==station.run.command['seq'])
    a.allow=allow
    last=-10
    phase=''
    try:
        while not abort():
            t=clock()
            good=True
            running=station.run
            running_command=dict(station.run.command) if station.run else None
            if station.tripped:
                try:
                    # Tripped owner polls after a blocking diagnostic or a missed
                    # read; the trajectory is already latched off.
                    a.last=clock()
                    a.check()
                    if station.relief.get('relief_status')=='interrupted' and not a.expected:
                        station.relief['relief_confirmed_ticks']=a.goal[2]-before
                except Exception:good=False
            else:
                try:station.cycle()
                except Exception as exc:
                    good=False
                    print('motion stopped',exc,flush=True)
            elbow_stopped = station.tripped and phase != 'fault_hold' and c.reason == 'elbow did not catch up'
            if elbow_stopped:
                station.relief['fault_trigger'] = dict(reason=c.reason, axis=3, target=a.goal[2],
                                                      position=a.pos[2], load=a.current_load[2])
            if trace and (station.run or c.phase!=phase):
                report=station.status()
                io=getattr(running,'motion_io',None)
                if isinstance(io,dict) and io:
                    report['motion_io']=io
                trace(t,report)
            if on_stall and elbow_stopped:
                command=running_command
                before=a.goal[2]
                station.relief.update(relief_status='review',relief_confirmed_ticks=0)
                def cancelled():
                    cfg=get('options.json')
                    guard(not abort() and command and command==current() and command['cmd']=='show4'
                          and cfg['mode']=='auto' and cfg['intent']=='show4' and command['seq']==cfg['show4_token']
                          and command['session']==station.session and command['seq']==station.last_seq,'cancelled')
                try:
                    cancelled()
                    on_stall(a,station.status(),cancelled)
                    a.last=clock()
                    a.check()
                    cancelled()
                    good=True
                    station.relief.update(relief_status='verified',relief_confirmed_ticks=a.goal[2]-before)
                    c.reason='已减小肘部偏差，保持承重'
                except Exception as exc:
                    good=False
                    changed=current()
                    station.relief.update(relief_status='interrupted',relief_detail=str(exc))
                    if changed.get('cmd') in ('dark','stop') and changed.get('session')==station.session:
                        station.relief['stop_ack_seq']=changed['seq']
                    print('relief check:',exc,flush=True)
                if trace:
                    trace(clock(),station.status())
            if clock()-last>.1 or c.phase!=phase:
                h=station.status()
                h['feedback_valid']=good
                if not good:h['torque_on']=[]
                phase=c.phase
                save('scene-state.json',h)
                last=clock()
            period=.02 if station.run else .11
            sleep(max(.001,t+period-clock()))
    finally:
        h=station.status()
        h.update(active=False,ready4=False,feedback_valid=False,torque_on=[])
        save('scene-state.json',h)

def previous_owner():
    previous=load('scene-state.json')
    if previous.get('active') and previous.get('controller')=='gaze4':
        from trajectory4 import GAZE,GAZE_FEEDBACK
        request=load('scene-request.json')
        guard(previous['phase']=='pause' and not previous['reason'] and previous['feedback_valid']
              and previous['five_only'] and previous['ids']==list(range(1,6))
              and previous['seq']==request['seq'] and request['cmd']=='gaze4'
              and previous['session']==request['session'] and previous['torque_on']==[1]*5
              and previous['actual_caps']==[1000]*5 and previous['goals']==GAZE
              and diff(previous['ticks'],GAZE_FEEDBACK)<=4 and 0<=time.time()-previous['at']<3
              and previous['pid']>1 and not os.path.exists('/proc/'+str(previous['pid'])),
              'previous gaze owner still active or pose changed')
        return
    eligible(previous)
def serve_recorded(a, *, get=load, save=None, clock=None, sleep=time.sleep, abort=lambda:False):
    # Both the cold and already-held entrances use the same motion trace and
    # measured-stall rollback. The caller retains exclusive serial ownership.
    if save is None:save=store
    if clock is None:clock=time.monotonic
    from lamp_arm import BASE
    import json
    log=BASE/'offline/v4/records'/('show-'+str(time.time_ns())+'.jsonl')
    fields=('at','phase','moves','seq','ticks','goals','load','feedback','volts',
            'temps','torque_on','actual_caps','reason','pan_steps','track_samples','person_seen')
    with log.open('x',encoding='utf8') as stream:
        last_sensor_event=None
        def trace(t,h):
            nonlocal last_sensor_event
            row={key:h[key] for key in fields}
            event=h.get('last_anomaly')
            if event and event!=last_sensor_event:
                row['sensor_anomaly']=event
                last_sensor_event=event
            for key in ('nods','planned_nods','greeted','motion_io','fault_trigger','relief_status',
                        'relief_confirmed_ticks','relief_detail'):
                if key in h:row[key]=h[key]
            row['mono']=t
            print(json.dumps(row,separators=(',',':')),file=stream)
            if h['phase'] in ('read','fault_hold'):stream.flush()
        def on_stall(arm,status,cancelled):
            from unwind4 import measured_stall,relieve
            from powerwatch4 import sample
            record=[json.loads(line) for line in log.read_text().splitlines()]
            previous=sample(arm.fd)
            original=measured_stall(arm,status,previous,record)
            def report(snapshot,phase,reason):
                row=dict(status,**{k:snapshot[k] for k in ('at','ticks','goals','volts','temps','load','feedback','torque_on','actual_caps')})
                trace(clock(),dict(row,phase=phase,reason=reason))
                row.update(phase='fault_hold',feedback_valid=True,ready4=False,reason='正在减少肘部偏差')
                save('scene-state.json',row)
            def sent(target):
                arm.goal[2]=target
                arm.expected[3]=pack(target)+pack(0)+pack(16)
            relieve(arm.fd,previous,original,cancelled,report,sent=sent)
        return serve_held(a,get=get,save=save,clock=clock,sleep=sleep,abort=abort,trace=trace,on_stall=on_stall)

def main():
    done=False
    def stop(*_):
        nonlocal done
        done=True
    signal.signal(signal.SIGINT,stop)
    signal.signal(signal.SIGTERM,stop)
    previous_owner()
    with bus() as fd:
        previous_owner()
        a=Held(fd)
        serve_recorded(a,abort=lambda:done)

if __name__=='__main__':main()
