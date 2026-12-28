"""One explicitly authorized cold start at this lamp's observed position.
1..5 only. No torque-off, EEPROM writes, fresh motion after a trip, or boot trigger.
"""
import time,signal,json,sys,secrets,os
from math import ceil
from pathlib import Path
from lamp_arm import Arm,guard,load,store,BASE,pack
from servo import bus,word,names
from jog_test import plan
from powerwatch4 import sample as power_sample,identify,read_exact,IDS,resting
from witness_direct4 import healthy_group,short_group
from exit4 import Reverse,check_target,first_target,identified,idle_tolerance,same_support,REBOOT_REST,REST,END
import fold_assist4
from scene4 import health,fold_entry
from owner4 import serve_held
START=list(REST)

def sample(fd):
    return power_sample(fd,capture_wrist5=True)

def clear(h):
    return resting(h) and identified(h['ticks']) and h['raw_goals']==[0]*5
def authorize(h,now,seq):
    guard(h.get('controller')=='observe4' and h['seq']==seq and h['active'] and h['feedback_valid']
        and 0<=now-h['at']<1.5 and h['clean']>=500 and h['clean_seconds']>=60 and clear(h),'no verified cold start')

def verify_resume_source(h,source):
    q,p=h['raw_goals'],h['ticks']
    guard(identified(source) and len(p)==len(q)==5 and h['goals']==q and
          h['locked']==h['torque_on']==[1]*5 and h['actual_caps']==[240,300,300,300,300],
          'cold inward hold registers')
    origin=q[:]
    origin[2]=source[2]
    guard(identified(origin) and all(abs(q[k]-source[k])<=n for k,n in ((0,8),(1,2),(3,2),(4,10)))
          and all(abs(p[k]-q[k])<=8 for k in (0,1,3,4))
          and END<=q[2]<=first_target(source) and q[2]-3<=p[2]<=min(source[2],q[2]+30),
          'cold inward hold position')
    guard(len(h['feedback'])==5 and all(len(r)==6 and r[0]==g and not r[1] and not any(r[4:])
          for r,g in zip(h['feedback'],q)) and len(h['load'])==5
          and all(0<=v<=limit for v,limit in zip(h['load'],(140,179,270,179,140)))
          and len(h['temps'])==len(h['volts'])==5 and 0<min(h['temps'])<=max(h['temps'])<38
          and 5<=min(h['volts'])<=max(h['volts'])<=5.9,'cold inward hold feedback')
    return True


class Cold(Arm):
    five_only=True
    stock_verified=False
    inward_complete=False
    def __init__(self,fd,cancel,publish):
        self.cancel=cancel
        self.publish=publish
        self.last_review=-100.
        super().__init__(fd,ids=IDS)
    def preflight(self):
        self.hardware=identify(self.fd)
        self.start=None
        self.present=set()
        self.runtime_caps=dict.fromkeys(IDS,1000)
        self.original=dict.fromkeys(IDS,pack(1000))
        self.coordinated=True
        self.elbow_window=80
        self.last=time.monotonic()
        low=high=None
        for _ in range(10):
            self.cancel()
            h=sample(self.fd)
            p=h['ticks']
            guard(clear(h),'changed during handover')
            if low is None:low,high=p[:],p[:]
            for k in range(5):
                low[k],high[k]=min(low[k],p[k]),max(high[k],p[k])
                guard(high[k]-low[k]<=idle_tolerance(p,k),'changed during handover')
            self.publish(h,'recheck')
            time.sleep(.022)
        self.start=p[:]
        self.goal=p[:]
        self.pos=p[:]
        self.last=time.monotonic()

    def disabled(self,*a,**kw):raise RuntimeError('individual motor controls disabled')
    put=release=send=engage=disabled
    def write(self,i,r,data):
        guard(not self.inward_complete and i in IDS and r in (41,48),'register')
        if r==48:
            v=word(data)
            guard(len(data)==2 and (v==25 and i not in self.present or
                v==(240 if i==1 else 300) and self.runtime_caps[i]==25 and i in self.present or
                v==1000 and self.restoring and self.runtime_caps[i] in (240,300)),'limit stage')
        else:
            guard(data[:1]==bytes([2]) and data[3:]==pack(0)+pack(16),'position packet')
            q=self.goal[:]
            q[i-1]=word(data[1:3])
            spec=plan[names[i]]
            guard(spec['range_min']<=q[i-1]<=spec['range_max'],'EEPROM target range')
            if i==3:check_target(self.start,self.goal,q,self.pos,getattr(self,'assist_shoulder',None))
            elif i==2 and getattr(self,'assist_endpoint',None) is not None:
                guard(self.present==set(IDS) and q[1]==self.goal[1]+1<=self.assist_endpoint
                      and q[1]-self.pos[1]<=20,'shoulder assist direction or tracking')
            else:guard(i not in self.present and q==self.goal and self.pos[i-1]==q[i-1],'support moved')
        self.cancel()
        Arm.put(self,i,r,data)
        if r==48:self.runtime_caps[i]=v
        else:
            self.goal=q
            self.present.add(i)
            self.steps+=1
    def inspect(self,h=None):
        if h is None:h=sample(self.fd)
        self.publish(h,'inward')
        self.pos=h['ticks']
        self.current_load=h['load']
        self.torque[:5]=h['torque_on']
        self.temp=h['temps'];self.volts=h['volts']
        self.active_caps=h['actual_caps'];self.feedback=h['feedback']
        guard(h['locked']==[1]*5 and 0<min(self.temp)<=max(self.temp)<38 and max(self.volts)<=5.9,'sensor or temperature')
        for k,i in enumerate(IDS):
            r=self.feedback[k]
            guard(not r[4] and self.torque[k]==int(i in self.present) and self.active_caps[k]==self.runtime_caps[i],'status')
            if i in self.present:
                guard(h['raw_goals'][k]==self.goal[k] and abs(r[0]-self.goal[k])<=4,'unexpected target')
            else:
                guard(abs(self.pos[k]-self.start[k])<=idle_tolerance(self.start,k)
                      and not r[1] and not r[5] and r[0]==self.pos[k],'unpowered joint changed')
            if i==2 and getattr(self,'assist_shoulder',None) is not None:
                guard(-4<=self.goal[k]-self.pos[k]<=20 and self.current_load[k]<180,'shoulder assist feedback')
            elif i!=3:guard(abs(self.pos[k]-self.start[k])<=8 and self.current_load[k]<180,'support drift')
        guard(self.start[2]>=self.pos[2]>=self.goal[2]-3 and self.pos[2]-self.goal[2]<=30 and self.current_load[2]<=270,'elbow lag or load')
        return h
    def confirm_review_motion(self,h,fresh,elapsed):
        for key in ('goals','raw_goals','torque_on','actual_caps','locked'):
            guard(fresh[key]==h[key],'joint changed during voltage review: '+key)
        # The only active travel here is the elbow's previously issued inward
        # command at 16 ticks/s. Allow one extra count for encoder rounding.
        for k,(before,after) in enumerate(zip(h['feedback'],fresh['feedback'])):
            p,new=h['ticks'][k],fresh['ticks'][k]
            guard(before[0]==after[0] and not before[4] and not after[4]
                  and not after[1] and not after[5],'joint did not settle during voltage review')
            if k==2 and before[5]==1:
                goal=self.goal[k]
                guard(3 in self.present and h['torque_on'][k]==1 and not self.inward_complete
                      and h['raw_goals'][k]==before[0]==goal<self.start[k]
                      and (before[1]==0 or before[1]&0x8000)
                      and goal<=new<=p<=self.start[k] and p-new<=ceil(16*elapsed)+1,
                      'elbow moved outside issued inward travel during voltage review')
            else:
                guard(new==p and not before[1] and not before[5],'joint changed during voltage review')
    def poll(self):
        self.cancel()
        now=time.monotonic()
        guard(0<=now-self.last<.2,'poll gap')
        h=self.inspect()
        self.last=now
        low=[k+1 for k,v in enumerate(self.volts) if v<4.9]
        if not low:return h
        review=dict(at=h['at'],axes=low,trigger=h)
        fresh=None
        try:
            guard(len(low)==1 and low[0] in (4,5) and min(h['volts'])>=4.5,
                  'severe or multiple voltage anomalies '+str(h['volts']))
            guard(now-self.last_review>2,'recurring wrist voltage')
            self.last_review=now
            review['short']=short_group(self.fd,low[0],self.cancel,time,read_exact)
            guard(healthy_group(review['short']),'independent wrist voltage or status did not recover')
            self.cancel()
            fresh=sample(self.fd)
            review['confirmation']=fresh
            self.inspect(fresh)
            guard(min(fresh['volts'])>=5,'full-frame voltage did not recover '+str(fresh['volts']))
            elapsed=time.monotonic()-now
            guard(0<=elapsed<.2,'voltage review exceeded control interval')
            self.confirm_review_motion(h,fresh,elapsed)
            self.cancel()
        except Exception as exc:
            review.update(result='stopped',error=str(exc))
            self.publish(dict(fresh if fresh is not None else h,voltage_review=review),'recheck')
            raise
        review['result']='recovered'
        self.publish(dict(fresh,voltage_review=review),'recheck')
        # Keep the real control clock: the inward planner consumes at most
        # one encoder step per tick even if the readback took extra time.
        return fresh
    def aligned(self):
        guard(self.present==set(IDS) and self.goal==[self.start[0],getattr(self,'assist_shoulder',self.start[1]),END,*self.start[3:]]
             and 3077<=self.pos[2]<=3108 and self.pos[2]-self.goal[2]<=28
             and max(self.current_load)<245 and min(self.volts)>=5.0 and
             all(r[0]==v and r[4:]==[0,0] for r,v in zip(self.feedback,self.goal)),'entry not settled')
    def approach(self):
        self.restoring=False
        for i in (1,2,4,5,3):
            self.poll()
            self.write(i,48,pack(25))
            self.poll()
            k=i-1
            actual=word(read_exact(self.fd,i,56,2))
            guard(abs(actual-self.start[k])<=idle_tolerance(self.start,k),'drift')
            if actual!=self.start[k]:
                # Take up a stationary, unloaded pan/roll at its fresh encoder.
                # This is the only update to that axis's origin before torque.
                candidate=self.start[:]
                candidate[k]=actual
                guard(identified(candidate),'outside verified folded pose')
                self.start[k]=self.goal[k]=self.pos[k]=actual
            dest=first_target(self.start) if i==3 else self.start[i-1]
            self.write(i,41,bytes([2])+pack(dest)+pack(0)+pack(16))
            time.sleep(.04)
            self.poll()
            self.write(i,48,pack(240 if i==1 else 300))
            self.poll()
        self.continue_inward()

    def continue_inward(self):
        path=Reverse(self.start,time.monotonic())
        while not path.done:
            t=time.monotonic()
            h=self.poll()
            gain=next_shoulder_gain(self,h,path,t)
            if gain:
                from cold_shoulder4 import relieve
                relieve(self,h,gain)
                path=Reverse(self.start,time.monotonic(),self.assist_shoulder)
                path.best=self.pos[2]
                continue
            q=path.tick(t,self.pos,self.goal,self.current_load,self.feedback[2][0])
            if fold_assist4.measured_entry(h):
                fold_assist4.proceed(self,h)
                return
            if q:
                self.write(3,41,bytes([2])+pack(q[2])+pack(0)+pack(16))
            time.sleep(max(.002,t+.020-time.monotonic()))
        for _ in range(30):
            self.poll()
            self.aligned()
            time.sleep(.026)
        # Restore only the original volatile register, with zero additional
        # travel requested, after actual travel and stable hold are verified.
        self.restoring=True
        for i in (1,2,4,5,3):
            self.poll();self.aligned()
            self.write(i,48,self.original[i])
            self.poll();self.aligned()
        self.stock_verified=True
        self.cold_origin=tuple(self.start)
        self.inward_complete=True
        self.last=time.monotonic()
        self.check()
        health(self)
        guard(fold_entry(self),'fold moved')
    def step(self,dest,amount,caps):
        health(self)
        guard(self.inward_complete and self.allow() and max(abs(x-y) for x,y in zip(dest,self.goal))<=3,'motion gate')
        return super().step(dest,amount,caps)

def next_shoulder_gain(arm,h,path,t):
    if not same_support(arm.start,REBOOT_REST):return 0
    p,q=h['ticks'],h['raw_goals']
    if (not .68<=t-path.progress<1.05 or not 20<=p[2]-q[2]<=30
            or p[2]>min(arm.start[2]-2,path.best) or h['load'][2]>250
            or any(r[0]!=target or r[1] or r[4] or r[5] for r,target in zip(h['feedback'],q))):
        return 0
    raised=q[1]-arm.start[1]
    # Subsequent stages demand real signed progress comparable to the
    # archived shoulder/climb/unweight captures, not completion of a timer.
    if raised==0 and 3134<=p[2]<=3154 and abs(p[1]-q[1])<=3 and h['load'][1]<45:return 29
    if raised==29 and 3110<=p[2]<=3139 and p[1]>=arm.start[1]+18:return 46
    if raised==75 and 3108<=p[2]<=3123 and p[1]>=arm.start[1]+62:return 30
    return 0


class HeldInward(Cold):
    def __init__(self,fd,check,publish,frame,source):
        self.resume_frame,self.resume_source=frame,source
        super().__init__(fd,check,publish)

    def preflight(self):
        self.cancel()
        verify_resume_source(self.resume_frame,self.resume_source)
        self.hardware=identify(self.fd)
        self.cancel()
        h=sample(self.fd)
        verify_resume_source(h,self.resume_source)
        guard(h['raw_goals']==self.resume_frame['raw_goals'] and
              max(abs(x-y) for x,y in zip(h['ticks'],self.resume_frame['ticks']))<=1,
              'cold inward hold changed during takeover')
        self.start=h['raw_goals'][:]
        self.start[2]=self.resume_source[2]
        self.goal=h['raw_goals'][:]
        self.present=set(IDS)
        self.runtime_caps=dict(zip(IDS,h['actual_caps']))
        self.original=dict.fromkeys(IDS,pack(1000))
        self.coordinated=True
        self.elbow_window=80
        self.restoring=False
        self.last=time.monotonic()
        self.inspect(h)
        self.cancel()


def resume_cold(fd,check,publish,frame,source):
    arm=HeldInward(fd,check,publish,frame,source)
    arm.continue_inward()
    return arm


def main(token):
    req=load('scene-request.json')
    guard(req['cmd']=='cold4' and req['session']==token and 0<=time.monotonic()-req['stamp']<4,'expired')
    authorize(load('scene-state.json'),time.time(),req['prior'])
    done=False
    def halt(*_):
        nonlocal done
        done=True
    signal.signal(signal.SIGINT,halt)
    signal.signal(signal.SIGTERM,halt)
    def cancel():
        guard(not done and load('scene-request.json')==req and load('options.json')['mode']=='auto','cancelled')
    path=BASE/'offline/v4/records'/('inward-'+str(req['seq'])+'.jsonl')
    with bus() as fd,path.open('x') as out:
        saved=-1
        steps=0
        previous=None
        def publish(h,phase,reason=''):
            nonlocal saved,steps,previous
            meta=dict(active=True,five_only=True,controller='cold4',ids=list(IDS),pid=os.getpid(),
                mode='pause',phase=phase,moves=0,light='sensor',tracking=False,following=False,
                session=token,seq=req['seq'],reason=reason,feedback_valid=True)
            if h['goals']!=previous:
                steps+=int(previous is not None)
                previous=h['goals'][:]
            meta['moves']=steps
            h=dict(h,**meta)
            if phase!='fault_hold':print(json.dumps(h,separators=(',',':')),file=out)
            if time.monotonic()-saved>.11:
                store('scene-state.json',h)
                saved=time.monotonic()
                out.flush()
        try:
            cancel()
            a=Cold(fd,cancel,publish)
            a.approach()
            cancel()
            print('entry confirmed',a.pos,a.goal,a.current_load,a.active_caps,flush=True)
            out.flush()
            def trace(t,h):
                row={k:h[k] for k in ('at','seq','phase','ticks','goals','load','torque_on','volts','temps','actual_caps','feedback','moves','reason','person_seen','track_samples','pan_steps','error_px')}
                row['mono']=t
                if h.get('centering'):row['center_error']=h['centering'].get('raw_error')
                print(json.dumps(row,separators=(',',':')),file=out)
                if h['phase'] in ('fault_hold','read'):out.flush()
            serve_held(a,abort=lambda:done,trace=trace)
            return
        except Exception as exc:
            import traceback
            traceback.print_exc()
            reason=str(exc)
            out.flush()
        while not done:
            try:publish(sample(fd),'fault_hold',reason)
            except Exception:pass
            time.sleep(.14)
if __name__=='__main__':main(sys.argv[1])
