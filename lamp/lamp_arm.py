"""A1 motion profiles and guarded serial I/O. Axis numbers in the driver are 1-based."""
import time,json,math,signal
from pathlib import Path
from servo import sync_positions,bus,read,status,request,word
from jog_test import guard,pack,safe_state,stop,plan
BASE=Path(__file__).resolve().parent
# This lamp's register 15 was read back as 40, in tenths of a volt.
WRIST5_LOW_ALARM_RAW=40
def load(name):return json.loads((BASE/name).read_text())
def store(name,obj):
    path=BASE/name
    tmp=path.with_suffix('.writing')
    tmp.write_text(json.dumps(obj,ensure_ascii=False)+'\n')
    tmp.replace(path)
def cal(name):return load('calibration/'+name+'.json')
RANGE=cal('follow-range-1798164938')
CENTER=cal('follow-center-1798164817')
POSES={'standby':cal('standby-draft-1798164668')['ticks'],
       'read':cal('lighting-draft-1798164479')['ticks'],
       'look':cal('look-at-person-draft-1798164539')['ticks'],
       'follow':CENTER['ticks']}
HOME=POSES['follow'][0]
RETURN=cal('test-return-1798165980')['ticks']
guard(RETURN==[2016,1034,3153,2778,2649],'回归记录不匹配')
# Preserve the manually measured sample. Never drive the elbow to 3153.
RETURN_SAFE=RETURN[:]
RETURN_SAFE[2]=POSES['standby'][2]
D=360/4096
LOW=RANGE['ticks']['right']
HIGH=RANGE['ticks']['left']
guard(RANGE['ticks']==dict(left=2953,center=HOME,right=894) and HOME==2019,'wrong lamp profile')
guard(plan['shoulder_pan']['range_min']+36<LOW<HOME<HIGH<plan['shoulder_pan']['range_max']-36,'bad pan range')
BOUNDS=[(LOW,HIGH),(940,1810),(1960,3110),(2280,3230),(2440,2710)]
def within(p):
    return len(p)==5 and all(type(x)==int and lo<=x<=hi for x,(lo,hi) in zip(p,BOUNDS))
for pose in POSES.values():guard(within(pose),'unexpected teach point')
# Measured unfolded starting point, separate from the teaching poses.
ENTRY=[2093,1615,1967,2824,2650]
SEATED=[1954,1206,3043,2873,2588]
# Last successful paired probe and the resting pose measured after power returned.
def at_probe_rest(p):
    return within(p) and all(abs(x-y)<=7 for x,y in zip(p,[1954,1220,3034,2873,2588]))
def raised_rest(p):
    return within(p) and all(abs(x-y)<=7 for x,y in zip(p,[1957,1345,2980,2878,2589]))
def seated(p):
    return within(p) and all(abs(x-y)<=8 for x,y in zip(p,SEATED))
def low_start(p):
    return within(p) and 1935<=p[0]<=1980 and 1195<=p[1]<1505 and 2800<=p[2]<=3055 and 2840<=p[3]<=3020 and 2570<=p[4]<=2610

def test_shift(q,delta):
    guard(len(delta)==3 and all(type(x)==int and abs(x)<=22 for x in delta),'小幅度检查超限')
    dest=[q[0],*[x+d for x,d in zip(q[1:4],delta)],q[4]]
    for v in (q,dest):
        guard(within(v) and 1930<=v[0]<=2050 and 1400<=v[1]<=1680 and 2050<=v[2]<=2960 and 2800<=v[3]<=3120,'不在展开区域')
    return dest

def force_relief(q,pos,loads):
    guard(within(q) and within(pos) and max(loads)<215,'减载起点异常')
    joint=max((1,2,3),key=lambda j:abs(pos[j]-q[j]))
    e=pos[joint]-q[joint]
    guard(12<=abs(e)<=25,'只允许减小已测出的偏差')
    dest=q[:]
    dest[joint]+=(1 if e>0 else -1)*min(14,abs(e)-10)
    return dest,joint

def mid_lift(q):
    return within(q) and 1920<=q[0]<=2030 and 1420<=q[1]<=1650 and 2650<=q[2]<=2950 and 2870<=q[3]<=3120
def assist(q):
    guard(mid_lift(q) and q[1]<=1580 and q[3]<=3080,'超出肩部辅助范围')
    dest=q[:]
    dest[1]+=20;dest[3]+=16
    guard(within(dest),'辅助角度超限')
    return dest
def upper_arc(q):
    guard(mid_lift(q),'起点不在抬升区')
    out=[]
    # Lead with the shoulder. The earlier path demanded 47 elbow ticks
    # for only 13 shoulder ticks, then pushed the stalled wrist past 3000.
    # Never add positive wrist demand through this part of the lift.
    for pan,s,e in [(1975,1570,2866),(1990,1600,2848),(2005,1600,2610)]:
        last=out[-1] if out else q
        if s<last[1] and e>=last[2]:continue
        goal=[pan,max(s,last[1]),min(e,last[2]),last[3],2588]
        if goal!=last:out.append(goal)
    out.append(POSES['follow'][:])
    guard(all(within(p) for p in out),'抬升路径超限')
    return out
def lift_path(q):
    if mid_lift(q):return upper_arc(q)
    guard(low_start(q),'起点不在肩肘联动区')
    # Make room for a folded elbow before increasing reach.
    first=q[:]
    first[1]=max(q[1],1255)
    lift=[q[0],1345,max(q[2]-55,2940),q[3],q[4]]
    # Keep elbow close to the previously measured support line until clear.
    mid=[q[0],1440,2935,2950,q[4]]

    result=[]
    for v in (first,lift,mid):
        last=result[-1] if result else q
        if v[1]>last[1] and v[2]<=last[2]:result.append(v)
    while result and result[-1][1]>1440:result.pop()
    result.extend(upper_arc(result[-1] if result else q))
    guard(all(within(p) for p in result),'展开路径越界')
    return result

def paired_step(p):
    guard(seated(p),'不在实测起点')
    q=p[:]
    q[1]+=22
    q[2]-=20
    guard(within(q),'联动预检超限')
    return q
def mid_rest(p):
    # Stable after the verified reboot. No old held goal is reused.
    return within(p) and all(abs(x-y)<=5 for x,y in zip(p,[1969,1498,2907,2955,2589]))
# After contact was confirmed, the wrist could be lifted independently.
TABLE=[1953,1044,3079,2995,2589]
def at_table(p):
    return within(p) and all(abs(x-y)<=5 for x,y in zip(p,TABLE))
# Wrist-first clearance was observed on this lamp with the head camera.
CLEAR_START=[1953,1044,3079,2547,2589]
def center_corridor(q,pos):
    if not (within(q) and within(pos)):return False
    target=POSES['follow']
    progress=(CLEAR_START[2]-q[2])/(CLEAR_START[2]-target[2])
    if not 0<=progress<=1:return False
    profile=[round(a+(b-a)*progress) for a,b in zip(CLEAR_START,target)]
    return (all(abs(x-y)<=d for x,y,d in zip(q,profile,[3,4,2,4,3]))
            and max(abs(x-y) for x,y in zip(q,pos))<=23 and pos[2]<=3105)
def entry_start(p):
    return at_table(p) or mid_rest(p) or seated(p) or at_probe_rest(p) or raised_rest(p) or (within(p) and all(abs(x-y)<=7 for x,y in zip(p,ENTRY)))
def near(p):
    candidates=[]
    for name,v in POSES.items():
        margins=[90,105,115,140,90]
        if name=='follow':margins[0]=HIGH-LOW
        if all(abs(x-y)<=m for x,y,m in zip(p,v,margins)):candidates.append(name)
    return candidates
def clamp(v,lo,hi):return max(lo,min(hi,v))
def waypoint(a,b,step=3):
    # Interpolate along the line from the current command towards the endpoint.
    length=max(abs(x-y) for x,y in zip(a,b))
    if length<=step:return list(b)
    return [x+round((y-x)*step/length) for x,y in zip(a,b)]
def route(a,name):
    guard(within(a) and (name in POSES or name=='home'),'目标不在示教范围')
    out=[]
    # Within the taught front sector, pan and lower in the same movement.
    local_return=(name=='read' and HOME-90<=a[0]<=POSES['look'][0]+118 and
                  all(abs(x-y)<=80 for x,y in zip(a[1:],POSES['look'][1:])))
    if abs(a[0]-HOME)>90 and not local_return:
        out.append([HOME,*a[1:]])
    if name in ('standby','home') and 'follow' not in near(a) and 'standby' not in near(a):
        out.append(POSES['follow'][:])
    if name=='read' and 'standby' in near(a):
        out.append(POSES['follow'][:])
    out.append(RETURN_SAFE[:] if name=='home' else POSES[name][:])
    return out

def folded_start(p):
    # This is a measured power-off pose, not a commandable target.
    return (len(p)==5 and all(type(v)==int for v in p) and 1940<=p[0]<=2050
            and 1018<=p[1]<=1060 and 3111<=p[2]<=3138 and 2770<=p[3]<=2860 and 2550<=p[4]<=2660)

def inward_target(p):
    guard(folded_start(p),'未知折叠姿态，保持静止')
    q=list(p)
    q[2]=min(3108,p[2]-1)
    guard(within(q) and 0<p[2]-q[2]<=30,'肘部只能向内收')
    return q

def cleared(actual,goal,load):
    return actual<=3118 and abs(actual-goal)<=10 and load<225

def validate_retraction(fd,p):
    # Only elbow correction is allowed outside the normal starting envelope.
    target=inward_target(p)[2]
    s=status(fd,3)
    cfg=plan['elbow_flex']
    guard(s['id']==3 and s['model']==777 and s['lock']==1 and not s['torque'] and not s['state'] and not s['moving'],'肘部状态异常')
    guard(5.0<=s['volts']<=5.9 and s['temp']<38 and s['pos']==p[2],'肘部移动或供电异常')
    guard((s['min'],s['max'])==(cfg['range_min'],cfg['range_max']) and s['max']-s['pos']>=16,'肘部标定或余量异常')
    guard(s['min']+36<=target<=s['max']-36 and read(fd,3,31,3)==pack(cfg['homing_offset'])+bytes([0]),'肘部校准异常')
    return target

def verify_sensor(fd,i,d,t,*,temp_limit=47):
    result=dict(at=time.time(),id=i,volts=d[22]/10,temp=d[23],state=d[25],samples=[])
    # No writes while checking. Space requests so a fast serial link cannot
    # turn three reads into near-identical samples of a single instant.
    for _ in range(3):
        time.sleep(.025)
        r=read(fd,i,62,5)
        guard(r is not None and len(r)==5,('传感器复读失败',i))
        result['samples'].append([round((time.monotonic()-t)*1000),r[0]/10,r[1],r[3],r[4]])
    if not all(4.7<=v<=5.9 and 0<temp<temp_limit and not state for _,v,temp,state,_ in result['samples']):
        print('failed sensor review',result,flush=True)
        raise RuntimeError(('复读仍异常',i,result['samples']))
    return result

class ThermalSample(RuntimeError):
    def __init__(self,detail,baseline):
        self.detail=detail
        self.baseline=baseline
        self.isolated=(15<=baseline<=37 and all(5<=v<=5.9 and abs(temp-baseline)<=3
            for _,v,temp,_,_ in detail['samples']))
        super().__init__('%d 号温度读数 %d°C，暂停连续复测'%(detail['id'],detail['temp']))

class ThermalReview:
    # All 5 joints must be healthy. Never advance a trajectory during review.
    def __init__(self):
        self.since=None
        self.previous=None
        self.count=0
    def start(self,t,sample):
        guard(self.since is None,'连续温度异常，保持保护')
        self.short=sample.isolated and (self.previous is None or t-self.previous>=15)
        self.previous=self.since=t
        self.count=0
        self.axis=sample.detail['id']-1
        self.reference=sample.baseline
        self.last=t
    def observe(self,t,a):
        if self.since is None:return False
        guard(0<t-self.last<.24,'复测采样中断')
        self.last=t
        guard(a.torque==[1]*5+[0] and min(a.volts)>=5.0 and max(a.volts)<=5.9
              and min(a.temp)>0 and max(a.temp)<38 and not a.hold,'温度复测期间状态异常')
        if self.short and abs(a.temp[self.axis]-self.reference)>3:self.short=False
        self.count+=1
        duration,frames=(1.,25) if self.short else (10.,200)
        if t-self.since>=duration and self.count>=frames:
            self.since=None
            return True
        return False

class SupplySample(RuntimeError):
    pass

class Recheck:
    def __init__(self):
        self.sample_at=None
        self.good_at=None
        self.last_trip=None
        self.only_relief=False
        self.count=0
        self.extended=False
        self.last_frame=None
    def start(self,t,extended=False):
        # Two independent, immediately cleared readings still inhibit all
        # motion. They require a complete new minute of stable readings.
        if self.last_trip is not None:
            guard(t-self.last_trip>=1,'连续多帧低压，保持保护')
        self.extended=extended or (self.last_trip is not None and t-self.last_trip<60) or (self.extended and self.sample_at is not None)
        self.last_trip=self.sample_at=self.last_frame=t
        self.good_at=None
        self.count=0
    def observe(self,t,volts,error,temp,load):
        if self.sample_at is None:return False
        if self.extended and t-self.last_frame>.25:
            self.count=0
            self.good_at=None
        self.last_frame=t
        ok=min(volts)>=(4.9 if getattr(self,"loaded",False) else 5.0) and max(volts)<=5.9 and 0<temp<(42 if getattr(self,"parked",False) else 40 if getattr(self,"loaded",False) else 38)
        self.only_relief=error>20 or load>=205
        if not ok:
            if getattr(self,'loaded',False):print('unstable frame',t,volts,temp,self.count,flush=True)
            self.good_at=None
            self.count=0
            guard(t-self.sample_at<(120 if self.extended else 15),'电压或温度复测不稳定，继续保护')
            return False
        if self.good_at is None:self.good_at=t
        self.count+=1
        duration,minimum=(60,450) if self.extended else (10,200)
        if t-self.good_at>=duration and self.count>=minimum:
            self.sample_at=None
            return True
        return False

class Arm:
    def __init__(self,fd,ids=(1,2,3,4,5),trial=False,held=None):
        self.fd=fd
        self.ids=tuple(ids)
        self.compact=False
        self.retract=False
        guard(self.ids in ((1,4),(1,2,3,4,5)),'axis set')
        self.trial=trial
        self.original={}
        self.maxload=[0]*5
        self.maxerr=[0]*5
        self.temp=[0]*5
        self.last_anomaly=None
        self.hold={}
        self.blocked=None
        self.minvolt=10
        self.last=0
        self.passive=0
        self.steps=0
        self.expected={}
        self.warning=False
        self.current_load=[0]*5
        self.torque=[0]*6
        self.elbow_cap=300
        self.elbow_window=27
        self.active_caps=[0]*5
        self.runtime_caps={}
        self.feedback=[None]*5
        self.volts=[0]*5
        if held is None:self.preflight()
        else:self.adopt_held(held)
    def adopt_held(self,h):
        # Read-only handover of a stationary compact lamp during a supervised upgrade.
        guard(h['profile']=='compact' and h['phase']=='unmonitored' and
              h['ids']==[1,2,4] and h['goals']==RETURN and h['start']==RETURN and
              h['torque_on']==[1,1,0,1,0,0] and abs(time.time()-h['at'])<30,'不符合托举接管条件')
        self.compact=True
        self.ids=(1,2,4)
        self.start=RETURN[:]; self.goal=RETURN[:];self.pos=RETURN[:]
        for i in range(1,7):
            s=status(self.fd,i)
            guard(s['model']==777 and s['id']==i and s['lock']==1 and not s['state'] and
                  s['torque']==int(i in self.ids) and not s['moving'],'状态变化，不接管')
            if i<=5:guard(abs(s['pos']-RETURN[i-1])<20,'位置变化，不接管')
            if i in self.ids:
                guard(h['limits'][str(i)]==1000 and word(read(self.fd,i,48,2))==(240 if i==1 else 300) and
                      word(read(self.fd,i,42,2))==self.goal[i-1],'目标或扭矩限制变化')
                self.original[i]=pack(1000)
        self.last=time.monotonic()
        self.check()
    def preflight(self):
        states=[status(self.fd,i) for i in range(1,7)]
        guard(all(v['id']==i and v['model']==777 and not (v['moving'] or v['state'] or v['torque']) and v['lock']==1 and v['temp']<42 and 4.8<=v['volts']<=5.9 for i,v in enumerate(states,1)),'先检查静止状态、电源、温度和舵机编号')
        self.start=[v['pos'] for v in states[:5]]
        self.retract=(not self.trial and self.ids==(1,2,3,4,5) and folded_start(self.start))
        self.compact=(not self.trial and not self.retract and self.start[2]>3110)
        if self.compact:
            guard(LOW<=self.start[0]<=HIGH and self.start[2]<=3154 and 2480<=self.start[4]<=2700,'折叠时底座、肘或手腕超出范围')
            low=990<=self.start[1]<=1090 and 2630<=self.start[3]<=2960
            supported=1250<=self.start[1]<=1310 and 2420<=self.start[3]<=2520
            guard(low or supported,'折叠姿势与实测值不符')
            self.ids=(1,2,4)
        for i in self.ids:
            if self.retract and i==3:validate_retraction(self.fd,self.start)
            else:safe_state(self.fd,i)
        if not self.compact and self.ids==(1,4):
            guard(self.trial and abs(self.start[0]-HOME)<=70 and 2390<=self.start[3]<=3100 and self.start[2]<=3154,'检查试验起点')
        elif not self.compact and not self.retract:
            guard((within(self.start) and (near(self.start) or self.trial)) or entry_start(self.start),'请在释放状态下支撑并摆到跟随中心，检查肘部限位')
        for i in self.ids:
            guard(abs(word(read(self.fd,i,56,2))-self.start[i-1])<=3,'起点仍在移动')
        self.pos=self.start[:]
        self.goal=self.start[:]
        print('start',self.start,'axes',self.ids,flush=True)
    def put(self,i,r,b):
        guard(i in self.ids and (r,len(b)) in [(41,7),(48,2)],'invalid register')
        request(self.fd,i,3,[r,*b])
        guard(read(self.fd,i,r,len(b))==b,('写入校验失败',i,r))
    def send(self,i,v):
        k=i-1
        hi=BOUNDS[k][1]
        guard(BOUNDS[k][0]<=v<=hi and abs(v-self.goal[k])<=3 and abs(v-self.pos[k])<=30,('目标超限',i,v))
        if self.trial:guard(abs(v-self.start[k])<=26,'试验幅度限制')
        self.put(i,41,bytes([3])+pack(v)+pack(0)+pack(20 if self.trial else 34))
        self.goal[k]=v
    def engage(self,cancelled=lambda:False):
        # Hold the other axes before touching the elbow. Its first command
        # is a low-speed inward target, never the out-of-envelope reading.
        order=(1,2,4,5,3) if self.retract else self.ids
        for i in order:
            guard(not cancelled(),'启动已取消')
            inward=self.retract and i==3
            if inward:target=validate_retraction(self.fd,self.start)
            k=i-1
            old=read(self.fd,i,48,2)
            guard(300<=word(old)<=1000 and abs(word(read(self.fd,i,56,2))-self.start[k])<=3,('姿势已改变',i))
            self.original[i]=old
            self.put(i,48,pack(25))
            if inward:
                self.put(i,41,bytes([3])+pack(target)+pack(0)+pack(20))
                self.goal[k]=target
                self.last=time.monotonic()
            else:self.send(i,self.start[k])
            time.sleep(.04)
            guard(read(self.fd,i,40,1)==bytes([1]),('未开启扭矩',i))
            ref=word(read(self.fd,i,67,2))
            if inward:guard(target-5<=ref<=self.start[k],'肘部目标方向错误')
            else:guard(abs(ref-self.start[k])<=5,('舵机目标异常',i))
            self.put(i,48,pack(240 if i==1 else 300))
            if inward:
                self.retracting=True
                entered=0
                end=time.monotonic()+2.4
                while time.monotonic()<end:
                    guard(not cancelled(),'启动已取消')
                    self.check()
                    guard(self.pos[2]<=self.start[2] and not self.warning,'肘部收回方向或温度异常')
                    # Require clearance before any further goal. The measured
                    # folded arm may be resting on the desk under head load.
                    entered=entered+1 if cleared(self.pos[2],self.goal[2],self.current_load[2]) and time.monotonic()>end-.9 else 0
                    if entered>=3:break
                    time.sleep(.025)
                self.retracting=False
                guard(entered>=3,'肘部未退出限位附近，保持扭矩')
                self.start=self.goal[:]
                print('elbow inward',self.pos,self.goal,flush=True)
        self.last=time.monotonic()
        self.check()
    def check_loaded_temperature(self,d,previous,load,now):
        support_only=getattr(self,'elbow_support_only',False)
        limit=50 if support_only else 47
        cooling=getattr(self,'elbow_cooling',None)
        guard(0<previous<(50 if cooling else limit) and 0<d[23]<70 and not d[25],
              ('承重肘部温度或报警',d[23],d[25]))
        history=getattr(self,'elbow_temperature_history',[previous])
        if cooling:
            guard(not support_only and tuple(self.goal)==cooling['goals'] and now-cooling['at']<120.,
                  '肘部未在持位期间降温')
            guard(50<=d[22]<=59 and d[23]<50 and load<=cooling['load']+24,
                  '肘部持位期间电压、温度或负载异常')
            self.reviewed_elbow_scan=True
            if now<cooling['next']:return
        if cooling or d[23]>=limit or abs(d[23]-previous)>1 or previous<42<=d[23] or previous<47<=d[23]:
            # No new position packet until three independent short reads agree.
            detail=verify_sensor(self.fd,3,d,now,temp_limit=50)
            self.last_anomaly=detail
            confirmed=sorted(row[2] for row in detail['samples'])
            guard(confirmed[-1]-confirmed[0]<=1 and
                  all(5.0<=row[1]<=5.9 and not row[3] for row in detail['samples']),
                  ('承重肘部温度复读不一致',previous,d[23]))
            temperature=confirmed[1]
            self.temp[2]=temperature
            self.reviewed_elbow_scan=True
            if not support_only and (cooling or confirmed[-1]>=47):
                guard(50<=d[22]<=59 and d[23]<50 and word(d[2:4])==self.goal[2],
                      '肘部降温前状态异常')
                if cooling is None:
                    guard(previous>=44 and abs(d[23]-temperature)<=1,'高温肘部需要静止复核')
                    cooling=self.elbow_cooling=dict(at=now,next=now,goals=tuple(self.goal),load=load,
                                                     initial=temperature,hotter=0,clean=0)
                cooling['hotter']=cooling['hotter']+1 if temperature>=cooling['initial']+2 else 0
                guard(cooling['hotter']<3,'肘部持位温度继续上升')
                cool=d[23]<47 and confirmed[-1]<47 and abs(d[23]-temperature)<=1
                cooling['clean']=cooling['clean']+1 if cool else 0
                cooling['next']=now+(.30 if cool else .80)
                detail['thermal_hold']=dict(seconds=round(now-cooling['at'],2),clean=cooling['clean'])
                if cooling['clean']<3:return
                self.elbow_cooling=None
                history=[temperature]
            else:
                reference=sorted(history)[len(history)//2]
                guard(abs(temperature-previous)<=1 or abs(temperature-reference)<=1,
                      ('承重肘部温度变化待复核',previous,d[23]))
        self.elbow_temperature_history=(history+[self.temp[2]])[-5:]
        if support_only:
            if not hasattr(self,'support_heat_start'):
                self.support_heat_start=(now,previous,load)
            began,start_temp,start_load=self.support_heat_start
            guard(self.temp[2]<limit and (self.temp[2]<start_temp+2 or load<=start_load-32) and
                  (self.temp[2]<47 or now-began<45 or load<=start_load-60),
                  '肩腕减载期间肘温或负载未改善')

    def check(self):
        now=time.monotonic()
        guard(now-self.last<.65,'控制循环超时')
        self.last=now
        self.reviewed_elbow_scan=False
        baseline=self.temp[:]
        frames={}
        if getattr(self,'retain_sensor_scan',False):
            prior=getattr(self,'last_sensor_scan',None)
            if prior and len(prior[1])==len(self.ids):self.last_complete_sensor_scan=prior
            self.last_sensor_scan=(time.time(),frames)
        for i in self.ids:
            k=i-1
            d=read(self.fd,i,40,31)
            guard(d is not None,('舵机离线',i))
            frames[i]=d
            if i==1:self.pan_acc=d[1]
            self.torque[k]=d[0]
            self.volts[k]=d[22]/10
            self.temp[k]=d[23]
            self.minvolt=min(self.minvolt,self.volts[k])
            self.pos[k]=word(d[16:18])
            self.current_load[k]=word(d[20:22])&1023
            if hasattr(self,'feedback'):
                self.feedback[k]=[word(d[27:29]),word(d[18:20]),word(d[20:22]),word(d[29:31]),d[25],d[26]]
        dips=[]
        spikes=[]
        # Only the commissioned desktop owner opts in. Reject a complete
        # hot frame before a simultaneous voltage review can consume it.
        desk_limit=getattr(self,'desk_temp_limit',None)
        if desk_limit is not None:
            guard(all(0<d[23]<desk_limit for d in frames.values()),'temperature outside demo range')
        for i,d in frames.items():
            k=i-1
            if i in self.expected:
                guard(d[2:8]==self.expected[i],('同步写入回读不符',i))
                del self.expected[i]
            pos=word(d[16:18]);ref=word(d[27:29]);loadval=word(d[20:22])&1023
            err=abs(pos-self.goal[k])
            self.maxload[k]=max(self.maxload[k],loadval)
            self.maxerr[k]=max(self.maxerr[k],err)
            self.pos[k]=pos
            loaded_elbow=i==3 and getattr(self,'elbow_support_reviewed',False)
            check_hot=d[23]>=(desk_limit or 42) and not loaded_elbow
            if loaded_elbow:
                self.check_loaded_temperature(d,baseline[k],loadval,now)
            review_roll=i==5 and d[22]<49
            review_pitch=i==4 and d[22]==46 and getattr(self,'interleave_pitch_review',False)
            active_review=getattr(self,'active_wrist_review',None) if review_roll or review_pitch else None
            if active_review:
                # The session records the triggering frame before any independent reads.
                self.last_anomaly=active_review(i,d,now,read)
            elif (not 47<=d[22]<=59 or check_hot or d[25]) and not getattr(self,'passive_diagnostics',False):
                # Short reads never authorize a new goal on their own.
                self.last_anomaly=verify_sensor(self.fd,i,d,now,temp_limit=desk_limit or 47)
                print('sensor',self.last_anomaly,flush=True)
            if not 47<=d[22]<=59:
                print('supply trip',time.time(),i,self.volts,self.current_load,self.pos,self.temp,flush=True)
            # Sub-4.5 readings require all three independent replies normal,
            # then an extended stationary review and a new explicit command.
            if active_review:
                dips.append((i,d[22]))
            elif 41<=d[22]<47 and not d[25]:
                if not getattr(self,'passive_diagnostics',False):
                    floor=4.9 if getattr(self,'runtime_caps',{}).get(3) in (800,900) else 5.0
                    readings=self.last_anomaly['samples']
                    if (floor==4.9 and i in (4,5) and len(readings)==3
                        and sum(v<floor for _,v,_,_,_ in readings)==1 and min(r[1] for r in readings)>=4.8):
                        # Do not advance on a borderline confirmation. Require a
                        # second complete set of independent, clean readings.
                        extra=verify_sensor(self.fd,i,d,now)
                        self.last_anomaly['first_pass']=readings
                        self.last_anomaly['samples']=extra['samples']
                        print('additional confirmation',self.last_anomaly,flush=True)
                    guard(all(floor<=v<=5.9 and 0<temp<(desk_limit or 38) for _,v,temp,_,_ in self.last_anomaly['samples']),
                          ('复测电压仍异常',i,d[22]))
                dips.append((i,d[22]))
            else:guard(47<=d[22]<=59,('电压、温度或状态异常',i,d[22],d[23],d[25]))
            cap=word(d[8:10])
            if hasattr(self,'active_caps'):self.active_caps[k]=cap
            valid_cap=(cap==350 if i==3 and getattr(self,'elbow_cap',300)==350 else 0<cap<=300)
            if i in getattr(self,'runtime_caps',{}):valid_cap=cap==self.runtime_caps[i]
            guard(d[0]==1 and valid_cap and d[25]==0 and d[23]>0,('扭矩、温度或舵机报警',i,d[22],d[23],d[25]))
            if check_hot:
                if getattr(self,'passive_diagnostics',False):
                    guard(d[23]<47,('扭矩、温度或舵机报警',i,d[22],d[23],d[25]))
                else:
                    guard(d[23]<70 and 47<=d[22]<=59 and all(0<r[2]<42 for r in self.last_anomaly['samples']),('温度连续偏高或多项异常',i))
                    spikes.append(ThermalSample(self.last_anomaly,baseline[k]))
            internal_ok=abs(ref-self.goal[k])<=(16 if getattr(self,'coordinated',False) and i in (1,4) else 10)
            if i==3 and getattr(self,'retracting',False):
                internal_ok=self.goal[k]-5<=ref<=self.start[k]
            lifting=getattr(self,'coordinated',False) and i in (2,3,4)
            carrying=i==3 and getattr(self,'runtime_caps',{}).get(3) in (800,900)
            shoulder_hold=(i==2 and getattr(self,'runtime_caps',{}).get(2)==900 and
                           1490<=self.goal[1]<=1750 and 2000<=self.goal[2]<=2180 and loadval<=260)
            limit={2:45,3:80,4:43}[i] if lifting else 32 if shoulder_hold else 64 if carrying else 30 if i==3 and getattr(self,'elbow_window',27)==30 else 26
            guard(internal_ok and err<=max(33,limit+4) and (i!=3 or pos<3140),('实际位置偏差',i,pos,self.goal[k],ref))
            if self.trial:guard(abs(pos-self.start[k])<35,('试验偏移过大',i))
            if loadval>=(limit*8+50 if lifting else 535 if carrying else 228 if i==1 else 287) or err>limit:
                self.hold.setdefault(i,now)
                guard(now-self.hold[i]<.35,('负载过高或受阻',i,loadval,err))
            else:self.hold.pop(i,None)
        if now-self.passive>.15:
            for i in set(range(1,6))-set(self.ids):
                pos=word(read(self.fd,i,56,2))
                self.pos[i-1]=pos
                guard(abs(pos-self.start[i-1])<=18 and (i!=3 or pos<=3155),('非驱动关节偏移',i,pos))
            self.passive=now
        warm_limit=50 if getattr(self,'elbow_support_only',False) else 47
        self.warning=any(t>=(warm_limit if i==3 and getattr(self,'elbow_support_reviewed',False) else (desk_limit or 42))
                         for i,t in enumerate(self.temp,1))
        if spikes:
            guard(len(spikes)==1 and not dips and not self.hold,'同时多项异常，保持保护')
            raise spikes[0]
        if dips:
            guard(len(dips)==1 and not self.warning and not self.hold,'多项异常，保持保护')
            raise SupplySample('%d 号电压读数 %.1f V，暂停并复测'%(dips[0][0],dips[0][1]/10))
    def step(self,dest,amount,caps=None):
        guard(not getattr(self,'elbow_cooling',None),'肘部正在持位降温')
        guard(not self.expected,'上一帧尚未确认')
        guard(len(dest)==5 and 0<amount<=3,'invalid action')
        cmd=waypoint(self.goal,dest,amount)
        changes={i:v for i,v in enumerate(cmd,1) if v!=self.goal[i-1]}
        if not changes:return
        for i,v in changes.items():
            k=i-1
            allowed=BOUNDS[k][0]<=v<=BOUNDS[k][1]
            guard(i in self.ids and allowed and abs(v-self.goal[k])<=3,('目标超限',i,v))
            if self.trial:guard(abs(v-self.start[k])<=26,'试验幅度限制')
        windows={2:45,3:80,4:43} if getattr(self,'coordinated',False) else {3:getattr(self,'elbow_window',27)}
        if any(abs(v-self.pos[i-1])>windows.get(i,27) for i,v in changes.items()):
            if self.blocked is None:self.blocked=time.monotonic()
            guard(time.monotonic()-self.blocked<.5,'跟随误差未恢复')
            return
        self.blocked=None
        if self.trial:
            for i,v in changes.items():self.send(i,v)
        else:
            if caps is None:caps={i:34 for i in changes}
            sync_positions(self.fd,changes,caps)
            self.expected={i:pack(v)+pack(0)+pack(caps[i]) for i,v in changes.items()}
            self.goal=cmd
        self.steps+=1
    def release(self):
        errors=[]
        for i in reversed(list(self.original)):
            try:
                stop(self.fd,i)
                self.torque[i-1]=0
                self.put(i,48,self.original[i])
            except Exception as err:errors.append((i,str(err)))
        print('released',self.pos,'peak',self.maxload,'error',self.maxerr,'minV',self.minvolt,'status',errors,flush=True)
        guard(not errors,('请立即检查舵机供电，扭矩释放未确认',errors))

if __name__=='__main__':
    print(POSES,LOW,HIGH)
