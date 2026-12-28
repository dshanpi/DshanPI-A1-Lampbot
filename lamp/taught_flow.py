"""One supervised wake cycle, parameterized by the five manual recordings.
No serial access. Raw samples are never used as actuator commands.
"""
import hashlib,json
from lamp_arm import BASE,guard,within,BOUNDS,clamp
from motion import PathSegment,envelope
from servo import SceneSpeeds

MANIFEST=BASE/'calibration/teach-set-1798179992864291766.json'
DIGEST='670ab3d5b34c593b7dede9356fbc6a111ff1539bf19acc5f4b5a6679ca676b15'
def profile():
    data=MANIFEST.read_bytes()
    guard(hashlib.sha256(data).hexdigest()==DIGEST,'示教文件不匹配')
    doc=json.loads(data)
    guard(doc['total_frames']==5944 and doc['ids']==list(range(1,6)),'示教文件内容不完整')
    desk=doc['lighting_candidate']
    look=doc['look_candidate']
    left,right=[p['ticks'][0] for p in doc['search_turns']]
    guard(within(desk) and within(look) and BOUNDS[0][0]<right<look[0]<left<BOUNDS[0][1],'示教范围错误')
    # Preserve the rhythm and relative depth, reducing reach for the loaded wrist.
    dips=[round((n['keyframes'][1][4]-n['keyframes'][2][4])*.30) for n in doc['greeting']]
    guard(len(dips)==2 and all(65<=v<=95 for v in dips),'点头幅度不符')
    return desk,look,left,right,dips

def close_to(q,p,margin):
    return within(q) and all(abs(x-y)<=m for x,y,m in zip(q,p,margin))
def at_desk(q):
    return close_to(q,[2080,1744,2044,3171,2592],[85,85,95,134,40])
def at_look(q):
    return close_to(q,[2217,1499,2180,2668,2592],[95,80,95,110,40])

def at_rest(q):
    # Observed supported low pose inside the existing standby envelope.
    return close_to(q,[2027,1033,3087,2984,2586],[16,12,14,26,16])

def wrist_raised(q):
    return close_to(q,[2027,1039,3090,2779,2586],[8,12,8,10,8])

def at_lead(q):
    return close_to(q,[2027,1262,3070,2601,2586],[10,12,8,12,8])

def at_short_desk(q):
    return close_to(q,[2027,1298,3064,2601,2586],[8,8,6,8,6])

def partial_lift(q):
    return close_to(q,[2027,1372,3023,2604,2586],[8,10,10,10,8])

def transition(q):
    # Pose on the line between compensated desk and look commands.
    if not within(q) or not 2668<=q[3]<=3171:return False
    u=(3171-q[3])/503
    return all(abs(v-(x+(y-x)*u))<=tol for v,x,y,tol in zip(q,
        (2080,1744,2006,3171,2592),(2217,1499,2140,2668,2592),(15,18,26,8,10)))

def taught_start(q):
    return transition(q) or any(test(q) for test in (at_desk,at_look,at_rest,wrist_raised,at_lead,at_short_desk,partial_lift))

class Arc(PathSegment):
    """A shared progress curve with a wrist lead on lift and lag on landing."""
    def __init__(self,src,dest,t,style):
        super().__init__(src,dest,t)
        self.style=style
        self.caps=SceneSpeeds(self.caps)
        if style in ('peek_left','peek_right','peek_back','front'):self.rate=120.
        if style in ('look','read','nod','smile') and max(src[2],dest[2])<2400:self.rate=98.
        if style in ('clear','lead'):self.rate=31.
        if style=='unfold':self.rate=40.
        for i in self.caps:
            cap=36 if style in ('clear','lead') else 46 if style=='unfold' else 74
            if i==1 and self.rate==120.:self.caps[i]=135
            elif i==4 and self.rate==98.:self.caps[i]=112
            else:self.caps[i]=min(cap,max(24,round(self.caps[i]*1.34)))
    def sample(self,t):
        dt=min(.044,2.95/max(1,self.rate),max(0,t-self.time))
        elapsed=self.elapsed+self.scale*dt
        u=envelope(elapsed,self.span,self.rate)
        cmd=[]
        for k,(x,y) in enumerate(zip(self.source,self.dest)):
            # Smooth monotonic reparameterization. Never move past either endpoint.
            w=u
            if k<3 and self.style in ('look','read'):
                amount=max(0,min(.48,self.span/max(1,abs(y-x))*min(1,66/self.rate)-1))
                w+=(-1 if self.style=='look' else 1)*amount*u*(1-u)
            if self.style=='unfold' and k==1:
                w=u+.28*u*(1-u)
            cmd.append(round(x+(y-x)*w))
        return elapsed,cmd
    def advance(self,arm,t):
        lag=max(abs(x-y) for x,y in zip(arm.goal,arm.pos))
        if lag>17 or max(arm.current_load)>180:
            self.scale=min(self.scale,max(.34,1-(lag-17)*.088),max(.4,1-(max(arm.current_load)-180)/155))
        super().advance(arm,t)

class Routine:
    def __init__(self,c,t,tracker,measure):
        self.c=c
        self.a=c.a
        self.desk,self.look,self.left,self.right,self.dips=profile()
        self.measure=measure
        self.tracker=tracker
        self.end=t+165
        self.completed=0
        self.wait=None
        self.last_hit=None
        self.recent=[]
        self.observed=None
        self.search_leg=0
        self.start_pose=self.a.goal[:]
        self.short_reach=False
        self.pressure_since=None
        guard(not c.table and not self.a.compact and self.valid_start(self.start_pose),'请从示教照明或抬头位启动')
    @staticmethod
    def valid_start(p):
        return taught_start(p)
    def go(self,t,name,p):
        c=self.c
        guard(within(p),'示教目标超限')
        c.queue=[p[:]]
        c.rest=c.segment=None
        c.phase='to_'+name
        self.wait=None
    def pan(self,t,name,v):
        self.go(t,name,[v,*self.a.goal[1:]])
    def return_home(self,t):
        # Never lower while facing a side of the desk.
        if abs(self.a.goal[0]-self.desk[0])>155:
            self.pan(t,'front',self.look[0])
        else:self.go(t,'read',self.desk)
    def seek(self,t):
        c=self.c
        guard(max(abs(x-y) for x,y in zip(self.a.pos,self.look))<=25 and not self.short_reach,'未到示教抬头位，取消搜索')
        c.search_at=t
        self.search_leg=1
        self.pan(t,'peek_left',self.left)
    def balance(self,t):
        # Let the shoulder lead only while the elbow is actually advancing.
        a=self.a
        p=a.goal[:]
        remaining=p[2]-self.look[2]
        err=a.pos[2]-p[2]
        lag=max(abs(x-y) for x,y in zip(a.pos,a.goal))
        guard(lag<26 and max(a.current_load)<215 and not getattr(a,'hold',{}),'展开反馈异常')
        if remaining<=0:
            self.go(t,'unfold',[p[0],self.look[1],self.look[2],self.look[3],p[4]])
            return
        self.progress=max(0,self.actual_origin[2]-a.pos[2])
        if self.progress>=self.confirmed_progress+3:
            self.confirmed_progress=self.progress
            self.last_progress=t
            self.pressure_since=None
        if err>=21 or a.current_load[2]>=180:
            if self.pressure_since is None:self.pressure_since=t
            if t-self.pressure_since>.52 or t-self.last_progress>2.4:
                if 1960<=p[2]<=3095 and err>=13:
                    self.c.phase='rebalance'
                    self.balance_at=t
                else:
                    self.c.command('pause',t)
                    self.c.reason='肘部实际进度不足，保持'
                return
        else:self.pressure_since=None
        if lag>=24 or max(a.current_load)>=205:
            if self.wait is None:self.wait=t
            if t-self.wait>.4:
                self.c.command('pause',t)
                self.c.reason='抬升偏差过大，保持'
            return
        self.wait=None
        progress=self.progress
        # Time-based rate budgeting. Discard time lost waiting for a reply.
        dt=clamp(t-self.previous_balance,0,.044)
        self.previous_balance=t
        rate=clamp((t-self.balance_at)*55,5,42)
        rate=min(rate,clamp((26-lag)*2.5,10,42),clamp(remaining*1.7,6,42))
        self.budget=min(2.99,self.budget+dt*rate)
        stride=int(self.budget)
        if not stride:return
        self.budget-=stride
        lead=min(1499,self.bias[1]+36+round(progress*1.4))
        if p[1]<lead:p[1]+=min(lead-p[1],stride)
        if p[1]>=self.bias[1]+18 and err<21 and a.current_load[2]<180:
            p[2]-=min(remaining,stride,21-err)
        # Keep the head clear while unfolding.
        pitch=self.bias[3]+round((2668-self.bias[3])*min(1,progress/800))
        p[3]+=clamp(pitch-p[3],-1,1)
        if p!=a.goal:a.step(p,2,{2:52,3:52,4:30})
    def rebalance(self,t):
        a=self.a
        p=a.goal[:]
        guard(a.pos[2]<=3110 and max(a.current_load)<215 and t-self.balance_at<4,'复核肩肘受力')
        if a.pos[2]-p[2]>13 and p[2]<3095:
            p[2]+=1
            a.step(p,1,{3:16})
            return
        if t-self.balance_at<1 or max(a.current_load)>165:return
        guard(max(abs(x-y) for x,y in zip(a.pos,p))<19,'原位减载未完成')
        self.short_reach=True
        self.c.queue=[]
        self.c.segment=None
        self.c.phase='read'
        self.c.arrived=t
        self.c.reason='肘部展开不足，未搜索，原位照明保持'
    def step_motion(self,t):
        c=self.c
        a=self.a
        dest=c.queue[0]
        lag=max(abs(x-y) for x,y in zip(a.pos,a.goal))
        if a.goal!=dest:
            if c.segment is None:c.segment=Arc(a.goal,dest,t,c.phase[3:])
            low=c.phase in ('to_clear','to_lead','to_unfold') and a.goal[2]>2650
            if lag>=(24 if low else 26) or (low and max(a.current_load)>=215) or getattr(a,'hold',{}):
                if self.wait is None:self.wait=t
                c.segment.time=t
                if t-self.wait>=.38:
                    c.command('pause',t)
                    c.reason='关节滞后，原位保持'
                return
            self.wait=None
            c.segment.advance(a,t)
            return
        if c.rest is None:c.rest=t
        if t-c.rest<(.12 if lag<=20 else .4):return
        guard(lag<=25,'到位偏差过大')
        c.queue=[]
        c.segment=c.rest=None
        c.phase=c.phase[3:]
        c.arrived=t
        if c.phase=='read':
            c.reason='较低照明位，肩肘保持' if self.short_reach else '桌面照明，五轴持续保持'
    def observe(self,t,d):
        c=self.c
        obs=self.measure(d,t,True)
        self.recent=[r for r in self.recent if t-r[0]<.85]
        if obs is None or d['stamp']==self.observed:return
        self.observed=d['stamp']
        if self.recent and self.recent[-1][1]!=obs[0]:self.recent=[]
        self.recent.append((d['stamp'],*obs))
        self.last_hit=d['stamp']
        c.valid_samples+=1
    def acquire(self,t):
        c=self.c
        values=[r[2] for r in self.recent[-4:]]
        if len(values)<3 or max(values)-min(values)>65 or t-self.last_hit>.32:return False
        c.detected=True
        c.first_error=c.best_error=abs(sorted(values)[len(values)//2])
        c.queue=[];c.rest=c.segment=None
        c.phase='notice'
        c.tracker=self.tracker(True)
        c.arrived=t
        return True
    def tick(self,t,d):
        c=self.c
        a=self.a
        if c.phase=='read':return
        guard(t<self.end,'示教演示超时')
        phase=c.phase
        if phase=='waking' and partial_lift(self.start_pose):
            c.phase='lead'
            c.arrived=t
            return
        if phase=='waking' and t-c.wake_at<4.2:return
        if phase=='waking' and (at_short_desk(self.start_pose) or at_lead(self.start_pose)):
            c.phase='lead'
            c.arrived=t
            return
        if phase=='waking' and wrist_raised(self.start_pose):
            c.phase='clear'
            c.arrived=t
            return
        if phase=='waking':
            if at_rest(self.start_pose):
                p=self.start_pose[:]
                p[3]=2780
                self.go(t,'clear',p)
            else:self.go(t,'look',self.look)
            return
        scanning=phase in ('to_peek_left','peek_left','to_peek_right','peek_right','to_peek_back','peek_back')
        if scanning or phase=='notice':self.observe(t,d)
        if scanning and t-c.search_at>=.90 and self.acquire(t):return
        if c.queue:
            self.step_motion(t)
            return
        dt=t-c.arrived
        if phase=='rebalance':
            self.rebalance(t)
        elif phase=='clear':
            guard(a.pos[3]<=2804 and a.pos[2]<=3110,'手腕未抬起，保持')
            self.go(t,'lead',[a.goal[0],1255,a.goal[2],2600,a.goal[4]])
        elif phase=='lead':
            guard(a.pos[1]>1230 and a.pos[2]<=3110 and a.pos[3]<=2624,'肩部预抬未到位')
            c.phase='balance'
            self.bias=a.goal[:]
            self.actual_origin=a.pos[:]
            self.progress=0
            self.confirmed_progress=0
            self.last_progress=t
            self.previous_balance=t
            self.budget=0.
            self.balance_at=t
        elif phase=='balance':
            self.balance(t)
        elif phase=='unfold':
            guard(a.pos[2]<2210 and a.pos[3]<2695,'肩肘尚未展开')
            self.go(t,'look',self.look)
        elif phase=='look' and dt>=.28:self.seek(t)
        elif phase=='peek_left' and dt>=.50:
            self.search_leg=2
            self.pan(t,'peek_right',self.right)
        elif phase=='peek_right' and dt>=.60:
            self.search_leg=3
            self.pan(t,'peek_back',self.look[0])
        elif phase=='peek_back' and dt>=.65:self.return_home(t)
        elif phase=='notice':
            if t-self.last_hit>1.35:
                c.tracker=self.tracker(True)
                self.recent=[]
                if t-c.search_at<50 and self.search_leg<3:
                    self.search_leg+=1
                    if self.search_leg==2:self.pan(t,'peek_right',self.right)
                    else:self.pan(t,'peek_back',self.look[0])
                else:self.return_home(t)
                return
            v=clamp(c.tracker.tick(d,t,a.pos[0],a.goal[0]),self.right,self.left)
            if c.tracker.err is not None:c.best_error=min(c.best_error,abs(c.tracker.err))
            if v!=a.goal[0] and not getattr(a,'hold',{}):
                prev=a.goal[0]
                a.step([v,*a.goal[1:]],3,{1:74})
                if a.goal[0]!=prev:c.pan_steps+=1;c.last_pan=t
            if dt>=5.2 and t-self.last_hit<.35 and len(self.recent)>=3:
                c.greet_at=t
                self.top=a.goal[:]
                self.nod(t)
            elif dt>=7:self.return_home(t)
        elif phase=='nod' and dt>=.10:self.go(t,'smile',self.top)
        elif phase=='smile' and dt>=.22:
            self.completed+=1
            if self.completed<2:self.nod(t)
            else:
                c.greeted=True
                self.return_home(t)
        elif phase=='front':self.go(t,'read',self.desk)
    def nod(self,t):
        dest=self.top[:]
        dest[3]+=self.dips[self.completed]
        self.go(t,'nod',dest)
