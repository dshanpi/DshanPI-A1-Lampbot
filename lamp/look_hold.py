"""Single coordinated ascent to the taught look pose. All goals are volatile."""
from lamp_arm import guard,within,pack,read,word,clamp
from taught_flow import profile
from motion import envelope

CAP=900
LAG=80

def corridor(q,p):
    if not within(q) or not within(p):return False
    raised=q[1]==1499 and q[3]==2668 and abs(p[2]-2180)<=20 and 2020<=q[0]<=2217
    return ((raised or abs(q[0]-2027)<=7) and 1472<=q[1]<=1506
            and 2115<=q[2]<=2960 and 2600<=q[3]<=2674 and abs(q[4]-2586)<=8
            and -12<=p[2]-q[2]<=62 and all(abs(p[i]-q[i])<=18 for i in (0,1,3,4)))

def steady(pos,goal,duty):
    return (corridor(goal,pos) and duty[2]<=510 and max(duty[:2]+duty[3:])<160)

class LookHold:
    def __init__(self,a,t):
        self.target=profile()[1]
        guard(self.target==[2217,1499,2180,2668,2592] and within(self.target),'示教数据变化')
        guard(corridor(a.goal,a.pos) and a.torque==[1]*5+[0] and not a.hold and not a.expected,'请先检查抬头起点')
        guard(steady(a.pos,a.goal,a.current_load) and min(a.volts)>=4.9 and max(a.temp)<38,'检查舵机状态')
        self.a=a
        self.start=a.goal[:]
        self.actual=a.pos[:]
        self.best=a.pos[2]
        self.stage='lift'
        self.last=self.born=self.progress=t
        self.until=self.stress=None
        self.elapsed=0.
        self.span=max(1,self.start[2]-self.target[2])
        self.scale=1.
        self.segment=None
    def arm_limit(self):
        a=self.a
        guard(a.runtime_caps==dict.fromkeys(range(1,7),CAP),'尚未确认六轴运行上限')
        for i in range(1,7):
            d=read(a.fd,i,40,16)
            guard(d[0]==int(i<6) and d[15]==1 and word(d[8:10])==CAP,'舵机运行状态变化')
            if i<6:guard(word(d[2:4])==a.goal[i-1],'位置目标改变')
        a.elbow_window=LAG
        a.coordinated=True
    def tick(self,t):
        a=self.a
        dt=clamp(t-self.last,0,.035)
        self.last=t
        guard(a.torque==[1]*5+[0] and within(a.pos) and within(a.goal) and max(a.temp)<38,'关节状态异常')
        err=a.pos[2]-a.goal[2]
        duty=a.current_load[2]
        if self.stage=='unload':
            # Remove only untracked position error. Torque stays engaged.
            if err<=16 or a.goal[2]>=self.neutral or duty<=120:
                return '3 号未持续前进，停止加力，保持扭矩'
            q=a.goal[:]
            q[2]=min(self.neutral,a.goal[2]+2,a.pos[2]-15)
            a.step(q,2,{3:74})
            return
        if self.stage=='align':
            guard(abs(a.pos[2]-self.target[2])<=24,'肘部尚未到位，禁止转向')
            if a.goal!=self.destination:
                guard(t-self.align_at<12 and abs(a.pos[0]-a.goal[0])<=24,'转向反馈异常')
                elapsed=self.pan_time+dt
                u=envelope(elapsed,max(1,self.destination[0]-self.pan_start[0]),60.)
                q=[round(x+(y-x)*u) for x,y in zip(self.pan_start,self.destination)]
                if q!=a.goal:a.step(q,3,{1:74,5:24})
                if a.goal==q:self.pan_time=elapsed
                return
            if self.until is None:self.until=t+.8
            if t>=self.until:
                guard(max(abs(x-y) for x,y in zip(a.pos,self.target))<=23,'看人位实测偏差过大')
                return '已到示教看人位，保持扭矩'
            return
        guard(abs(a.pos[0]-self.actual[0])<16 and abs(a.pos[4]-self.actual[4])<16,'底座或灯头偏移')
        guard(a.pos[2]<=self.actual[2]+8 and a.pos[2]>=self.target[2]-16,'肘部偏离路径')
        if a.pos[2]<=self.best-3:
            self.best=a.pos[2];self.progress=t
        if a.goal[2]<=self.target[2] and a.goal[1:4:2]==self.target[1:4:2]:
            # Static deflection under head weight changes across the lift.
            # Take up that deflection only while the encoder remains short.
            delta=a.pos[2]-self.target[2]
            if delta>6 and t-self.progress<1.45 and err<65 and duty<520 and a.goal[2]>self.target[2]-60:
                if t>=getattr(self,'trim_at',0):
                    q=a.goal[:];q[2]-=1
                    a.step(q,1,{3:40})
                    self.trim_at=t+.04
                return
            guard(abs(delta)<=22 and duty<510,'停止抬升，核对肘部静态误差')
            if self.until is None:self.until=t+.4
            if t>=self.until:
                self.stage='align'
                self.until=None
                self.destination=self.target[:]
                self.destination[2]=a.goal[2]
                self.align_at=t
                self.pan_time=0.
                self.pan_start=a.goal[:]
            return
        self.until=None
        if err>=58 or duty>=480:
            if self.stress is None:self.stress=t
        else:self.stress=None
        if (err>LAG or duty>=675 or t-self.born>33 or
            (self.stress is not None and t-max(self.stress,self.progress)>.48)
            or t-self.progress>1.8):
            self.stage='unload'
            self.neutral=min(self.start[2],a.pos[2]-15)
            return
        # Shared 50 Hz clock. Shoulder assists at the start of the lift.
        wanted=clamp(min((LAG-err)/12,(43-abs(a.pos[3]-a.goal[3]))/8,
                         (45-abs(a.pos[1]-a.goal[1]))/8),0.,1.)
        self.scale+=clamp(wanted-self.scale,-.16,.05)
        elapsed=self.elapsed+self.scale*dt
        u=envelope(elapsed,self.span,60.)
        q=self.start[:]
        for i,w in ((1,1-(1-u)**8),(2,u),(3,1-(1-u)**2)):
            q[i]=round(self.start[i]+(self.target[i]-self.start[i])*w)
        if a.pos[2]-q[2]>LAG:return
        if q!=a.goal:a.step(q,3,{2:45,3:74,4:42})
        if q==a.goal:self.elapsed=elapsed
