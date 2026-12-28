"""Isolated, feedback-paced ID 3 lift in the supported partial lift posture."""
from lamp_arm import guard,within,clamp

def eligible(q,pos):
    return (within(q) and within(pos) and max(abs(a-b) for a,b in zip(pos,q))<=18 and
            all(abs(a-b)<=m for a,b,m in zip(q,[2027,1479,2954,2610,2586],[6,6,5,6,6])))
class ElbowLift:
    def __init__(self,a,t):
        guard(eligible(a.goal,a.pos) and max(a.current_load)<155 and min(a.volts)>=5 and max(a.temp)<38,'肘部起点未通过')
        self.origin=a.pos[:]
        self.start=a.goal[:]
        self.last=self.born=self.progress_at=t
        self.best=self.origin[2]
        self.goal=2180
        self.residual=self.speed=0.
        self.retreat=None
        self.arrived=None
    def tick(self,a,t):
        guard(a.torque==[1]*5+[0] and not a.hold and max(a.temp)<38 and within(a.pos) and within(a.goal),'肘部抬升状态异常')
        guard(all(a.goal[i]==self.start[i] and abs(a.pos[i]-self.origin[i])<=12 for i in (0,1,3,4)),'其他轴偏移')
        dt=clamp(t-self.last,0,.04)
        self.last=t
        err=a.pos[2]-a.goal[2]
        load=a.current_load[2]
        guard(-12<=err<=25 and max(a.current_load)<215 and a.pos[2]<=self.origin[2]+4,'肘部偏差或输出异常')
        if a.pos[2]<=self.best-3:
            self.progress_at=t
            self.best=a.pos[2]
        if self.retreat is not None:
            if err<=14 or a.goal[2]>=self.retreat or load<115:
                return '3 号未完成抬头，已停止追加目标，保持扭矩'
            self.send(a,a.goal[2]+1,16)
            return
        if a.goal[2]==self.goal:
            if self.arrived is None:self.arrived=t
            if t-self.arrived>.5:
                guard(abs(err)<=20,'未到抬头位')
                return '肘部抬头到位，保持扭矩'
            return
        if t-self.progress_at>1.15 or t-self.born>60 or err>=24 or load>=205:
            self.retreat=min(a.goal[2]+10,self.start[2],a.pos[2]-13)
            return
        desired=min(60.,(a.goal[2]-self.goal)*2+5.,max(0.,(23-err)*6.))
        self.speed+=clamp(desired-self.speed,-dt*160,dt*110)
        self.residual=min(2.99,self.residual+self.speed*dt)
        step=min(int(self.residual),max(0,23-err),a.goal[2]-self.goal)
        if step and load<195:
            self.send(a,a.goal[2]-step,68)
            self.residual-=step
    def send(self,a,new,speed):
        p=a.goal[:]
        p[2]=new
        guard(self.goal<=new<=self.start[2] and abs(new-a.pos[2])<=23 and within(p),'肘部未进入轨迹')
        a.step(p,2,{3:speed})
