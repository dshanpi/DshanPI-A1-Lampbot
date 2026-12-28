"""Scene state machine. The camera service never owns any servo."""
from lamp_arm import *
from taught_flow import Routine,taught_start,profile
from motion import PanFilter,PathSegment,PERIOD
import sys
import os
import traceback
AXIS=cal('yaw')['axis']
REFERENCE=CENTER['nose_raw_xy']
MODES=('rise','elbow','lift','guide','assist','ease','center','probe','demo','home','smart','look','follow','read','standby','pause','stop','left','right','dark','release')
def fresh(d,t):
    return bool(d.get('valid') and 0<=t-d['stamp']<.42 and d['count']>=3)
def error(d,t,compact=False):
    if not fresh(d,t) or d['rotation'] not in (180,270):return None
    if d['kind']!='shoulders' and d.get('nose') and d.get('nose_score',0)>.65 and d['confidence']>=.7:
        point=d['nose'];ref=REFERENCE;kind='nose'
    elif d['kind']=='nose' and d['confidence']>=.72:
        point=d['point'];ref=REFERENCE;kind='nose'
    elif d['kind']=='shoulders' and d['confidence']>=.62:
        point=d['point'];ref=[.5,.5];kind='shoulders'
    else:return None
    if not all(.02<x<.98 for x in point):return None
    if compact:ref=[.5,.5]
    return (kind,d['rotation']),sum((x-y)*w*k for x,y,w,k in zip(point,ref,(640,360),AXIS))

class Tracker:
    def __init__(self,compact=False):
        self.compact=compact
        self.previous=None
        self.stamp=-1
        self.received=-1
        self.n=0
        self.direction=0
        self.anchor=None
        self.err=None
        self.rate=PanFilter()
    def tick(self,d,t,pos,goal):
        pair=error(d,t,self.compact)
        if not pair:
            self.__init__(self.compact)
            return goal
        if d['stamp']==self.stamp:
            err=self.err if self.direction and self.n>=3 and t-self.received<.19 and t-self.stamp<.36 else None
            return clamp(self.rate.tick(t,err,goal),LOW,HIGH)
        if self.previous!=pair[0] or t-self.stamp>.5 or abs(pair[1]-self.err)>75:
            self.__init__(self.compact)
        self.stamp=d['stamp']
        self.received=t
        self.previous=pair[0]
        self.err=pair[1] if self.err is None else .78*self.err+.22*pair[1]
        e=self.err
        sign=0 if abs(e)<(16 if self.direction else 25) else (-1 if e>0 else 1)
        if self.direction!=sign:
            self.direction=sign
            self.n=0
            self.anchor=None
        self.n+=1
        if not sign or self.n<3:return self.rate.tick(t,None,goal)
        if self.anchor is None:self.anchor=pos,abs(e)
        start,best=self.anchor
        guard(not (abs(pos-start)>28 and abs(e)>best+45),'跟随偏差增大，检查镜头方向')
        if abs(e)<best:self.anchor=pos,abs(e)
        return clamp(self.rate.tick(t,e,goal),LOW,HIGH)

class Controller:
    def __init__(self,arm,t,config):
        self.a=arm
        self.routine=None
        self.table=at_table(arm.start) and not arm.compact
        self.table_seen=False
        # The elbow was relieved in place after a stalled attempt at centre.
        # No subsequent wrist or pan motion may write shoulders, elbow or roll.
        self.table_hold=arm.goal[:]
        self.clear_wrist=(self.table and arm.goal==[1954,1048,3082,2550,2589] and
                          max(abs(x-y) for x,y in zip(arm.goal,arm.pos))<=18)
        self.born=t
        self.wake_at=None
        self.greet_at=None
        self.search_at=None
        self.gaze_origin=None
        self.glimpses=[]
        self.eye_stamp=None
        self.greeted=False
        self.pan_steps=0
        self.valid_samples=0
        self.first_error=None
        self.best_error=None
        self.detected=False
        self.first_track=None
        self.mode=self.phase='idle'
        self.queue=[]
        self.segment=None
        self.last_step=t
        self.arrived=t
        self.seen=t
        self.last_pan=-10
        self.tracker=Tracker(self.a.compact or self.table)
        self.dim=config['dim_after'];self.off=config['off_after']
        self.reason=''
        self.done=False
        self.rest=None
        self.deadline=t+900
        self.until=0
        self.tracked=0
    def move(self,name,t):
        self.segment=None
        start=self.a.goal[:]
        if self.table and name=='center' and center_corridor(start,self.a.pos):
            self.queue=[POSES['follow'][:]]
        elif self.table:
            guard(name in ('look','read','follow','home','standby'),'桌面姿势不支持此动作')
            self.queue=[]
            # Hold shoulder, elbow and roll. Never pan with the head down.
            if name=='look':
                self.queue=[[*start[:3],2340,start[4]]]
            else:
                guard(self.table_seen,'须先空出灯头下方')
                pan=HOME
                pitch=2630 if name in ('read','home','standby') else 2340
                if start[0]!=pan:
                    guard(self.a.pos[3]<2500,'先抬起再转向')
                    self.queue.append([pan,*start[1:]])
                self.queue.append([pan,*start[1:3],pitch,start[4]])
        elif self.a.compact:
            self.queue=[]
            # With elbow at rest, replay only the proven wrist workspace.
            if abs(start[0]-HOME)>25:self.queue.append([HOME,*start[1:]])
            dest=self.a.start[:]
            dest[0]=HOME if name!='read' else POSES['read'][0]
            dest[3]=2340 if name in ('look','follow') else self.a.start[3]
            if name=='home':
                guard(abs(self.a.start[1]-RETURN[1])<=55 and abs(self.a.start[3]-RETURN[3])<=150,'回归姿势与起点不符，已保持')
                for i in self.a.ids:dest[i-1]=RETURN[i-1]
            self.queue.append(dest)
        else:
            self.queue=route(start,'follow' if name=='center' else name)
            if name in ('look','follow','center','read') and 'standby' in near(start):
                # A slow, bounded first movement verifies that shoulder and
                # elbow follow together, before the longer transition.
                middle=POSES['follow'][:]
                self.queue=[waypoint(start,middle,24),middle]+([] if name in ('center','follow') else [POSES[name][:]])
            if name in ('center','look','read','follow') and (low_start(start) or mid_lift(start)):
                self.queue=lift_path(start)
                if seated(start):self.queue=[paired_step(start)]+lift_path(paired_step(start))
                if name in ('look','read'):self.queue.append(POSES[name][:])
        if not self.a.compact and self.a.pos[2]>3110:
            guard(name in ('center','look','follow','read') and start[2]<=3110 and 'standby' in near(start),'先进行肘部收回')
            clearance=start[:]
            clearance[2]=min(3082,start[2]-20)
            guard(within(clearance),'折叠收回范围异常')
            self.queue=[clearance,waypoint(clearance,POSES['follow'],24),POSES['follow'][:]]
            if name in ('look','read'):self.queue.append(POSES[name][:])
            self.clearance=clearance
        else:self.clearance=None
        self.tracked=0
        self.phase='to_'+name
        self.tracker=Tracker(self.a.compact or self.table)
        self.until=t+15+sum(max(abs(x-y) for x,y in zip(p,q)) for p,q in zip([self.a.goal]+self.queue,self.queue))*.085
        self.rest=None
    def command(self,cmd,t,follow_seconds=12,resume_tracking=False):
        if cmd.startswith('bench_'):
            from pan_bench import PanBench
            self.routine=PanBench(self,t,cmd)
            return
        if cmd=='read' and self.phase=='pause' and getattr(self.a,'runtime_caps',{}).get(3)==900:
            from loaded_cycle import FinishDesk,return_hold
            guard(self.reason=='复测稳定，等待新指令' and return_hold(self.a)
                  and not self.table and not self.a.compact,'未确认回桌位置')
            self.mode='read'
            self.reason=''
            self.routine=FinishDesk(self,t,Tracker,error)
            return
        if resume_tracking:
            from loaded_cycle import tracking_hold
            guard(cmd=='smart' and self.phase=='pause' and self.reason=='复测稳定，等待新指令'
                and tracking_hold(self.a) and not self.table and not self.a.compact
                and self.a.runtime_caps.get(3)==900,'恢复跟随条件变化')
        self.segment=None
        self.clearance=None
        self.waiting_on_feedback=None
        guard(cmd in MODES,'未知命令')
        self.routine=None
        if cmd!='rise' and hasattr(self.a,'elbow_window'):
            self.a.elbow_window=27
            self.a.coordinated=False
        if cmd=='release':
            self.done=True
            self.reason='已确认支撑，释放扭矩'
            return
        if cmd in ('stop','dark','pause'):
            self.mode=self.phase='dark' if cmd=='dark' else 'pause'
            self.reason='灯光关闭，原位保持' if cmd=='dark' else '原位保持'
            self.queue=[]
            self.tracker=Tracker(self.a.compact or self.table)
            self.arrived=t
            return
        if self.table:
            if cmd in ('left','right','guide','assist','demo'):
                self.command('pause',t)
                self.reason='桌面起点不执行该动作'
                return
            if cmd=='center' and not center_corridor(self.a.goal,self.a.pos):
                self.command('pause',t)
                self.reason='未到五轴跟随中心，保持肩肘'
                return
            if cmd=='center' and center_corridor(self.a.goal,self.a.pos):
                guard(max(self.a.current_load)<205,'先保持原位')
                self.mode=cmd
                self.reason=''
                self.deadline=t+900
                self.move('center',t)
                return
            if cmd not in ('probe','lift','look','ease') and not self.table_seen and not (self.clear_wrist and cmd=='smart'):
                self.command('pause',t)
                self.reason='先单独抬头并核对离桌情况'
                return
            if cmd in ('probe','lift','look','smart') and self.a.goal[1:3]!=self.table_hold[1:3]:
                self.command('pause',t)
                self.reason='肩肘目标变化，重新核对后再执行'
                return
            if cmd in ('probe','lift'):
                q=self.a.goal[:]
                guard(q[0]==self.a.start[0] and q[3]>2340,'已到抬头位')
                if cmd=='probe':
                    q[3]=max(q[3]-22,2340)
                else:
                    q[3]=next(k for k in (2870,2730,2590,2450,2340) if k<q[3])
                self.queue=[q]
                self.phase='to_'+cmd;self.mode=cmd
                self.until=t+26;self.rest=None;self.reason=''
                return
        if cmd in ('left','right'):
            if self.phase not in ('follow','pause') or (not self.a.compact and 'follow' not in near(self.a.goal)):return
            self.command('pause',t)
            self.queue=[[clamp(self.a.goal[0]+(22 if cmd=='left' else -22),LOW,HIGH),*self.a.goal[1:]]]
            self.phase='to_pause';self.until=t+5;self.rest=None
            return
        self.reason=''
        self.deadline=t+900
        self.mode=cmd
        if cmd=='rise':
            from look_hold import LookHold
            self.rise=LookHold(self.a,t)
            self.rise.arm_limit()
            self.phase='rising'
            self.queue=[]
            return
        if cmd=='elbow':
            from elbow_lift import ElbowLift
            self.elbow_lift=ElbowLift(self.a,t)
            self.queue=[]
            self.phase='elbow_lift'
            return
        if cmd in ('assist','ease','guide'):
            if cmd=='assist':
                guard(max(self.a.current_load)<210,'必须先减载')
                dest=assist(self.a.goal)
            elif cmd=='ease':
                dest,self.relief_joint=force_relief(self.a.goal,self.a.pos,self.a.current_load)
            else:
                dest=test_shift(self.a.goal,self.guide_delta)
                guard(max(self.a.current_load)<205 and max(abs(x-y) for x,y in zip(self.a.goal,self.a.pos))<=23,'当前位置不允许微调')
            self.queue=[dest]
            self.until=t+8;self.phase='to_'+cmd;self.rest=None;self.arrived=t
            return
        if cmd=='probe':
            if mid_rest(self.a.goal) and max(self.a.current_load)<145 and max(abs(x-y) for x,y in zip(self.a.pos,self.a.goal))<=10:
                self.queue=[test_shift(self.a.goal,[18,-8,0])]
                self.until=t+8;self.phase='to_probe';self.rest=None;self.arrived=t
                return
            if raised_rest(self.a.goal) and max(self.a.current_load)<150 and max(abs(x-y) for x,y in zip(self.a.pos,self.a.goal))<=10:
                dest=self.a.goal[:]
                dest[1]+=20
                dest[2]-=8
                dest[3]+=12
                self.queue=[dest]
                self.until=t+8;self.phase='to_probe';self.rest=None;self.arrived=t
                return
            if ((at_probe_rest(self.a.goal) or (low_start(self.a.goal) and self.a.goal[1]==1235 and 3000<=self.a.goal[2]<=3011)) and
                max(abs(x-y) for x,y in zip(self.a.goal,self.a.pos))<=18 and max(self.a.current_load)<155):
                dest=self.a.goal[:]
                dest[1]+=20
                self.queue=[dest]
                self.until=t+8
                self.phase='to_probe'
                self.rest=None
                self.arrived=t
                return
            guard(not self.a.compact and max(abs(x-y) for x,y in zip(self.a.pos,self.a.start))<=10,'起点已变化')
            self.queue=[paired_step(self.a.start) if seated(self.a.start) else waypoint(self.a.start,POSES['look'],24)]
            self.until=t+12
            self.phase='to_probe'
            self.rest=None
            self.arrived=t
            return
        if cmd in ('demo','smart'):
            self.queue=[]
            self.tracker=Tracker(self.a.compact or self.table)
            self.phase='waking'
            self.wake_at=t
            self.greet_at=self.search_at=self.gaze_origin=None
            self.glimpses=[]
            self.eye_stamp=None
            self.greeted=False
            self.pan_steps=self.valid_samples=0
            self.first_error=self.best_error=self.first_track=None
            self.detected=False
            self.arrived=t
            if cmd=='smart' and not self.table and not self.a.compact and (taught_start(self.a.goal) or resume_tracking):
                if getattr(self.a,'runtime_caps',{}).get(3)==900:
                    from loaded_cycle import LoadedCycle,ContinueFollow
                    self.routine=(ContinueFollow if resume_tracking else LoadedCycle)(self,t,Tracker,error)
                    if type(follow_seconds) is int and 12<=follow_seconds<=60:
                        self.routine.follow_seconds=follow_seconds
                else:self.routine=Routine(self,t,Tracker,error)
        else:self.move(cmd,t)
    def glance(self,phase,t,axis,target):
        self.segment=None
        dest=self.a.goal[:]
        dest[axis]=target
        self.queue=[dest]
        self.phase='to_'+phase
        self.rest=None
        self.until=t+14
    def daily(self,t,d):
        phase=self.phase
        if phase=='read':
            return True
        if phase=='look':
            self.gaze_origin=self.a.goal[0]
            self.search_at=t
            self.glance('peek_left',t,0,min(HIGH,self.gaze_origin+50))
            return True
        if phase in ('to_peek_left','peek_left','to_peek_right','peek_right'):
            # Count only independent, fresh frames and interrupt a glance on acquisition.
            if d.get('stamp')!=self.eye_stamp:
                self.eye_stamp=d.get('stamp')
                pair=error(d,t,self.a.compact or self.table)
                if pair is not None:self.glimpses.append((t,pair[1]))
            self.glimpses=[e for e in self.glimpses if t-e[0]<1.35]
            if len(self.glimpses)>=3 and t-self.search_at>.8 and fresh(d,t):
                offsets=sorted(v for _,v in self.glimpses[-5:])
                if offsets[-1]-offsets[0]<72:
                    self.queue=[]
                    self.rest=None
                    self.detected=True
                    self.phase='notice'
                    self.arrived=t
                    self.valid_samples=len(offsets)
                    self.first_error=abs(offsets[len(offsets)//2])
                    self.best_error=self.first_error
                    return True
            if phase=='peek_left' and t-self.arrived>.45:
                self.glance('peek_right',t,0,max(LOW,self.gaze_origin-50))
                return True
            if phase=='peek_right' and t-self.arrived>.8:
                self.move('read',t)
                return True
            return not self.queue
        if phase=='notice':
            if error(d,t,self.a.compact or self.table) is not None:self.seen=t
            if t-max(self.seen,self.arrived)>1.4:
                self.move('read',t)
                return True
            if t-self.last_step>=PERIOD*.65:
                v=self.tracker.tick(d,t,self.a.pos[0],self.a.goal[0])
                v=clamp(v,max(LOW,self.gaze_origin-118),min(HIGH,self.gaze_origin+118))
                if self.tracker.err is not None:
                    self.best_error=min(self.best_error,abs(self.tracker.err))
                if v!=self.a.goal[0]:
                    self.a.step([v,*self.a.goal[1:]],3,{1:74})
                    self.pan_steps+=1
                    self.last_pan=t
                self.last_step=t
            if t-self.arrived>=4.5 and t-self.seen>.42:
                self.move('read',t)
                return True
            if t-self.arrived>=4.5 or (t-self.arrived>1.1 and self.tracker.err is not None and abs(self.tracker.err)<24):
                self.greet_at=t
                self.greeted=True
                self.nod_top=self.a.goal[3]
                self.glance('nod',t,3,min(BOUNDS[3][1],self.nod_top+52))
            return True
        if phase=='nod':
            if t-self.arrived>.16:self.glance('smile',t,3,self.nod_top)
            return True
        if phase=='smile':
            if t-self.arrived>.36:self.move('read',t)
            return True
        return False
    def park(self,t,reason):
        if self.mode not in ('standby','home'):
            self.command('standby' if self.a.compact and abs(self.a.start[1]-RETURN[1])>55 else 'home',t)
            self.reason=reason
    def update(self,t,d):
        if self.done:return
        if self.phase in ('pause','dark','standby','home'):
            if self.a.warning:self.reason='温度偏高，请支撑灯头'
            return
        if self.a.warning:
            self.command('pause',t)
            self.reason='温度偏高，请支撑灯头'
            return
        if self.phase=='rising':
            result=self.rise.tick(t)
            if result:
                self.command('pause',t)
                self.reason=result
            return
        if self.phase=='elbow_lift':
            result=self.elbow_lift.tick(self.a,t)
            if result:
                self.command('pause',t)
                self.reason=result
            return
        if self.routine is not None:
            self.routine.tick(t,d)
            return
        if self.phase=='center' or (self.phase=='read' and self.mode in ('smart','read')):return
        if t>=self.deadline:self.park(t,'15 分钟保护')
        if self.phase=='waking':
            if t-self.wake_at>=4.2:self.move('look',t)
            return
        if self.mode=='smart' and self.daily(t,d):return
        if self.queue:
            guard(t<self.until,'转场超时')
            dest=self.queue[0]
            if self.a.goal==dest:
                if self.rest is None:self.rest=t
                if t-self.rest>(.16 if max(abs(x-y) for x,y in zip(self.a.pos,dest))<=20 else .45):
                    guard(max(abs(x-y) for x,y in zip(self.a.pos,dest))<=26,'到位偏差过大')
                    origin=getattr(self.a,'start',[])
                    if len(origin)==5 and seated(origin) and dest==paired_step(origin) and len(self.queue)>1:
                        guard(self.a.pos[1]>=origin[1]+3 and self.a.pos[2]<=origin[2]-3,'肩肘未同步离开起点')
                    if getattr(self,'clearance',None)==dest:
                        guard(self.a.pos[2]<=3108,'肘部未收回，禁止肩部转动')
                        self.clearance=None
                    self.queue.pop(0);self.rest=None
                    if not self.queue:
                        self.segment=None
                        self.phase=self.phase[3:]
                        self.arrived=self.seen=t
                        if self.table and self.phase=='center' and self.a.goal==POSES['follow']:
                            self.table=False
                            self.tracker=Tracker(False)
                        if self.table and self.phase in ('look','lift') and self.a.goal[3]==2340 and self.a.pos[3]<=2363:
                            self.table_seen=True
                        if self.table and self.phase=='ease' and self.a.goal==[1954,1048,3082,2550,2589]:
                            self.table_hold=self.a.goal[:]
                            self.clear_wrist=True
                        if self.phase in ('probe','lift','assist','ease','guide'):
                            self.command('pause',t)
                            self.reason='小幅试验完成，保持扭矩'
                        if self.phase=='standby':self.reason='待机保持，灯光关闭'
                        if self.phase=='home':self.reason='已回到桌面照明高度，保持扭矩' if self.table else '已回归并保留扭矩' if self.a.compact else '已回归并保持，肘部保留 46 刻度余量'
            else:
                if self.segment is None or self.segment.dest!=tuple(dest):
                    self.segment=PathSegment(self.a.goal,dest,t)
                if self.table and self.phase=='to_center' and dest==POSES['follow']:
                    guard(center_corridor(self.a.goal,self.a.goal) and self.a.pos[2]<=3105,'偏离展开轨迹')
                    self.segment.rate=30.
                    self.segment.caps={i:min(34,v) for i,v in self.segment.caps.items()}
                elif self.table and self.phase!='to_ease':
                    guard(all(dest[k]==self.a.goal[k]==self.table_hold[k] for k in (1,2,4)),'非抬头关节目标变化')
                    guard(dest[0]==self.a.goal[0] or (self.table_seen and self.a.pos[3]<2500),'灯头未离桌，不转底座')
                    guard(2340<=dest[3]<=max(self.a.goal[3],2630),'俯仰超出抬头区')
                    rate=15 if self.phase=='to_probe' else (24 if self.segment.source[3]>2800 else 32)
                    self.segment.rate=rate
                    self.segment.caps={i:min(v,rate+4) for i,v in self.segment.caps.items()}
                if self.phase=='to_ease':
                    j=self.relief_joint
                    if abs(self.a.pos[j]-self.a.goal[j])<=10 or (self.a.pos[j]-self.a.goal[j])*(dest[j]-self.a.goal[j])<0:
                        self.command('pause',t)
                        return
                    guard(max(self.a.current_load)<225,'减载检查失败')
                    self.segment.rate=12.
                    self.segment.caps={j+1:16}
                if self.phase=='to_guide':
                    if max(self.a.current_load)>=210 or max(abs(x-y) for x,y in zip(self.a.goal,self.a.pos))>=24:
                        self.command('pause',t)
                        self.reason='反馈偏差偏大，停止微调'
                        return
                    self.segment.rate=18.
                    self.segment.caps={i:22 for i in self.segment.caps}
                if self.phase=='to_assist':
                    guard(max(self.a.current_load)<215 and max(abs(x-y) for x,y in zip(self.a.pos,self.a.goal))<25,'辅助动作压力过高')
                    self.segment.rate=18.
                    self.segment.caps={2:22,4:20}
                if getattr(self,'clearance',None)==dest:
                    guard(self.a.pos[2]<3139,'肘部靠近限位，已停止')
                    self.segment.rate=14.
                    self.segment.caps={3:20}
                if not self.a.compact and self.a.goal[2]>2650 and (self.table or self.phase in ('to_center','to_look','to_follow','to_read','to_probe')) and self.phase!='to_ease':
                    if self.segment.source[2]>2650:
                        self.segment.rate=min(30.,self.segment.rate)
                        self.segment.caps={i:min(34,v) for i,v in self.segment.caps.items()}
                    residual=[abs(x-y) for x,y in zip(self.a.goal,self.a.pos)]
                    lag=max(residual)
                    if lag>=24 or max(self.a.current_load)>=215:
                        self.segment.time=t
                        if not hasattr(self,'waiting_on_feedback') or self.waiting_on_feedback is None:self.waiting_on_feedback=t
                        if t-self.waiting_on_feedback>.32:
                            self.command('pause',t)
                            i=residual.index(lag) if lag>=24 else self.a.current_load.index(max(self.a.current_load))
                            self.reason=f'{i+1} 号偏差 {residual[i]} 格，输出读数 {self.a.current_load[i]}，已停止追加目标'
                        return
                    self.waiting_on_feedback=None
                self.segment.advance(self.a,t)
                self.last_step=t
            return
        if self.phase=='pause':return
        if fresh(d,t):
            self.seen=t
            if self.phase in ('look','follow'):self.detected=True
        if self.mode=='demo':
            if self.phase=='read' and t-self.arrived>=12:
                self.park(t,'演示完成，回到指定位置')
                return
            if self.phase=='follow' and (t-self.arrived>=40 or
                  (self.first_track is not None and t-self.first_track>=18 and t-self.arrived>=20)):
                self.move('read',t)
                return
        if self.mode!='read' and t-self.seen>=self.off:
            self.park(t,'未检测到人，返回待机')
            return
        if self.phase=='look' and self.mode=='demo':
            if (fresh(d,t) and t-self.arrived>1.2) or (self.mode=='demo' and t-self.arrived>=5):
                self.move('follow',t)
        elif self.phase=='follow':
            if t-self.last_step>=PERIOD*.65:
                v=self.tracker.tick(d,t,self.a.pos[0],self.a.goal[0])
                if self.mode=='demo':
                    v=clamp(v,HOME-158,HOME+158)
                if self.tracker.n>=5 and fresh(d,t):
                    self.tracked+=1
                    self.valid_samples+=1
                    e=abs(self.tracker.err)
                    if self.first_track is None:
                        self.first_track=t
                        self.first_error=e
                    self.best_error=min(self.best_error,e) if self.best_error is not None else e
                if v!=self.a.goal[0]:
                    prev=self.a.goal[0]
                    self.a.step([v,*self.a.goal[1:]],3,{1:74})
                    if prev!=self.a.goal[0]:self.pan_steps+=1
                    self.last_pan=t
                self.last_step=t
    def report(self,t):
        light='sensor'
        if self.mode in ('standby','dark','home') or self.done:light='dark'
        elif self.phase=='center':light='full'
        elif self.phase=='waking':light='wake'
        elif self.mode=='smart':
            if self.phase in ('read','to_prepare'):light='full'
            elif self.phase=='to_read':light='settle'
            elif self.phase in ('to_nod','nod','to_smile','smile'):light='greet'
            else:light='curious'
        elif self.mode=='read' or self.phase=='to_read' or (self.phase=='read' and self.mode=='demo'):light='full'
        elif self.phase in ('look','follow') and self.mode in ('demo','smart'):light='attention'
        elif self.phase in ('read','to_prepare'):light='full' if t-self.seen<self.dim else 'dim'
        elif self.phase.startswith('to_'):light='dim'
        if self.routine is not None and self.phase=='notice':light='curious'
        tracking=self.phase in ('follow','notice')
        return dict(pan_acc=getattr(self.a,'pan_acc',None),follow_seconds=getattr(self.routine,"follow_seconds",None),centering=self.routine.follow.report() if hasattr(self.routine,'follow') else None,feedback=getattr(self.a,'feedback',[]),cap6=getattr(self.a,'runtime_caps',{}).get(6),actual_caps=getattr(self.a,'active_caps',[]),elbow_window=getattr(self.a,'elbow_window',27),short_reach=bool(self.routine and self.routine.short_reach),taught_cycle=self.routine is not None,nods=self.routine.completed if self.routine else 0,wrist_clear=self.clear_wrist,table=self.table,raised=self.table_seen,center_ready=self.table and center_corridor(self.a.goal,self.a.pos),profile='compact' if self.a.compact or self.table or (self.routine and self.routine.short_reach) else 'taught',at=time.time(),pid=os.getpid(),active=not self.done,mode=self.mode,phase=self.phase,
              greet_at=self.greet_at,greeted=self.greeted,search_at=self.search_at,wake_at=self.wake_at,person_seen=self.detected,track_samples=self.valid_samples,pan_steps=self.pan_steps,
              first_error=self.first_error,best_error=self.best_error,
              last_anomaly=getattr(self.a,'last_anomaly',None),
              min_voltage=getattr(self.a,'minvolt',None),peak_load=getattr(self.a,'maxload',None),peak_error=getattr(self.a,'maxerr',None),
              torque_on=getattr(self.a,'torque',[]),volts=getattr(self.a,'volts',[]),
              start=self.a.start,ids=self.a.ids,limits={str(i):word(v) for i,v in self.a.original.items()},load=self.a.current_load,
              ticks=self.a.pos,goals=self.a.goal,temperature=max(self.a.temp),temps=self.a.temp,pan_degrees=round((self.a.pos[0]-HOME)*D,1),
              at_limit=self.a.goal[0] in (LOW,HIGH),moves=self.a.steps,light=light,
              following=tracking and t-self.last_pan<.35,tracking=tracking,
              reason=self.reason,seconds_left=max(0,int(self.deadline-t)),error_px=self.tracker.err)

stopping=False
def halt(*_):
    global stopping
    stopping=True
def camera_ok():
    s=load('state.json')
    return s['mode']=='auto' and not s['camera_fault'] and abs(s['at']-time.time())<2.5

def write_status(c,token,seq,phase=None,reason=None):
    h=dict(c.report(time.monotonic()),session=token,seq=seq)
    if phase:h['phase']=phase
    if reason:h['reason']=reason
    store('scene-state.json',h)

def supervise(a,token,req,adopt=False,initial_fault=''):
    global stopping
    signal.signal(signal.SIGTERM,halt)
    signal.signal(signal.SIGINT,halt)
    c=Controller(a,time.monotonic(),load('options.json'))
    seq=req['seq']
    c.command('pause' if initial_fault else ('dark' if adopt else req['cmd']),time.monotonic())
    last=-10
    fault=initial_fault
    recheck=Recheck()
    thermal=ThermalReview()
    recheck.loaded=getattr(a,'runtime_caps',{}).get(3)==900
    recheck.parked=bool(req.get('review_desk'))
    if req.get('verify_supply'):
        recheck.start(time.monotonic(),extended=bool(req.get('verify_minute')))
        c.reason='静止复测，等待稳定反馈'
    cleared_at=-100.
    confirm=0
    prev_phase=None
    deadline=time.monotonic()
    while True:
        t=time.monotonic()
        try:
            a.check()
            if confirm and not fault and (recheck.parked or c.phase=='read') and 4.7<=min(a.volts)<4.9:
                from loaded_cycle import desk_hold
                # A borderline follow-up while stationary invalidates all
                # accumulated samples. Start a new minute without any motion.
                guard(recheck.loaded and desk_hold(a) and max(a.temp)<38 and not a.warning
                      and thermal.since is None and all(row[4:]==[0,0] for row in a.feedback),
                      '复测仍有异常')
                c.command('pause',t)
                recheck.start(t,extended=True)
                recheck.parked=True
                a.desk_verified=-1000
                confirm=0
                c.reason='静止复测，等待连续稳定 60 秒'
            if confirm:
                guard(min(a.volts)>=4.9 and max(a.temp)<(42 if c.phase=='read' or recheck.parked or c.routine is not None else 40) and not a.hold,'复测仍有异常')
                confirm-=1
                if hasattr(c.routine,'pause_clock'):c.routine.pause_clock(t)
                elif c.routine is not None and hasattr(c.routine,'last'):c.routine.last=t
                if c.phase=='rising':
                    c.rise.last=t
            if not fault and thermal.since is not None:
                if thermal.observe(t,a):
                    lag=max(abs(x-y) for x,y in zip(a.pos,a.goal))
                    can_continue=(thermal.short and lag<=18 and max(a.current_load)<155
                                  and c.phase not in ('pause','dark','standby','home','center','read')
                                  and c.mode in ('smart','read','follow','look','center','demo'))
                    if can_continue:
                        # Restart the interpolation from the held target, never catch up.
                        c.segment=None
                        c.last_step=t
                        c.tracker=Tracker(a.compact or c.table)
                        c.glimpses=[]
                        c.eye_stamp=None
                        c.reason=''
                    elif c.phase not in ('pause','dark','standby','home','center','read'):
                        c.command('pause',t)
                        c.reason='温度复测通过，已停止，等待新指令'
                    print('temperature rechecked',thermal.count,can_continue,a.pos,a.temp,flush=True)
            if not fault and (recheck.sample_at is not None or recheck.only_relief):
                from look_hold import steady
                loaded=(getattr(a,'runtime_caps',{}).get(3) in (800,900) and steady(a.pos,a.goal,a.current_load))
                from loaded_cycle import desk_hold,held_transition,return_hold
                parked=recheck.loaded and desk_hold(a)
                partial=recheck.loaded and held_transition(a)
                returning=recheck.loaded and return_hold(a)
                from pan_bench import desk_pan
                stationary_pan=recheck.loaded and desk_pan(a) and all(r[4:]==[0,0] for r in a.feedback)
                active=[0,4] if partial else [0,1,3,4] if loaded or parked or returning or stationary_pan else range(5)
                if recheck.sample_at is not None and int(t)%10==0 and int(t*10)%10<2:
                    print('review',int(t),recheck.count,min(a.volts),max(a.temp),flush=True)
                if recheck.observe(t,a.volts,max(abs(a.pos[k]-a.goal[k]) for k in active),max(a.temp),max(a.current_load[k] for k in active)):
                    c.command('pause',t)
                    c.reason='电压已稳定，等待减载' if recheck.only_relief else '复测稳定，等待新指令'
                    if parked and recheck.parked and not recheck.only_relief:
                        if recheck.extended and max(a.temp)<=40:
                            a.desk_verified=t
                        c.phase=c.mode='read'
                        c.reason='静止复测通过，桌面照明，五轴持续保持'
                    recheck.parked=False
                elif recheck.only_relief and c.phase=='pause' and max(abs(x-y) for x,y in zip(a.pos,a.goal))<=18 and max(a.current_load)<155:
                    recheck.only_relief=False
                    c.reason='减载完成，保持原位'

        except ThermalSample as e:
            if not fault:
                try:
                    guard(recheck.sample_at is None,'多项复测异常，保持保护')
                    thermal.start(t,e)
                    if not thermal.short and c.phase not in ('pause','dark','standby','home','center','read'):
                        c.command('pause',t)
                    print('thermal review',str(e),thermal.short,flush=True)
                except RuntimeError as repeated:
                    fault=str(repeated)
                    c.command('pause',t)
        except SupplySample as e:
            # Verified isolated sample: suspend the trajectory clock and require
            # five new healthy bus frames. No writes before all five pass.
            if (not fault and not confirm and not a.hold and not a.warning and
                getattr(a,'runtime_caps',{}).get(3) in (800,900) and t-cleared_at>=2 and
                thermal.since is None and (recheck.sample_at is None or c.phase=='pause') and (c.phase in ('pause','rising') or c.phase=='read' or c.routine is not None)
                and a.last_anomaly['id'] in (4,5) and a.last_anomaly['volts']>=4.1 and
                len(a.last_anomaly['samples'])==3 and
                all(4.9<=v<=5.9 and 0<temp<38 and not state for _,v,temp,state,_ in a.last_anomaly['samples'])
                and all(v>=4.9 for i,v in enumerate(a.volts,1) if i!=a.last_anomaly['id'])):
                cleared_at=t
                confirm=12 if a.last_anomaly['volts']<4.5 else 5
                print('confirming isolated sample',t,a.last_anomaly,flush=True)
                time.sleep(.02)
                continue
            if c.phase=='read' and recheck.loaded:recheck.parked=True
            c.command('pause',t)
            if not fault:
                try:
                    guard(thermal.since is None,'温度复测期间电压异常')
                    a.desk_verified=-1000
                    recheck.start(t,extended=bool(getattr(a,'last_anomaly',None) and a.last_anomaly['volts']<4.5))
                except RuntimeError as repeated:fault=str(repeated)
                c.reason=str(e)+('，等待连续稳定 60 秒' if recheck.extended else '')
        except Exception as e:
            if not fault:
                print('motion inhibited',str(e),flush=True)
                fault=str(e)
            c.command('pause',t)
        if stopping:
            c.command('pause',t)
            write_status(c,token,seq,'unmonitored','进程已停止，未发送卸力指令，请支撑灯头并检查设备')
            return
        try:
            q=load('scene-request.json')
            if q['session']!=token:raise RuntimeError('会话变化，停止移动')
            if q['seq']!=seq:
                t=time.monotonic()
                seq=q['seq']
                cmd=q['cmd']
                if cmd=='release' and q.get('supported') is True and 0<=t-q['stamp']<2:
                    a.release()
                    c.command('release',t)
                    write_status(c,token,seq,'released')
                    return
                if cmd in ('pause','stop','dark'):
                    recheck.parked=False
                    c.command(cmd,t)
                elif confirm or thermal.since is not None:
                    c.command('pause',t)
                    c.reason='复测期间取消动作，不重放指令'
                elif cmd!='release' and not fault and recheck.sample_at is None and not a.warning and 0<=t-q['stamp']<2:
                    if recheck.loaded and max(a.temp)>=40 and not (cmd=='smart' and max(a.temp)==40 and t-getattr(a,'desk_verified',-1000)<90):
                        c.reason='继续保持，等待降温至 40°C 以下'
                    elif not recheck.only_relief or (cmd=='ease' and max(a.current_load)<215 and min(a.volts)>=5 and max(a.temp)<38):
                        if cmd=='guide':
                            guard(c.phase=='pause' and q.get('origin')==a.goal,'联动起点不符')
                            c.guide_delta=q.get('delta',[])
                        c.command(cmd,t,q.get("follow_seconds",12),q.get("resume_tracking") is True)
            if not confirm and not fault and recheck.sample_at is None and thermal.since is None:
                light_mode=load('options.json')['mode']
                if c.mode in ('rise','elbow','center','probe','lift','assist','ease','guide') and light_mode=='on':pass
                elif light_mode!='auto':
                    if c.phase not in ('pause','dark','standby','home'):c.command('dark',t)
                elif c.phase not in ('pause','dark','standby','home','to_standby','to_home') and not camera_ok() and not (c.phase=='read' and c.mode in ('smart','read')):
                    c.command('pause',t)
                    c.reason='视觉服务中断，原位保持'
                try:d=load('target.json')
                except (FileNotFoundError,ValueError):d={}
                c.update(t,d)
            if c.phase!=prev_phase:
                print('stage',time.time(),c.mode,c.phase,a.pos,'tracking',c.pan_steps,c.reason,flush=True)
                prev_phase=c.phase
            if t-last>(.08 if c.queue or c.phase in ('notice','follow','elbow_lift','rising') else .18):
                pending=thermal.since is not None or recheck.sample_at is not None
                checking='thermal_review' if thermal.since is not None else 'recheck'
                msg='温度连续复测中，暂停发送目标' if thermal.since is not None else None
                write_status(c,token,seq,'fault_hold' if fault else (checking if pending else None),fault or msg)
                last=t
        except Exception as e:
            c.command('pause',t)
            if not fault:print('command inhibited',str(e),flush=True)
            fault=str(e)
            try:write_status(c,token,seq,'fault_hold',fault)
            except OSError:pass
        running=(c.routine is not None or c.phase in ('elbow_lift','rising')) and c.phase!='read' and recheck.sample_at is None and thermal.since is None
        deadline+=.12 if fault or (recheck.extended and recheck.sample_at is not None) else (.02 if running else PERIOD)
        now=time.monotonic()
        if deadline<now:deadline=now+.003
        time.sleep(max(0,deadline-now))

def main(token):
    signal.signal(signal.SIGTERM,halt)
    signal.signal(signal.SIGINT,halt)
    req=load('scene-request.json')
    if sys.argv[2:]==['--adopt-home']:
        h=load('scene-state.json')
        guard(h['session']==token==req['session'] and h['seq']==req['seq'],'会话不匹配')
        with bus() as fd:
            a=Arm(fd,held=h)
            supervise(a,token,req,adopt=True)
        return
    guard(req['session']==token and 0<=time.monotonic()-req['stamp']<5,'启动指令过期')
    guard((req['cmd'] in ('center','probe') and load('options.json')['mode']=='on') or (req['cmd'] in ('probe','demo','smart','read','look','follow','standby','home') and camera_ok()),'摄像头或照明服务未就绪')
    with bus() as fd:
        a=Arm(fd)
        guard(req['profile']==('compact' if a.compact else 'taught') and max(abs(x-y) for x,y in zip(req['start'],a.start))<=6,'姿势变化，已取消联动')
        guard(load('scene-request.json')==req and not stopping,'启动取消')
        guard(not a.compact,'当前肘部接近限位，不能执行完整抬头，请在有支撑且无扭矩时展开到示教姿势')
        guard(not a.retract or req['cmd'] in ('center','smart','read','follow','look'),'折叠起点请先回到跟随中心')
        guard(not at_table(a.start) or req['cmd']=='probe','桌面起点只允许先微抬')
        if req['cmd']=='smart' and taught_start(a.start):profile()
        try:a.engage(lambda:stopping or load('scene-request.json')!=req)
        except Exception as e:
            print('engage inhibited',str(e),flush=True)
            a.last=time.monotonic()
            a.retracting=False
            supervise(a,token,req,initial_fault=str(e))
            return
        supervise(a,token,req)
if __name__=='__main__':
    try:main(sys.argv[1])
    except BaseException as e:
        traceback.print_exc()
        store('scene-state.json',dict(active=False,phase='fault',reason='控制中断，未自动卸力。'+str(e),session=sys.argv[1],at=time.time()))
        sys.exit(1)
