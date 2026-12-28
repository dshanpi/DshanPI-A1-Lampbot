"""Local lighting presets. Pure functions, no motion or camera dependencies."""
import math
import moods
TIMERS=('focus','sunset')
ACTIONS=TIMERS+tuple(moods.LABELS)+('save-light','favorite','normal')
def select(cfg,action,now,minutes=None):
    c=dict(cfg)
    if action in moods.LABELS:return moods.choose(c,action,now)
    if action=='save-light':
        c['favorite']=[c['brightness'],c['color']]
        return c
    if action=='favorite':
        b,col=c.get('favorite',(15,'warm'))
        if col not in ('warm','cool','night','white') or not 1<=b<=35:
            raise ValueError('请重新收藏当前灯光')
        c.update(color=col,brightness=b)
    c.update(mode='auto',intent=action if action in TIMERS else 'normal',
             track=False,preflight=0)
    c.pop('timer',None)
    if action in TIMERS:
        m=minutes if minutes is not None else (25 if action=='focus' else 30)
        if not 1<=m<=120:raise ValueError('定时范围 1 至 120 分钟')
        c['timer']={'start':now,'seconds':m*60}
    return c

def program(c,now):
    extra=moods.values(c,now)
    if extra:return extra
    key=c.get('intent')
    if c.get('mode')!='auto' or key not in (*TIMERS,'normal'):return None
    base=c['brightness']
    normal=('normal',c['color'],base,0)
    if key=='normal':return normal
    timer=c.get('timer',{})
    start=timer.get('start',0)
    total=timer.get('seconds',0)
    if not 60<=total<=7200 or not 0<start<=now:return normal
    age=now-start
    left=max(0,math.ceil(total-age))
    if key=='focus':
        if left:return ('focus','white',base,left)
        if age<total+300:return ('break','warm',max(1,round(base*.42)),math.ceil(total+300-age))
        return normal
    # Smooth fade to a dim amber light and stay off until a new user action.
    if not left:return ('sleep','night',0,0)
    x=age/total
    return ('sunset','night',max(1,round(min(12,base)*.5*(1+math.cos(math.pi*x)))),left)

def rgb(tint,level,colors):
    r,g,b=colors[tint]
    return tuple(round(x*level/100) for x in (g,r,b))

class Fade:
    def __init__(self):
        self.src=self.dest=None
        self.start=0.
    def value(self,now):
        u=max(0.,min(1.,(now-self.start)/1.25))
        k=u*u*(3-2*u)
        return tuple(round(a+(b-a)*k) for a,b in zip(self.src,self.dest))
    def update(self,target,now,smooth):
        if self.dest is None or not smooth:
            self.src=self.dest=target
            self.start=now-2.
        elif self.dest!=target:
            self.src=self.value(now)
            self.dest=target
            self.start=now
        return self.value(now)
