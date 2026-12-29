"""No hardware. Exercise the real packet encoder against virtual joints."""
import math,json,statistics
from pathlib import Path
from types import SimpleNamespace
from trajectory4 import READ,FOLD,DESK,HIGH,LOOK,PROFILES,diff
from scene4 import Show
from servo import position_packet
from scenes import AXIS
class Arm:
    def __init__(self,folded=False):
        self.ids=[1,2,3,4,5]
        self.torque=[1]*5
        self.goal=(FOLD if folded else READ)[:]
        self.initial=self.goal[:]
        self.active_caps=[900]*5
        self.temp=[26]*5
        self.volts=[5.2]*5
        self.hold=self.warning=self.expected=False
        self.commands=[]
        self.update()
    def update(self):
        # Surrogate carrying offset, for checking endpoints only.
        b=self.goal[2]
        from trajectory4 import ramp
        up=ramp((self.goal[1]-1260)/225)
        lift=15+28*ramp((2955-b)/95)
        lift-=23*ramp((2450-b)/290)
        lift+=18*ramp((2160-b)/154)
        offset=round(11+up*(lift-11))
        self.pos=self.goal[:]
        self.pos[2]+=offset
        self.current_load=[40,80,offset*8,72,40]
        self.feedback=[[x,0,0,0,0,0] for x in self.goal]
    def step(self,q,amount,caps):
        assert len(q)==5 and diff(q,self.goal)<=amount<=3
        changes={i:x for i,x in enumerate(q,1) if x!=self.goal[i-1]}
        packet=position_packet(changes,caps)
        assert packet[4:7]==bytes((131,42,6)) and set(packet[7:-1:7])==set(changes) and sum(packet[2:])%256==255
        self.goal=q[:]
        self.commands.append(q[:])

def start(style='greet',fold=False,folded=False,seconds=60):
    a=Arm(folded)
    c=SimpleNamespace(a=a,phase='read',queue=[],reason='',valid_samples=0,pan_steps=0,greeted=False)
    r=Show(c,0.,style,seconds,fold)
    return a,c,r
def image(t,yaw,world):
    dx=1.28*(yaw-world)
    point=[.5+dx*x/sum(y*y for y in AXIS)/w for x,w in zip(AXIS,(640,360))]
    return dict(valid=True,count=5,stamp=t-.045,rotation=270,kind='shoulders',point=point,confidence=.92)
def simulate(style='greet',fold=False,folded=False,seconds=60,person=True,dip=False,log=None,*,initial=start,observe=None):
    a,c,r=initial(style,fold,folded,seconds)
    if type(a) is not Arm:
        raise TypeError('simulation requires virtual joints')
    d={}
    errors=[]
    missed=False
    frames=[]
    t=0.
    for j in range(13000):
        a.update()
        t+=.02+.001*math.sin(j*.117)
        if c.phase in ('look','scan','notice') and person and j%3==0:
            if c.phase=='notice':
                target=2260+81*math.sin((t-c.arrived)*.42)
                d=image(t,a.pos[0],target)
                errors.append(abs(1.28*(a.pos[0]-target)))
            elif c.phase=='scan' and t-c.arrived>.8:d=image(t,a.pos[0],2260)
        if dip and not missed and c.phase=='to_look' and t-c.arrived>1.6:
            r.recheck(t,4,4.6,[(i,5.2,23,0,0) for i in [33,61,86]])
            missed=True
        r.tick(t,d)
        if observe:
            observe(t, a, c)
        frames.append((round(t,4),c.phase,*a.goal))
        if r.finished:break
    assert r.finished and c.phase=='read' and diff(a.pos,DESK)<=22 and a.torque==[1]*5
    assert c.greeted==person and a.goal==READ
    if log:
        Path(log).write_text(json.dumps(frames,separators=(',',':')))
    return dict(simulated=True,style=style,seconds=round(t,2),events=r.events,show_outcome=c.show_outcome,
                frames=len(frames),steps=len(a.commands),
                max_delta=[max(abs(x[i]-y[i]) for x,y in zip(frames,frames[1:])) for i in range(2,7)],
                mean_error_px=round(statistics.mean(errors),2) if errors else None,pan_steps=c.pan_steps,final=a.pos)
if __name__=='__main__':
    print(json.dumps(simulate(fold=True,log='records/cycle.json')))
