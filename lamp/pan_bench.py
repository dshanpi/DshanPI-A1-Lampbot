"""Fixed, supervised pan comparison. All serial access stays in Arm."""
import json, time
from pan_damping import PanDamping, PanCompliance
from pathlib import Path
from lamp_arm import read,pack,guard,within,clamp
from loaded_cycle import supported,desk_hold
from servo import SceneSpeeds
from motion import envelope

DESK=[2080,1744,2006,3171,2592]
FAR=2188
MODES={'bench_damp':125,'bench_firm':125,'bench_soft':125,'bench_c1':125,'bench_c2':125,'bench_c3':125,'bench_fast':125,'bench_acc':100,'bench_a2':100,'bench_a3':100,'bench_a4':100,'bench_a5':100,'bench_a6':100,'bench_p7':110,'bench_p8':110,'bench_p9':110,'bench_p1':110,'bench_p2':110,'bench_p3':110,'bench_p4':110,'bench_p5':110,'bench_p6':110,'bench_ref':125,'bench_match':61,'bench_pack':61,'bench_alt':82,'bench_slow':40,'bench_home':90}
def desk_pan(a):
    return (supported(a) and a.goal[1:]==DESK[1:] and DESK[0]<=a.goal[0]<=FAR
            and all(abs(q-p)<=s for q,p,s in zip(a.goal,a.pos,(19,18,54,18,10)))
            and all(v<m for v,m in zip(a.current_load,(168,170,465,170,100)))
            and max(a.temp)<39 and all(r[4]==0 for r in a.feedback))

class PanBench:
    short_reach=False
    completed=0
    def __init__(self,c,t,mode):
        a=c.a
        guard(mode in MODES and desk_pan(a) and min(a.volts)>=4.9
            and all(r[0]==k and r[4:]==[0,0] for k,r in zip(a.goal,a.feedback)) and
            ((mode!='bench_home' and (c.phase=='read' or c.phase=='pause' and c.reason=='复测稳定，等待新指令') and a.goal==DESK and desk_hold(a))
             or (mode=='bench_home' and c.phase=='pause' and c.reason=='复测稳定，等待新指令')),
            '底座对比起点未确认')
        self.c=c
        self.a=a
        self.mode=mode
        self.path=Path('pan-'+str(time.time_ns())+'-'+mode+'.jsonl')
        self.leg=0 if mode!='bench_home' else 1
        self.rate=64. if mode=='bench_fast' else 48.
        self.cap=MODES[mode]
        self.damper=PanDamping({'bench_firm':.054,'bench_soft':.021}.get(mode,.034))
        if mode in ('bench_c1','bench_c2','bench_c3'):
            self.damper=PanCompliance({'bench_c1':.38,'bench_c2':.62,'bench_c3':.22}[mode])
        self.original=None
        self.acc={'bench_acc':12,'bench_a2':12,'bench_a3':20,'bench_a4':20,'bench_a5':20,'bench_a6':12}.get(mode)
        if mode in ('bench_a2','bench_a3','bench_a4','bench_a5','bench_a6'):
            self.damper=PanDamping({'bench_a2':.019,'bench_a3':.025,'bench_a4':.014,'bench_a5':.037,'bench_a6':.009}[mode])
        phases={'bench_p7':(.98,.016),'bench_p8':(1.18,.02),'bench_p9':(.90,.031),'bench_p1':(.52,.04),'bench_p2':(.72,.04),'bench_p3':(.48,.019),
                'bench_p4':(.56,.066),'bench_p5':(.35,.027),'bench_p6':(.78,.019)}
        if mode in phases:
            self.acc=20
            self.damper=PanCompliance(*phases[mode])
        if mode=='bench_home' and getattr(a,'pan_acc',None) in (12,20):self.original=3
        if self.acc and hasattr(a,'fd'):
            data=read(a.fd,1,41,7)
            guard(data and data[0] in (3,self.acc) and data[1:3]==pack(DESK[0]) and data[3:5]==pack(0),'请先核对底座参数')
            self.original=3
            a.put(1,41,bytes([self.acc])+pack(DESK[0])+pack(0)+pack(self.cap))
            print('pan acc comparison',self.original,self.acc,flush=True)
        self.end=t+17.
        self.start=t
        self.reset(t)
        c.mode='read'
        c.phase='pan_bench'
        c.reason=mode
        c.queue=[]
    def reset(self,t):
        self.damper.reset()
        self.origin=self.a.goal[0]
        self.last=t
        self.clock=0.
        self.park=None
    def pause_clock(self,t):
        self.reset(t)
    def tick(self,t,d):
        c,a=self.c,self.a
        guard(t<self.end and desk_pan(a),'底座往返偏差或超时')
        dest=DESK[0] if self.leg else FAR
        dt=t-self.last
        if dt>.075:self.reset(t)
        self.last=t
        old=a.goal[0]
        pos=a.pos[0]
        ref=a.feedback[0][0]
        span=abs(dest-self.origin)
        if old!=dest:
            if abs(old-ref)<9 and abs(old-pos)<16:
                self.clock+=clamp(dt,0,.026)
                u=envelope(self.clock,span,self.rate)
                q=round(self.origin+(dest-self.origin)*u)
                if self.mode.startswith('bench_p') and self.mode!='bench_pack' or self.mode in ('bench_damp','bench_soft','bench_firm','bench_c1','bench_c2','bench_c3','bench_a2','bench_a3','bench_a4','bench_a5','bench_a6'):
                    ideal=self.origin+(dest-self.origin)*u
                    q=clamp(self.damper.step(a,t,ideal),min(self.origin,dest),max(self.origin,dest))
                    if dest>self.origin and ideal<dest-.5:q=min(q,dest-1)
                    if dest<self.origin and ideal>dest+.5:q=max(q,dest+1)
                if self.mode=='bench_pack':
                    if abs(q-old)<3 and q!=dest:q=old
                    q=clamp(q,old-3,old+3)
                guard(abs(q-old)<=3 and DESK[0]<=q<=FAR,'底座限定行程')
                if q!=old:
                    a.step([q,*DESK[1:]],3,SceneSpeeds({1:self.cap}))
        elif abs(pos-dest)<=7 and ref==dest and a.feedback[0][5]==0:
            if self.park is None:self.park=t
            if t-self.park>.40:
                if not self.leg:
                    self.leg=1
                    self.reset(t)
                else:
                    guard(desk_hold(a),'照明位核验')
                    if self.original is not None:
                        a.put(1,41,bytes([self.original])+pack(DESK[0])+pack(0)+pack(60))
                        print('pan acc restored',self.original,flush=True)
                    c.phase=c.mode='read'
                    c.reason='底座测试结束，照明位保持'
                    c.routine=None
        else:self.park=None
        with self.path.open('a') as out:
            print(json.dumps([round(t-self.start,5),self.leg,round(self.clock,4),old,ref,pos,a.goal[0],
                  a.feedback[0][1],a.current_load[0],a.volts,a.torque,a.pos[1:]]),file=out)
