import json,math,unittest
from pathlib import Path
from types import SimpleNamespace as S
from trajectory4 import *
from simulate import start,simulate,Arm,image
from scene4 import Show
from recovery import Recovery
from servo import position_packet

class TestShow(unittest.TestCase):
    def test_scan_continues_through_visual_lock(self):
        for direction in (-1,1):
            for damping in (False,True):
                with self.subTest(direction=direction,damping=damping):
                    a,c,r=start(seconds=12)
                    a.pan_acc=20 if damping else 0
                    received={}
                    first_follow=None
                    for j in range(1800):
                        t=j*.02
                        a.update()
                        if c.phase=='scan':
                            speed=r.path.evaluate(r.elapsed)[1][0]*r.scale
                            if direction*speed>62 and j%3==0:
                                received=image(t,a.pos[0],a.pos[0]+direction*50)
                        previous=a.goal[:]
                        count=len(a.commands)
                        r.tick(t,received)
                        if c.phase!='notice':continue
                        if first_follow is None:first_follow=j
                        self.assertEqual(a.goal[1:],previous[1:])
                        self.assertEqual(len(a.commands),count+1)
                        self.assertIn(direction*(a.goal[0]-previous[0]),(1,2))
                        if j==first_follow+1:break
                    else:self.fail('did not reach both acquisition cycles')

    def test_full(self):
        r=simulate(fold=True)
        self.assertEqual([e[1] for e in r['events']],['fold','rise','waking','look','scan','notice','gesture','front','to_read','read'])
        self.assertLessEqual(max(r['max_delta']),2)
        self.assertGreater(r['pan_steps'],500)
        self.assertLess(r['mean_error_px'],16)
        self.assertEqual(r['show_outcome'],'followed')
    def test_styles(self):
        for key in PROFILES:
            with self.subTest(style=key):
                r=simulate(style=key,seconds=12)
                self.assertEqual(r['final'],DESK)
    def test_absent(self):
        r=simulate(folded=True,person=False)
        self.assertEqual([name for _,name in r['events']],
                         ['rise','waking','look','scan','to_read','read'])
        self.assertEqual(r['final'],DESK)
        self.assertEqual(r['show_outcome'],'no_person')
        self.assertEqual(r['pan_steps'],0)
    def test_lost(self):
        a,c,r=start(seconds=60)
        locked=last_observed=return_started=None
        parked=None
        resumed_positions=[]
        for j in range(1,9000):
            t=j*.02
            a.update()
            # Keep the camera alive during loss to distinguish missing people
            # from a lost camera. One short occlusion is followed by reacquisition.
            d={'valid':False,'stamp':t-.04}
            if c.phase=='scan' or (c.phase=='notice' and (t-locked<1 or 6<t-locked<8)):
                d=image(t,a.pos[0],2100 if locked is not None and t-locked>6 else 2225)
                last_observed=d['stamp']
            elif locked is not None and 3.<t-locked<3.31 and j%4==0:
                d=image(t,a.pos[0],2100)
            r.tick(t,d)
            if locked is not None and 1.6<t-locked<6:
                if parked is None:parked=a.goal[0]
                self.assertTrue(r.waiting_person)
                self.assertEqual(a.goal[0],parked)
            if locked is not None and 6.5<t-locked<8:
                resumed_positions.append(a.goal[0])
            if c.phase=='notice' and locked is None:locked=t
            if c.phase in ('front','to_read') and return_started is None:return_started=t
            if r.finished:break
        self.assertTrue(r.finished and c.detected and not c.greeted)
        self.assertEqual(c.show_outcome,'lost_person')
        self.assertGreater(last_observed-locked,7.8)
        self.assertEqual(r.pan_resumes,1)
        self.assertGreater(max(resumed_positions)-min(resumed_positions),10)
        self.assertAlmostEqual(return_started-locked,60.,delta=.04)
        self.assertEqual(a.goal,READ)
        self.assertLessEqual(diff(a.pos,DESK),22)
        self.assertEqual(a.torque,[1]*5)
    def test_solo_dip(self):
        self.assertEqual(simulate(seconds=12,dip=True)['final'],DESK)
    def test_boundaries(self):
        for left in (894,2953):
            for key in PROFILES:
                p=[left,*HIGH[1:]]
                x=Curve(p,expression(p,key),.64)
                for k in range(0,int(x.duration*50)+2):self.assertTrue(within(x.sample(k/50)))
                self.assertEqual(x.sample(x.duration),p)
    def test_continuous(self):
        for startpose,points in [(READ,fold()),(FOLD,rise()),(HIGH,[(READ,74)])]:
            f=Curve(startpose,points)
            self.assertEqual(f.sample(0),startpose)
            self.assertEqual(f.sample(f.duration),f.finish)
            self.assertEqual(f.evaluate(0)[1],[0]*5)
            for k in f.knots:
                for t in (k,k+f.width):
                    pl,vl=f.evaluate(t-1e-6)
                    pr,vr=f.evaluate(t+1e-6)
                    self.assertLess(diff(pl,pr),.0002)
                    self.assertLess(diff(vl,vr),.0001)
            for i in range(round(f.duration*50)+2):
                p,v=f.evaluate(i/50)
                self.assertTrue(all(abs(x)<=lim+1e-7 for x,lim in zip(v,LIMITS)))
    def test_repeated(self):
        a,c,r=start()
        samples=[(k,5.2,24,0,0) for k in [31,56,81]]
        r.recheck(.02,4,4.6,samples)
        with self.assertRaises(RuntimeError):r.recheck(.04,4,4.6,samples)
        r.tick(.06,{})
        self.assertFalse(a.commands)
        self.assertEqual(c.phase,'fault_hold')
    def test_dangerous_dip(self):
        a,c,r=start()
        with self.assertRaises(RuntimeError):
            r.recheck(.02,5,4.0,[(k,5.2,24,0,0) for k in [31,56,81]])
        self.assertFalse(a.commands)
    def test_fault_latch(self):
        for k in ['temp','active_caps','volts','torque','current_load','feedback','pos']:
            a,c,r=start()
            getattr(a,k)[2]=dict(temp=46,active_caps=1000,volts=4.6,torque=0,current_load=490,feedback=[2006,0,0,0,1,0],pos=3153)[k]
            with self.assertRaises(RuntimeError):r.tick(.02,{})
            self.assertEqual(c.phase,'fault_hold')
            self.assertFalse(a.commands)
    def test_freeze(self):
        a,c,r=start(folded=True)
        for j in range(1,5000):
            a.update()
            if a.goal[2]<=2783:
                a.pos[2]=2826
                a.current_load[2]=(2826-a.goal[2])*8
            try:r.tick(j*.02,{})
            except RuntimeError:break
        self.assertTrue(r.blocked)
        self.assertLessEqual(2826-a.goal[2],55)
        self.assertEqual(a.torque,[1]*5)
    def test_actual_hold(self):
        path=Path('records/hold.jsonl')
        if not path.exists():self.skipTest('no actual log')
        rows=[json.loads(x) for x in path.read_text().splitlines() if x.endswith('}')]
        self.assertGreater(len(rows),100)
        for h in rows[::25]:
            a=Arm()
            a.pos,a.goal,a.temp,a.volts,a.current_load=h['ticks'],h['goals'],h['temps'],h['volts'],h['load']
            c=S(a=a,phase=h['phase'],queue=[],reason='unstable at rest')
            with self.assertRaises(RuntimeError):Show(c,0)
            c.phase,c.reason='read',''
            with self.assertRaises(RuntimeError):Show(c,0)
            self.assertFalse(a.commands)
    def test_replay(self):
        path=Path('records/recheck.json')
        if not path.exists():self.skipTest('no trace')
        a,b=json.loads(path.read_text())
        r=Recovery()
        r.pause(True,a['goals'],a['ticks'])
        with self.assertRaisesRegex(RuntimeError,'stationary'):
            r.ceiling(b['mono'],b['goals'],b['ticks'],b['load'])
    def test_late_frame(self):
        a,c,r=start()
        with self.assertRaisesRegex(RuntimeError,'clock'):r.tick(.3,{})
        self.assertFalse(a.commands)
    def test_no_six(self):
        with self.assertRaises(ValueError):position_packet({6:2100})
if __name__=='__main__':unittest.main()
