import unittest,time
from simulate import Arm,image
from bridge4 import Session
from scenes import Controller
from lamp_arm import SupplySample
def owner():
    a=Arm()
    a.compact=False
    a.start=a.goal[:]
    a.five_only=True
    a.runtime_caps=dict.fromkeys(range(1,6),900)
    a.original={}
    a.steps=0
    a.coordinated=True
    a.check=a.update
    c=Controller(a,0,dict(dim_after=30,off_after=60))
    c.phase=c.mode='read'
    return c,dict(cmd='show4',stamp=0,session='sim',seq=1,style='delight',seconds=12,fold_first=False)
class Adapter(unittest.TestCase):
    def test_speed_trace_separates_feedback_from_new_command(self):
        from jog_test import pack
        c,k=owner()
        a=c.a
        a.expected={}
        def readback():
            a.update()
            a.expected.clear()
        step=a.step
        def issue(q,amount,caps):
            old=a.goal[:]
            step(q,amount,caps)
            a.expected={i:pack(x)+pack(0)+pack(caps[i]) for i,x in enumerate(q,1)
                        if x!=old[i-1]}
        a.check=readback
        a.step=issue
        t=0.
        run=Session(c,k,clock=lambda:t)
        previous=[]
        written=False
        for j in range(1,70):
            t=j/50
            old=a.goal[:]
            run.tick(lambda:k,dict)
            row=run.motion_io
            self.assertEqual(row['feedback_goals'],old)
            self.assertEqual(row['confirmed'],previous)
            self.assertLessEqual(row['read_begin'],row['read_end'])
            previous=row.get('issued',[])
            if previous:
                written=True
                self.assertLessEqual(row['read_end'],row['write_end'])
                self.assertEqual({(i,x) for i,x,speed in previous},
                                 {(i,x) for i,x in enumerate(a.goal,1) if x!=old[i-1]})
                self.assertTrue(all(speed>0 for i,x,speed in previous))
        self.assertTrue(written)
        def fail():
            raise RuntimeError('missing servo readback')
        a.check=fail
        with self.assertRaisesRegex(RuntimeError,'missing servo readback'):
            run.tick(lambda:k,dict)
        self.assertEqual(run.motion_io,{})
    def test_full(self):
        c,k=owner()
        tick=0.
        a=c.a
        s=Session(c,k,clock=lambda:tick)
        event=False
        for n in range(4500):
            tick+=.02
            s.tick(lambda:k,lambda:image(tick,a.pos[0],2240))
            if n%10==0:
                h=s.report(tick)
                self.assertEqual(h['torque_on'],[1]*5)
                if h['phase']=='gesture':
                    event=True
                    self.assertEqual(h['light'],'greet')
            if s.finished:break
        self.assertTrue(event and s.finished and c.greeted)
        self.assertEqual(s.report(tick)['phase'],'read')
        self.assertEqual(s.report(tick)['show_outcome'],'followed')
    def test_blink_only_after_raise(self):
        from trajectory4 import LOOK,diff
        for fold in (False,True):
            c,k=owner()
            k['fold_first']=fold
            t=0.
            s=Session(c,k,clock=lambda:t)
            self.assertEqual(s.report(t)['light'],'dim')
            for j in range(6000):
                t+=.02
                s.tick(lambda:k,dict)
                if c.phase=='waking':break
                self.assertNotEqual(s.report(t)['light'],'wake')
            self.assertEqual(c.phase,'waking')
            self.assertEqual(s.report(t)['light'],'wake')
            self.assertLessEqual(diff(c.a.pos,LOOK),22)
            self.assertEqual(c.wake_at,t)
            self.assertEqual(s.show.events[-2][1],'rise' if fold else 'to_look')
    def test_cancel(self):
        c,k=owner()
        s=Session(c,k,clock=lambda:0.)
        def interrupt():
            k['cmd']='stop'
            return {}
        with self.assertRaisesRegex(RuntimeError,'perception'):
            s.tick(lambda:k,interrupt)
        self.assertEqual(c.phase,'fault_hold')
        self.assertEqual(len(c.a.commands),0)
    def test_fault(self):
        c,k=owner()
        c.phase='fault_hold'
        with self.assertRaises(RuntimeError):Session(c,k,clock=lambda:0.)
    def test_dip(self):
        c,k=owner()
        tick=0.
        s=Session(c,k,clock=lambda:tick)
        def anomaly():
            c.a.last_anomaly=dict(at=time.time(),id=5,volts=4.6,samples=[(j,5.2,21,0,0) for j in (30,55,82)])
            raise SupplySample('test')
        c.a.check=anomaly
        s.tick(lambda:k,dict)
        self.assertEqual(s.report(tick)['phase'],'recheck')
        c.a.check=c.a.update
        for i in range(12):
            tick+=.02
            s.tick(lambda:k,dict)
        self.assertEqual(c.a.commands,[])
        self.assertEqual(s.report(tick)['phase'],'to_look')
    def test_repeated_low_roll_readback_holds_all_five_targets(self):
        c,k=owner()
        a=c.a
        a.fd=None
        run=Session(c,k,clock=lambda:.1)
        held=a.goal[:]
        raw=bytearray(31)
        raw[0],raw[22],raw[23]=1,44,24
        for offset in (2,16,27):
            raw[offset:offset+2]=held[4].to_bytes(2,'little')
        def repeated_low():
            a.active_wrist_review(5,raw,.02,lambda *_:bytes((44,24,0,0,0)))
        a.check=repeated_low
        with self.assertRaisesRegex(RuntimeError,'unsafe voltage readback|voltage repeated'):
            run.tick(lambda:k,dict)
        self.assertEqual(c.phase,'fault_hold')
        self.assertEqual(a.goal,held)
        self.assertEqual(a.commands,[])

    def test_wrong_request(self):
        c,k=owner()
        with self.assertRaises(RuntimeError):Session(c,k,clock=lambda:3.)
        c.a.five_only=False
        with self.assertRaises(RuntimeError):Session(c,k,clock=lambda:0.)
if __name__=='__main__':unittest.main()
