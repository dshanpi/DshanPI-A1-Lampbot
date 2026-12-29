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

    def test_tracking_review_keeps_two_spacings_and_all_three_replies(self):
        from unittest.mock import patch
        for confirming in (False,True):
            c,key=owner()
            a=c.a
            a.fd=None
            t=[.100]
            session=Session(c,key,clock=lambda:t[0])
            c.phase='notice'
            session.show.immediate_tracking_review=True
            session.show.confirm=confirming
            raw=bytearray(31)
            raw[0],raw[22],raw[23]=1,48,24
            for offset in (2,16,27):
                raw[offset:offset+2]=a.goal[4].to_bytes(2,'little')
            def delay(dt):
                t[0]+=dt
            with patch('bridge4.time.sleep',side_effect=delay):
                event=session.wrist_review(5,raw,.098,lambda *_:bytes((52,24,0,0,0)),lambda:None)
            self.assertEqual([r[0] for r in event['samples']],
                             [27,52,77] if confirming else [2,27,52])
            self.assertEqual(len(event['short_frames']),3)
            self.assertEqual(a.commands,[])

    def test_repeat_roll_uses_only_second_triggers_waits_for_held_bus_checks(self):
        from unittest.mock import patch
        c,k=owner()
        c.a.fd=None
        t=[.100]
        run=Session(c,k,clock=lambda:t[0])
        c.phase='notice'
        run.show.overlap_tracking_scans=True
        run.show.confirm=1
        run.show.review_axes={5}
        run.show.review_goals=c.a.goal[:]
        raw=bytearray(31)
        raw[0],raw[22],raw[23]=1,46,22
        for offset in (2,16,27):
            raw[offset:offset+2]=c.a.goal[4].to_bytes(2,'little')
        def capture(held,check,scans):
            t[0]+=.006
            scans.append(dict(sampled_at=t[0],ticks=held[:]))
            return scans[-1]
        with patch('bridge4.time.sleep',side_effect=lambda dt:t.__setitem__(0,t[0]+dt)), \
             patch.object(run,'scan_held_axes',side_effect=capture):
            event=run.wrist_review(5,raw,.098,lambda *_:bytes((52,22,0,0,0)),lambda:None)
        self.assertEqual([s[0] for s in event['samples']],[27,52,77])
        self.assertEqual(len(event['held_scans']),2)
        self.assertAlmostEqual(event['held_scans'][1]['sampled_at']-event['held_scans'][0]['sampled_at'],.025)
        self.assertFalse(c.a.commands)

    def test_deeper_pitch_review_retains_first_wait_and_interleaves_two_whole_bus_reads(self):
        from unittest.mock import patch
        c,k=owner()
        c.a.fd=None
        t=[.100]
        run=Session(c,k,clock=lambda:t[0])
        c.phase='notice'
        run.show.immediate_tracking_review=run.show.overlap_tracking_scans=True
        raw=bytearray(31)
        raw[0],raw[22],raw[23]=1,46,24
        def capture(held,check,scans):
            self.assertEqual(held,c.a.goal)
            scans.append(dict(sampled_at=t[0]))
            return scans[-1]
        with patch('bridge4.time.sleep',side_effect=lambda dt:t.__setitem__(0,t[0]+dt)), \
             patch.object(run,'scan_held_axes',side_effect=capture):
            event=run.wrist_review(4,raw,.098,lambda *_:bytes((52,24,0,0,0)),lambda:None)
        self.assertTrue(event['interleaved_pitch'])
        self.assertEqual(event['trigger_payload'][22],46)
        self.assertEqual([v[0] for v in event['samples']],[27,52,77])
        self.assertEqual(len(event['held_scans']),2)
        self.assertEqual(c.a.commands,[])

    def test_held_snapshot_keeps_live_driver_state_and_rejects_changed_goal_or_alarm(self):
        from unittest.mock import patch
        c,k=owner()
        a=c.a
        a.update()
        a.fd=None
        session=Session(c,k,clock=lambda:0.)
        data=dict(raw_goals=a.goal[:],locked=[1]*5,torque_on=[1]*5,
                  actual_caps=a.active_caps[:],feedback=[r[:] for r in a.feedback],
                  ticks=a.pos[:],temps=a.temp[:],volts=a.volts[:],load=a.current_load[:])
        a.expected={1:b'pending'}
        scans=[]
        with patch('bridge4.sample',return_value=data):
            self.assertIs(session.scan_held_axes(a.goal[:],lambda:None,scans),data)
            self.assertEqual(a.expected,{1:b'pending'})
            data['raw_goals'][0]+=1
            with self.assertRaisesRegex(RuntimeError,'changed joint'):
                session.scan_held_axes(a.goal[:],lambda:None,scans)
            data['raw_goals']=a.goal[:]
            data['feedback'][4][4]=1
            with self.assertRaisesRegex(RuntimeError,'joint alarm'):
                session.scan_held_axes(a.goal[:],lambda:None,scans)
        self.assertEqual(len(scans),3)
        self.assertEqual(a.feedback[4][4],0)
        self.assertEqual(a.commands,[])

    def test_wrong_request(self):
        c,k=owner()
        with self.assertRaises(RuntimeError):Session(c,k,clock=lambda:3.)
        c.a.five_only=False
        with self.assertRaises(RuntimeError):Session(c,k,clock=lambda:0.)
if __name__=='__main__':unittest.main()
