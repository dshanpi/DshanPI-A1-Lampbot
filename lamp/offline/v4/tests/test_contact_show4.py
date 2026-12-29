import unittest
from unittest.mock import patch
from types import SimpleNamespace

from contact_show4 import FromLook, at_desk, daily_start, held_scan_return, pan_acceleration, pan_speed_word, sample_crawl_position
from contact_rise4 import rolling_packet
from simulate import Arm, image
from trajectory4 import Curve, DESK, HIGH, LOOK, READ


class ContactSceneTest(unittest.TestCase):
    def test_projection_bounds_turn_correction_and_leaves_small_sweeps_unchanged(self):
        a=Arm()
        a.goal=HIGH[:]
        a.update()
        show=FromLook(SimpleNamespace(a=a,phase='read',queue=[],reason=''),0.,'greet',60)
        show.face_solution={'pitch_ticks':2668}
        show.filtered_pitch=2668.
        show.subject_pitch_rate=10.
        show.pitch_rate_peak=30.
        show.subject_pitch_accel=-100.
        self.assertAlmostEqual(show.projected_pitch(.06),2670.)
        show.cue_path=None
        self.assertAlmostEqual(show.projected_pitch(.06),2665.)
        self.assertAlmostEqual(show.projected_pitch(.21),2670.2)
        show.subject_pitch_accel=100.
        self.assertAlmostEqual(show.projected_pitch(.06),2675.)
        show.pitch_rate_peak=9.
        self.assertAlmostEqual(show.projected_pitch(.06),2670.)
        show.pitch_rate_peak=30.
        show.face_solution=None
        self.assertAlmostEqual(show.projected_pitch(.06),2670.)

    def test_stop_scan_retains_each_raw_reply_without_reusing_missing_axes(self):
        from contact_show4 import stop_scan
        self.assertIsNone(stop_scan(None))
        replies={i:bytearray(31) for i in range(1,6)}
        replies[4][22:24]=bytes((52,40))
        full=stop_scan((1.,replies))
        self.assertTrue(full['complete'])
        self.assertEqual((full['replies'][3]['volts'],full['replies'][3]['temp']),(5.2,40))
        del replies[5]
        replies[4][23]=23
        partial=stop_scan((2.,replies))
        self.assertFalse(partial['complete'])
        self.assertEqual(len(partial['replies']),4)
        self.assertEqual(full['replies'][3]['raw'][23],40)

    def test_return_relief_requires_current_trace_and_matching_readback(self):
        import json
        from tempfile import TemporaryDirectory
        from pathlib import Path
        from contact_show4 import recent_return_relief
        before=[2121,1666,2119,3015,2592]
        q=[2121,1666,2142,3015,2592]
        p=[2123,1670,2163,3015,2598]
        h=dict(raw_goals=q,ticks=p)
        with TemporaryDirectory() as tmp, patch('lamp_arm.BASE',Path(tmp)):
            folder=Path(tmp)/'offline/v4/records'
            folder.mkdir(parents=True)
            rows=[('relief_review',dict(raw_goals=before,ticks=[2122,1669,2175,3012,2598])),
                  ('relieved_hold',h),('final_readback',h),('stopped',{})]
            log=folder/'desk-contact-1.jsonl'
            log.write_text(''.join(json.dumps(dict(stage=k,data=v))+'\n' for k,v in rows))
            self.assertTrue(recent_return_relief(h))
            self.assertFalse(recent_return_relief(dict(h,raw_goals=before)))
            (folder/'desk-contact-2.jsonl').write_text('{"stage":"final_readback"}\n')
            self.assertFalse(recent_return_relief(h))

    def test_late_elbow_may_settle_only_toward_the_existing_relief_goal(self):
        from contact_show4 import settled_elbow
        q=[2105,1696,2097,3075,2592]
        h=dict(raw_goals=q,ticks=[2104,1703,2111,3077,2593],load=[0,64,120,24,0],
               locked=[1]*5,torque_on=[1]*5,volts=[5.2]*5,feedback=[[g,0,0,0,0,0] for g in q])
        held=dict(h,ticks=[2106,1700,2130,3078,2594],load=[0,40,404,32,24])
        review=dict(held,raw_goals=[2105,1696,2078,3075,2592])
        args=(review,held,held,'elbow failed to break away')
        self.assertTrue(settled_elbow(h,*args))
        for change in (dict(raw_goals=review['raw_goals']),dict(volts=[4.8]*5),dict(locked=[0]*5),
                       dict(ticks=[2104,1703,2095,3077,2593]),dict(ticks=[2104,1703,2111,3087,2593]),
                       dict(load=[0,64,272,24,0]),dict(feedback=h['feedback'][:-1])):
            self.assertFalse(settled_elbow(dict(h,**change),*args))
        self.assertFalse(settled_elbow(h,review,held,held,'current or drive limit'))

    def test_resumed_pickup_caps_the_next_packet_and_still_stops_on_stall(self):
        from contact_rise4 import coordinated
        q=[2122,1664,2102,3012,2592]
        pos=[2121,1667,2153,3007,2594]
        curve=Curve(q,[(READ,32)])
        h=dict(ticks=pos,raw_goals=q,torque_on=[1]*5,actual_caps=[1000]*5,
               feedback=[[g,0,0,0,0,0] for g in q],load=[0]*5)
        def capture(stage):
            return h
        def write(fd,changes,speeds):
            self.assertEqual(changes,{3:2101})
            h['raw_goals']=[2122,1664,2101,3012,2592]
        with patch('contact_rise4.time.monotonic',side_effect=[i*.01 for i in range(128)]), \
             patch('contact_rise4.time.sleep'), \
             patch('contact_rise4.rolling_packet',return_value=({3:2099},{3:32})), \
             patch('contact_rise4.sync_positions',side_effect=write) as send:
            with self.assertRaisesRegex(RuntimeError,'elbow failed to break away'):
                coordinated(None,h,capture,lambda:None,None,curve,full=True,pickup=True,
                            pickup_gap=52,rolling=True)
            self.assertEqual(send.call_count,1)

    def test_late_elbow_sample_only_accepts_nearby_downhill_feedback(self):
        from contact_rise4 import latest_descending_elbow
        for raw,expected in ((None,2920),(2916,2916),(2915,2920),(2921,2920)):
            data=raw if raw is None else raw.to_bytes(2,'little')
            with patch('contact_rise4.read',return_value=data) as reader:
                self.assertEqual(latest_descending_elbow(None,2920),expected)
                reader.assert_called_once_with(None,3,56,2)

    def test_return_clock_does_not_collapse_above_37_counts(self):
        from contact_rise4 import return_scale
        for elbow in (35,47,52):
            scales=[return_scale([0,8,elbow,w,0]) for w in range(34,42)]
            self.assertEqual(scales[0],1.)
            self.assertAlmostEqual(scales[-1],.6)
            self.assertTrue(all(0<=a-b<.07 for a,b in zip(scales,scales[1:])))
            self.assertAlmostEqual(scales[4],.80)
        for shoulder,elbow,wrist in ((38,52,38),(12,52,42),(12,53,38)):
            self.assertEqual(return_scale([0,shoulder,elbow,wrist,0]),.30)

    def test_return_burst_after_elbow_2130_plateau(self):
        from contact_rise4 import return_elbow_goal
        # Original successive targets were 2076, 2073 after the 507 ms hold.
        self.assertEqual(return_elbow_goal(2078,2075,2130,0,424,75),2078)
        self.assertEqual(return_elbow_goal(2078,2075,2128,0,400,55),2077)
        self.assertEqual(return_elbow_goal(2077,2074,2125,1,384,45),2076)
        self.assertEqual(return_elbow_goal(2076,2073,2121,1,356,49),2074)
        self.assertEqual(return_elbow_goal(2074,2071,2118,2,344,40),2073)
        for drive,current in ((405,32),(324,65)):
            self.assertEqual(return_elbow_goal(2074,2071,2118,0,drive,current),2073)

    def test_return_goals_only_reduce_the_requested_travel(self):
        from contact_rise4 import return_elbow_goal
        for gap in range(61):
            for delta in range(4):
                for last in range(3):
                    q=return_elbow_goal(2100,2100-delta,2100+gap,last,320,44)
                    self.assertLessEqual(q,2100)
                    self.assertGreaterEqual(q,2100-delta)
                    self.assertLessEqual(2100+gap-q,max(gap,52))
                    self.assertLessEqual(2100-q,1 if last==2 or gap>=47 else 2)

    def test_loaded_return_speed_profile_reaches_desk_for_either_elbow_offset(self):
        from contact_show4 import look_return_curve,on_supported_return,return_support
        from contact_rise4 import DeskReturnSpeeds
        from servo import SceneSpeeds,position_packet
        for fraction in (.64,.66):
            path=look_return_curve(HIGH,return_support(HIGH,fraction,shoulder_lead=True))
            self.assertTrue(all(on_supported_return(q) for q in path.points))
            self.assertEqual(path.sample(path.duration),READ)
            speeds=[path.evaluate(i*.02)[1][3] for i in range(int(path.duration/.02))]
            self.assertGreater(max(speeds),112)
            self.assertLessEqual(max(speeds),DeskReturnSpeeds.ceilings[4])
        with self.assertRaises(ValueError):
            position_packet({4:3000},SceneSpeeds({4:144}))

    def test_return_recognizes_held_first_leg(self):
        from contact_show4 import on_supported_return,relieved_return,return_pickup,return_support
        for lead in (False,True):
            self.assertTrue(on_supported_return(return_pickup(HIGH,shoulder_lead=lead)))
            self.assertTrue(on_supported_return(return_support(HIGH,.68,shoulder_lead=lead)))
        self.assertTrue(on_supported_return(return_support(HIGH,.71)))
        held=[2176,1563,2145,2809,2592]
        self.assertTrue(on_supported_return(held))
        held[2]-=35
        self.assertFalse(on_supported_return(held))
        q=[2143,1624,2151,2932,2592]
        p=[2144,1630,2184,2928,2598]
        self.assertTrue(relieved_return(dict(raw_goals=q,ticks=p)))
        p[2]-=8
        self.assertFalse(relieved_return(dict(raw_goals=q,ticks=p)))

    def test_immediate_voltage_review_preserves_three_spaced_raw_samples(self):
        from powerwatch4 import independent
        packets=[bytes([v,29,0,0,1]) for v in (47,52,51)]
        with patch('powerwatch4.read_exact',side_effect=packets) as read, patch('powerwatch4.time.sleep') as sleep:
            self.assertEqual(independent(None,5,immediate=True),[[4.7,29,0,1],[5.2,29,0,1],[5.1,29,0,1]])
            self.assertEqual([c.args for c in sleep.call_args_list],[(.025,),(.025,)])
            self.assertEqual([c.args for c in read.call_args_list],[(None,5,62,5)]*3)

    def test_return_retries_only_from_unchanged_look(self):
        from contact_show4 import return_from_look
        held=dict(ticks=LOOK[:],raw_goals=HIGH[:],torque_on=[1]*5,
                  locked=[1]*5,actual_caps=[1000]*5,feedback=[[v,0,0,0,0,0] for v in LOOK])
        for changed in (False,True):
            fresh=dict(held,raw_goals=HIGH[:])
            if changed:
                fresh['raw_goals'][3]+=1
            with patch('contact_show4.return_with_support',side_effect=[RuntimeError('control feedback gap'),None]) as run:
                if changed:
                    with self.assertRaises(RuntimeError):
                        return_from_look(None,held,lambda stage:fresh,None,None)
                    self.assertEqual(run.call_count,1)
                else:
                    return_from_look(None,held,lambda stage:fresh,None,None)
                    self.assertEqual(run.call_count,2)

    def test_fold_wake_keeps_bearings_and_requires_powered_fold(self):
        from contact_show4 import WAKE_CLEAR, at_fold, fold_entry
        from trajectory4 import FOLD, FOLDED
        h=dict(ticks=FOLDED[:],raw_goals=FOLD[:],torque_on=[1]*5,
               locked=[1]*5,actual_caps=[1000]*5,
               feedback=[[v,0,0,0,0,0] for v in FOLDED])
        fold_entry(h)
        for start,end in ((FOLD,WAKE_CLEAR),(WAKE_CLEAR,FOLD)):
            curve=Curve(start,[(end,52)])
            samples=[curve.sample(i*.02) for i in range(int(curve.duration/.02)+2)]
            self.assertEqual(samples[-1],end)
            self.assertTrue(all(q[0]==FOLD[0] and q[4]==FOLD[4] for q in samples))
            for axis in (1,2,3):
                self.assertTrue(all((b[axis]-a[axis])*(end[axis]-start[axis])>=0
                                    for a,b in zip(samples,samples[1:])))
        h['torque_on'][2]=0
        with self.assertRaises(RuntimeError):
            at_fold(h)
        h['torque_on'][2]=1
        h['ticks'][2]-=100
        with self.assertRaises(RuntimeError):
            fold_entry(h)

    def test_fold_rise_tracks_elbow_past_final_goal_then_unwinds(self):
        from contact_show4 import folded_look_curve
        path=folded_look_curve()
        previous=path.start[:]
        minimum=previous[2]
        for tick in range(int(path.duration/.02)+15):
            changes,_=rolling_packet(path,tick*.02,1.,previous,[[n] for n in previous])
            for axis,value in changes.items():
                self.assertLessEqual(abs(previous[axis-1]-value),3)
                previous[axis-1]=value
            minimum=min(minimum,previous[2])
        self.assertLessEqual(minimum,HIGH[2]-20)
        self.assertEqual(previous,HIGH)

    def test_fold_cruise_has_continuous_joint_support(self):
        from contact_show4 import folded_look_curve
        from servo import FoldRiseSpeeds, SceneSpeeds, position_packet
        curve=folded_look_curve()
        samples=[curve.evaluate(i*.02) for i in range(int(curve.duration/.02))]
        cruise=[velocity for pose,velocity in samples if 2820<=pose[2]<=2890]
        self.assertTrue(cruise)
        self.assertTrue(all(v[1]>0 and v[2]<-80 and v[3]>0 for v in cruise))
        position_packet({2:1080,3:2850,4:3160},FoldRiseSpeeds({2:102,3:170,4:120}))
        for speeds in ({3:108}, SceneSpeeds({3:108}), FoldRiseSpeeds({3:171})):
            with self.assertRaises(ValueError):
                position_packet({3:2850},speeds)

    def test_lagging_elbow_continues_at_turnaround(self):
        pose=HIGH[:]
        pose[2]=2136
        curve=SimpleNamespace(duration=8.,finish=HIGH,evaluate=lambda t:(pose,[0,0,14,0,0]))
        previous=HIGH[:]
        previous[2]=2183
        feedback=[[n] for n in previous]
        changes,_=rolling_packet(curve,7.,1.,previous,feedback,fold_rise=True)
        self.assertEqual(changes,{3:2181})

    def test_fold_local_blends_preserve_motion_at_each_splice(self):
        from contact_show4 import folded_look_curve
        from trajectory4 import AMAX,JMAX
        path=folded_look_curve()
        self.assertLess(min(path.widths),max(path.widths))
        dt=.004
        prev_p=path.start
        prev_v=prev_a=[0.]*5
        for tick in range(1,int(path.duration/dt)+3):
            p,v=path.evaluate(tick*dt)
            a=[(y-x)/dt for x,y in zip(prev_v,v)]
            for i in range(5):
                self.assertLessEqual(abs(a[i]),AMAX[i]+1e-4)
                self.assertLessEqual(abs(a[i]-prev_a[i])/dt,JMAX[i]+1e-4)
                self.assertAlmostEqual((p[i]-prev_p[i])/dt,(prev_v[i]+v[i])/2,delta=.002)
            prev_p,prev_v,prev_a=p,v,a
        self.assertEqual(p,HIGH)
        self.assertEqual(v,[0.]*5)

    def test_late_encoder_sample_only_refreshes_reverse_pan(self):
        arm=SimpleNamespace(pos=[2100])
        with patch('contact_show4.read',return_value=(2099).to_bytes(2,'little')) as reader:
            sample_crawl_position(None,arm,12)
            reader.assert_not_called()
            sample_crawl_position(None,arm,-12)
            reader.assert_called_once_with(None,1,56,2)
            self.assertEqual(arm.crawl_position,2099)
            reader.return_value=(2120).to_bytes(2,'little')
            sample_crawl_position(None,arm,-12)
            self.assertIsNone(arm.crawl_position)
            self.assertEqual(arm.pos,[2100])

    def test_positive_crawl_blends_into_cruise(self):
        words=[pan_speed_word(v,2100,2100,2101) for v in range(1,41)]
        self.assertEqual(words,sorted(words))
        self.assertEqual(words[9],10)
        self.assertEqual(words[-1],110)
        self.assertLess(max(b-a for a,b in zip(words,words[1:])),14)

    def test_pan_setting_restores_only_measured_acceleration_even_on_abort(self):
        for original in (2,3,20):
            memory=[original]
            def read_byte(fd,axis,reg,size):
                self.assertEqual((axis,reg,size),(1,41,1))
                return bytes(memory)
            def write_byte(fd,axis,op,data):
                self.assertEqual((axis,op,data[0],len(data)),(1,3,41,2))
                memory[0]=data[1]
            with patch('contact_show4.read',read_byte),patch('contact_show4.request',write_byte):
                with self.assertRaisesRegex(RuntimeError,'cancel'):
                    with pan_acceleration(None,lambda:None,lambda *_:None):
                        self.assertEqual(memory,[20])
                        raise RuntimeError('cancel')
            self.assertEqual(memory,[original])

    def test_base_start_force_stays_locked_and_restores_on_error(self):
        from contact_show4 import pan_start_force
        for model,initial,lock,writable in ((777,16,1,True),(777,16,1,False),
                                            (777,25,1,True),(777,16,0,True),(1,16,1,True)):
            memory={3:model,24:initial,55:lock}
            writes=[]
            def read_reg(fd,axis,reg,size):
                self.assertEqual(axis,1)
                return memory[reg].to_bytes(size,'little')
            def write_reg(fd,axis,op,data):
                self.assertEqual((axis,op,data[0],len(data)),(1,3,24,2))
                writes.append(data[1])
                if writable:
                    memory[24]=writes[-1]
            eligible=(model,initial,lock)==(777,16,1)
            with patch('contact_show4.read',read_reg),patch('contact_show4.request',write_reg):
                with self.assertRaisesRegex(RuntimeError,'interrupt'):
                    with pan_start_force(None,lambda *_:None):
                        self.assertEqual(memory[24],44 if eligible and writable else initial)
                        raise RuntimeError('interrupt')
            self.assertEqual(memory[24],initial)
            self.assertEqual(writes,[44,initial] if eligible else [])

    def test_base_start_force_retries_restore_after_a_serial_read_error(self):
        from contact_show4 import pan_start_force
        memory={3:777,24:16,55:1}
        writes=[]
        def read_reg(fd,axis,reg,size):
            if reg==24 and len(writes)==2:
                raise OSError('interrupted readback')
            return memory[reg].to_bytes(size,'little')
        def write_reg(fd,axis,op,data):
            writes.append(data[1])
            memory[data[0]]=writes[-1]
        with patch('contact_show4.read',read_reg),patch('contact_show4.request',write_reg):
            with pan_start_force(None,lambda *_:None):
                self.assertEqual(memory[24],44)
        self.assertEqual(writes[-2:],[16,16])
        self.assertEqual(memory[24],16)

    def test_tracking_gains_restore_both_axes_on_interruption(self):
        from contact_show4 import tracking_gains
        settings={1:[32,32,0],4:[32,32,0]}
        def read_reg(fd,axis,reg,size):
            return {3:bytes((9,3)),21:bytes(settings[axis]),55:bytes((1,))}[reg]
        def write_reg(fd,axis,op,data):
            self.assertEqual((op,data[0]),(3,21))
            settings[axis][:len(data)-1]=data[1:]
        with patch('contact_show4.read',read_reg),patch('contact_show4.request',write_reg):
            with self.assertRaisesRegex(RuntimeError,'cancel'):
                with tracking_gains(None,lambda *_:None,lambda:None):
                    self.assertEqual(settings,{1:[28,42,0],4:[62,50,2]})
                    raise RuntimeError('cancel')
            self.assertEqual(settings,{1:[32,32,0],4:[32,32,0]})
            with tracking_gains(None,lambda *_:None,lambda:bytes((56,47,2))):
                self.assertEqual(settings[4],[56,47,2])
            self.assertEqual(settings[4],[32,32,0])
            def interrupt_settle():
                self.assertEqual(settings[4],[48,42,0])
                raise RuntimeError('mid-gain load')
            with self.assertRaisesRegex(RuntimeError,'mid-gain load'):
                with tracking_gains(None,lambda *_:None,interrupt_settle):
                    self.fail('unexpected final gain')
            self.assertEqual(settings,{1:[32,32,0],4:[32,32,0]})
            settings[4][1]=41
            with tracking_gains(None,lambda *_:None,lambda:None):
                self.assertEqual(settings[4],[32,41,0])

    def test_loaded_rise_restores_elbow_interpolation_on_abort(self):
        from contact_show4 import motion_acceleration
        memory={3:2}
        def read_byte(fd,axis,reg,size):
            self.assertEqual((axis,reg,size),(3,41,1))
            return bytes([memory[axis]])
        def write_byte(fd,axis,op,data):
            self.assertEqual((axis,op,data[0]),(3,3,41))
            memory[axis]=data[1]
        with patch('contact_show4.read',read_byte),patch('contact_show4.request',write_byte):
            with self.assertRaisesRegex(RuntimeError,'abort'):
                with motion_acceleration(None,lambda:None,lambda *_:None,3,12,'elbow_acceleration'):
                    self.assertEqual(memory[3],12)
                    raise RuntimeError('abort')
        self.assertEqual(memory,{3:2})

    def test_recenter_requires_stationary_verified_scan_pose(self):
        q=[HIGH[0]+150,*HIGH[1:]]
        h=dict(torque_on=[1]*5,locked=[1]*5,actual_caps=[1000]*5,
               raw_goals=q,ticks=[q[0]-1,*LOOK[1:]],
               feedback=[[v,0,0,0,0,0] for v in q])
        self.assertTrue(held_scan_return(h))
        angled=dict(h,raw_goals=q[:],ticks=h['ticks'][:])
        angled['raw_goals'][3]-=21
        angled['ticks'][3]=HIGH[3]+3
        self.assertTrue(held_scan_return(angled))
        angled['ticks'][3]=HIGH[3]-18
        self.assertFalse(held_scan_return(angled))
        h['feedback'][0][5]=1
        self.assertFalse(held_scan_return(h))
        h['feedback'][0][5]=0
        h['ticks'][2]+=35
        self.assertFalse(held_scan_return(h))

    def test_stopped_face_tracking_retracts_only_wrist_bias_before_return(self):
        from contact_show4 import recenter_held_scan
        goal=[2280,*HIGH[1:3],2712,HIGH[4]]
        writes=[]
        def capture(stage):
            return dict(raw_goals=goal[:],ticks=[2280,1500,2172,2736,2586],
                        actual_caps=[1000]*5,torque_on=[1]*5,locked=[1]*5,volts=[5.2]*5,
                        load=[0,128,104,200,56],feedback=[[g,0,0,0,0,0] for g in goal])
        def send(fd,changes,caps):
            self.assertEqual(changes,{4:goal[3]+1})
            goal[3]=changes[4]
            writes.append(goal[3])
        h=capture('start')
        self.assertFalse(held_scan_return(h))
        self.assertTrue(held_scan_return(h,allow_relief=True))
        with patch('contact_show4.time.sleep'),patch('contact_show4.sync_positions',send),patch('contact_rise4.coordinated') as move:
            recenter_held_scan(None,h,capture,lambda:None,None)
        self.assertEqual(writes,list(range(2713,2719)))
        move.assert_called_once()
        self.assertTrue(held_scan_return(move.call_args.args[1]))

    def test_confirmed_hold_pauses_only_the_small_error_wrist_clock(self):
        a=Arm()
        a.goal=HIGH[:]
        a.update()
        c=SimpleNamespace(a=a,phase='read',queue=[],reason='',valid_samples=0,pan_steps=0,greeted=False)
        show=FromLook(c,0.,'greet',60)
        c.phase='notice'
        for error,clock in ((12,.60),(21,.40)):
            a.pos[3]=a.goal[3]+error
            show.last=.98
            show.confirm=1
            show.review_started=.80
            show.review_goals=a.goal[:]
            show.axis_time=[.40]*5
            with patch.object(show,'safety'):
                show.run(1.,{})
            self.assertAlmostEqual(show.axis_time[3],clock)
            self.assertEqual(show.axis_time[:3],[.40]*3)

    def test_rolling_lift_arrives_without_rewriting_stationary_roll(self):
        for start,finish in ((READ,HIGH),(HIGH,READ)):
            path=Curve(start,[(finish,50)])
            previous=start[:]
            for tick in range(int(path.duration/.02)+15):
                feedback=[[q] for q in previous]
                offset=4. if tick%8==0 else -4.
                changes,speeds=rolling_packet(path,tick*.02,1.,previous,feedback,offset)
                self.assertEqual(changes.keys(),speeds.keys())
                self.assertNotIn(5,changes)
                for axis,target in changes.items():
                    old=previous[axis-1]
                    self.assertLessEqual(abs(target-old),3)
                    self.assertGreater((target-old)*(finish[axis-1]-old),0)
                    self.assertLessEqual(speeds[axis],74)
                    previous[axis-1]=target
            self.assertEqual(previous,finish)

    def test_short_occlusions_hold_the_pan_without_restarting_the_greeting(self):
        arm=Arm()
        arm.goal=HIGH[:]
        arm.update()
        c=SimpleNamespace(a=arm,phase='read',queue=[],reason='',valid_samples=0,
                          pan_steps=0,greeted=False)
        show=FromLook(c,0.,'greet',12)
        first=None
        held=[]
        for i in range(2600):
            t=i*.02
            arm.update()
            elapsed=0. if first is None else t-first
            occluded=any(a<=elapsed<b for a,b in ((2.,2.66),(5.,5.78),(8.,8.56)))
            frame=dict(valid=False,stamp=t) if occluded else image(t,arm.pos[0],HIGH[0]+25)
            show.tick(t,frame)
            if c.phase=='notice' and first is None:
                first=t
            if 5.5<elapsed<5.76:
                held.append(arm.goal[0])
            if show.finished:
                break
        self.assertTrue(show.finished)
        self.assertTrue(held)
        self.assertAlmostEqual(min(held),max(held),places=8)
        self.assertEqual(round(min(held)),round(max(held)))
        self.assertEqual(show.pan_resumes,0)
        self.assertFalse(show.welcomed_back)
        self.assertNotIn('wonder',show.played)

    def test_extended_absence_eases_inward_and_only_welcomes_once(self):
        arm=Arm()
        arm.goal=HIGH[:]
        arm.pan_acc=20
        arm.update()
        c=SimpleNamespace(a=arm,phase='read',queue=[],reason='',valid_samples=0,
                          pan_steps=0,greeted=False)
        show=FromLook(c,0.,'greet',60)
        c.phase='notice'
        arm.goal[0]-=400
        arm.update()
        show.timeout=60.
        show.last_seen=0.
        self.assertEqual(show.waiting_pan(4.),arm.goal[0])
        old=arm.goal[0]
        for i in range(60):
            q=show.waiting_pan(4.6+i*.02)
            self.assertLessEqual(abs(q-arm.goal[0]),3)
            arm.goal[0]=q
            arm.update()
        self.assertGreater(arm.goal[0],old)
        show.cue_path=None
        show.cue_lock=0
        show.pan_resumes=1
        show.missing_since=9.
        show.notice_pose(12.,arm.goal[0])
        self.assertEqual(show.cue_name,'recognize')
        show.cue_path=show.cue_name=None
        show.pan_resumes=2
        show.missing_since=22.
        show.notice_pose(25.,arm.goal[0])
        self.assertIsNone(show.cue_name)

    def test_single_frame_can_continue_a_nearby_lock_only(self):
        from simulate import image
        arm=Arm()
        arm.goal=HIGH[:]
        arm.update()
        c=SimpleNamespace(a=arm,phase='read',queue=[],reason='',valid_samples=0,
                          pan_steps=0,greeted=False)
        show=FromLook(c,0.,'greet',60)
        c.phase='notice'
        f=show.follow
        f.record(.9,HIGH[0]);f.record(1.1,HIGH[0])
        good=image(1.,HIGH[0],HIGH[0])
        f.see(1.,good['stamp'],show.measurement(1.,good))
        nearby=dict(image(1.1,HIGH[0],HIGH[0]+5),count=1)
        self.assertIsNotNone(show.measurement(1.1,nearby))
        for frame in (dict(nearby,valid=False),dict(nearby,confidence=.60),
                      dict(image(1.1,HIGH[0],HIGH[0]+60),count=1)):
            self.assertIsNone(show.measurement(1.1,frame))
        self.assertIsNone(show.measurement(1.6,nearby))
        show.waiting_person=True
        self.assertIsNone(show.measurement(1.1,nearby))

    def test_walking_person_and_head_gestures_share_one_pan_command(self):
        from follow_bench4 import WalkingTarget
        arm=Arm()
        arm.goal=HIGH[:]
        arm.pan_acc=20
        arm.update()
        c=SimpleNamespace(a=arm,phase='read',queue=[],reason='',valid_samples=0,
                          pan_steps=0,greeted=False)
        show=FromLook(c,0.,'greet',60)
        target=WalkingTarget()
        poses={}
        waiting=[]
        speed=[]
        for tick in range(5000):
            t=tick*.02
            arm.update()
            frame=target.frame(t,arm.pos[0]) if c.phase in ('look','scan','notice') else {}
            show.tick(t,frame)
            if show.cue_name:
                poses.setdefault(show.cue_name,[]).append(arm.goal[:])
            if c.phase=='notice':
                speed.append(show.follow.velocity)
                if show.waiting_person:
                    waiting.append(arm.goal[0])
            if show.finished:
                break
        self.assertEqual(c.phase,'desk_handoff')
        self.assertEqual(c.show_outcome,'followed')
        self.assertEqual(arm.goal,HIGH)
        self.assertEqual(set(poses),{'stretch','hello','recognize','lean'})
        for cue,rows in poses.items():
            self.assertTrue(all(row[1:3]==HIGH[1:3] for row in rows))
            self.assertGreater(max(row[3] for row in rows)-min(row[3] for row in rows),10)
            if cue!='stretch':
                self.assertGreater(max(row[0] for row in rows)-min(row[0] for row in rows),4)
        self.assertGreater(len(waiting),20)
        self.assertEqual(max(waiting),min(waiting))
        self.assertEqual(show.pan_resumes,1)
        self.assertGreater(max(speed),84)
        self.assertLess(min(speed),-84)

    def test_expression_demo_responds_to_stillness_travel_absence_and_return(self):
        from follow_bench4 import ExpressionTarget
        arm=Arm()
        arm.goal=HIGH[:]
        arm.pan_acc=20
        arm.update()
        c=SimpleNamespace(a=arm,phase='read',queue=[],reason='',valid_samples=0,pan_steps=0,greeted=False)
        show=FromLook(c,0.,'greet',60)
        locked=None
        target=ExpressionTarget()
        starts=[]
        for tick in range(5000):
            t=tick*.02
            arm.update()
            elapsed=0 if locked is None else t-locked
            frame=target.frame(t,arm.pos[0]) if c.phase in ('look','scan','notice') else {}
            before=arm.goal[:]
            last_cue=show.cue_name
            show.tick(t,frame)
            if c.phase=='notice':
                if locked is None:
                    locked=t
                if show.cue_name and show.cue_name!=last_cue:
                    starts.append((show.cue_name,elapsed))
                self.assertLessEqual(max(abs(p-q) for p,q in zip(before[3:],arm.goal[3:])),2)
            if show.finished:
                break
        self.assertEqual([name for name,_ in starts],['hello','listen','lean','wonder','recognize'])
        self.assertTrue(30.<=starts[3][1]<36.)
        self.assertEqual(c.show_outcome,'followed')
        self.assertEqual(c.phase,'desk_handoff')
        self.assertEqual(arm.goal,HIGH)

    def test_wrist_clock_waits_for_both_accepted_goals(self):
        a=Arm()
        a.goal=HIGH[:]
        a.update()
        c=SimpleNamespace(a=a,phase='read',queue=[],reason='',valid_samples=0,pan_steps=0,greeted=False)
        show=FromLook(c,0.,'greet',60)
        show.start_cue('lean',0.,-1)
        for tick in range(1,100):
            target=show.cue_pose(.02*tick,2200)
            if target[3:]!=a.goal[3:]:
                break
        self.assertNotEqual(target[3:],a.goal[3:])
        before=show.cue_time
        for k in range(1,20):
            self.assertEqual(show.cue_pose(.02*(tick+k),2200)[3:],target[3:])
        self.assertEqual(show.cue_time,before)
        a.goal[3:]=target[3:]
        show.cue_pose(.02*(tick+20),2200)
        self.assertGreater(show.cue_time,before)

    def test_side_glance_mirrors_roll_and_does_not_take_pan_control(self):
        a=Arm()
        a.goal=HIGH[:]
        a.update()
        c=SimpleNamespace(a=a,phase='read',queue=[],reason='',valid_samples=0,pan_steps=0,greeted=False)
        show=FromLook(c,0.,'greet',60)
        traces=[]
        for side in (-1,1):
            show.start_cue('lean',0.,side)
            trace=[]
            for tick in range(240):
                pan=HIGH[0]+tick
                pose=show.cue_pose(.02*tick,pan)
                self.assertEqual(pose[:3],[pan,*HIGH[1:3]])
                trace.append((pose[3]-HIGH[3],side*(pose[4]-HIGH[4])))
                a.goal=pose
                if show.cue_name is None:
                    break
            self.assertIsNone(show.cue_name)
            self.assertEqual(trace[-1],(0,0))
            traces.append(trace)
        self.assertEqual(traces[0],traces[1])

    def test_isolated_roll_dip_requires_three_full_scans_before_motion(self):
        a=Arm()
        a.goal=HIGH[:]
        a.update()
        c=SimpleNamespace(a=a,phase='read',queue=[],reason='',valid_samples=0,pan_steps=0,greeted=False)
        show=FromLook(c,0.,'greet',60)
        c.phase='notice'
        replies=[[ms,5.2,24,0,0] for ms in (32,59,86)]
        a.last_anomaly={'id':5,'samples':replies,'short_frames':[{'ms':r[0]} for r in replies]}
        show.recheck(.10,5,4.3,replies)
        self.assertEqual(show.confirm,3)
        held=a.goal[:]
        for n in range(3):
            a.update()
            show.run(.20+n*.02,{})
            self.assertEqual(a.goal,held)
            self.assertEqual(show.confirm,2-n)
        self.assertAlmostEqual(show.face_clock,.24)
        self.assertAlmostEqual(show.follow.last,.24)
        self.assertEqual(show.face_speed,0.)
        show.recheck(.28,5,4.4,replies)
        show.recheck(.39,5,4.8,replies)
        self.assertEqual(show.confirm,12)
        self.assertEqual(a.goal,held)

    def test_late_supply_review_preserves_only_a_fresh_confirmed_face(self):
        for last_seen,waiting,keep in ((.96,False,True),(.64,False,False),(.96,True,False)):
            a=Arm()
            a.goal=HIGH[:]
            a.update()
            c=SimpleNamespace(a=a,phase='read',queue=[],reason='',valid_samples=0,pan_steps=0,greeted=False)
            show=FromLook(c,0.,'greet',60)
            c.phase='notice'
            show.last_seen=last_seen
            show.waiting_person=waiting
            show.seen=[(last_seen-dt,('nose',270),0.) for dt in (.14,.07,0.)]
            replies=[[ms,5.2,24,0,0] for ms in (6,32,58)]
            a.last_anomaly=dict(id=5,samples=replies,short_frames=replies)
            show.recheck(1.,5,4.3,replies)
            self.assertEqual(show.confirm,3)
            self.assertEqual(bool(show.seen),keep)
            self.assertFalse(a.commands)

    def test_overlapped_review_counts_only_spaced_healthy_five_axis_scans(self):
        for elapsed,voltage,expected in ((.025,5.2,1),(.005,5.2,3),(.025,5.,3)):
            a=Arm()
            a.goal=HIGH[:]
            a.update()
            c=SimpleNamespace(a=a,phase='read',queue=[],reason='',valid_samples=0,pan_steps=0,greeted=False)
            show=FromLook(c,0.,'greet',60)
            c.phase='notice'
            replies=[[ms,5.2,24,0,0] for ms in (5,31,57)]
            scans=[dict(at=t,volts=[voltage]*5,raw_goals=a.goal[:]) for t in (1.,1.+elapsed)]
            a.last_anomaly=dict(id=5,samples=replies,short_frames=replies,held_scans=scans)
            show.recheck(.10,5,4.4,replies)
            self.assertEqual(show.confirm,expected)
            self.assertEqual(a.commands,[])

    def test_second_roll_trigger_credits_only_its_own_fresh_scans(self):
        for shift,extra,remaining,period in ((0.,False,10,.010),(-1.,False,12,.020),
                                               (0.,True,12,.020)):
            a=Arm()
            a.goal=HIGH[:]
            a.update()
            c=SimpleNamespace(a=a,phase='read',queue=[],reason='',valid_samples=0,pan_steps=0,greeted=False)
            show=FromLook(c,0.,'greet',60)
            c.phase='notice'
            replies=[[ms,5.2,24,0,0] for ms in (32,58,85)]
            show.recheck(.10,5,4.2,replies)
            scans=[dict(at=t,sampled_at=t,raw_goals=a.goal[:],volts=[5.2]*5)
                   for t in (.24+shift,.267+shift)]
            a.last_anomaly=dict(id=5,samples=replies,short_frames=replies,held_scans=scans,
                                first_pass=replies if extra else None)
            show.recheck(.20,5,4.6,replies)
            self.assertEqual((show.confirm,show.scan_review_period),(remaining,period))
            for n in range(remaining):
                show.run(.29+n*period,{})
                self.assertEqual(show.confirm,remaining-n-1)
                self.assertFalse(a.commands)

    def test_deeper_pitch_dip_counts_twelve_independent_healthy_scans(self):
        for start,spacing,lowest,remaining in ((.135,.026,5.2,10),(.135,.009,5.2,12),
                                               (.135,.026,5.,12),(-.12,.026,5.2,12)):
            a=Arm()
            a.goal=HIGH[:]
            a.update()
            c=SimpleNamespace(a=a,phase='read',queue=[],reason='',valid_samples=0,pan_steps=0,greeted=False)
            show=FromLook(c,0.,'greet',60)
            c.phase='notice'
            replies=[[ms,5.2,24,0,0] for ms in (31,58,85)]
            scans=[dict(sampled_at=t,at=t,volts=[lowest]*5,raw_goals=a.goal[:]) for t in (start,start+spacing)]
            a.last_anomaly=dict(id=4,volts=4.6,interleaved_pitch=True,samples=replies,held_scans=scans)
            show.recheck(.10,4,4.6,replies)
            self.assertEqual(show.confirm,remaining)
            self.assertEqual(show.scan_review_period,.020)
            for n in range(remaining):
                show.run(.20+n*.020,{})
                self.assertEqual(show.confirm,remaining-n-1)
                self.assertEqual(a.commands,[])

    def test_independent_second_pitch_dip_uses_full_hold_and_third_latches(self):
        a=Arm()
        a.goal=HIGH[:]
        a.update()
        c=SimpleNamespace(a=a,phase='read',queue=[],reason='',valid_samples=0,pan_steps=0,greeted=False)
        show=FromLook(c,0.,'greet',60)
        c.phase='notice'
        full=bytearray(31)
        full[0],full[22]=1,52
        for off in (2,27):
            full[off:off+2]=a.goal[3].to_bytes(2,'little')
        replies=[[ms,5.2,24,0,0] for ms in (7,34,61)]
        def trigger(t):
            scans=[dict(at=t+n*.026,sampled_at=t+.012+n*.026,volts=[5.2]*5,raw_goals=a.goal[:]) for n in range(2)]
            a.last_anomaly=dict(id=4,samples=replies,short_frames=replies,held_scans=scans,
                                full_confirmation=dict(payload=list(full)))
            show.recheck(t,4,4.7,replies)
        trigger(.10)
        show.run(.19,{})
        self.assertFalse(show.confirm)
        trigger(1.10)
        self.assertEqual(show.confirm,10)
        self.assertEqual(show.scan_review_period,.0125)
        for n in range(10):
            show.run(1.19+show.scan_review_period*n,{})
        self.assertFalse(show.confirm)
        with self.assertRaisesRegex(RuntimeError,'recurring voltage'):
            trigger(2.25)
        self.assertEqual(a.commands,[])

    def test_waking_repeated_pitch_voltage_stays_latched_after_clean_short_reads(self):
        a=Arm()
        a.goal=[2217,1485,2160,2658,2592]
        a.update()
        a.pos=[2216,1501,2168,2656,2594]
        a.current_load=[0,136,72,31,28]
        c=SimpleNamespace(a=a,phase='read',queue=[],reason='')
        show=FromLook(c,0.,'greet',60)
        replies=[[ms,5.2,23,0,0] for ms in (34,60,86)]
        full=[1,2,98,10,0,0,100,0,232,3,0,0,0,0,0,1,96,10,0,0,31,0,52,23,0,0,0,98,10,1,0]
        a.last_anomaly=dict(id=4,samples=replies,short_frames=replies,full_confirmation=dict(payload=full))
        show.recheck(2.43,4,4.8,replies)
        for i in range(12):
            show.run(2.54+.02*i,{})
        self.assertEqual((c.phase,show.confirm),('waking',0))
        with self.assertRaisesRegex(RuntimeError,'recurring voltage'):
            show.recheck(3.688,4,4.7,replies)
        self.assertEqual(c.phase,'fault_hold')
        self.assertEqual(a.commands,[])

    def test_stationary_wake_repeat_requires_unchanged_verified_hold_and_latches_third(self):
        for case in ('healthy','write','shift','load','moving','weak','early','alarm','during','third','late_low'):
            with self.subTest(case=case):
                a=Arm()
                a.goal=[2217,1485,2160,2658,2592]
                a.update()
                a.steps=73
                a.pos=[2216,1501,2168,2656,2594]
                a.current_load=[0,136,72,31,28]
                c=SimpleNamespace(a=a,phase='read',queue=[],reason='')
                show=FromLook(c,0.,'greet',60)
                def trigger(t,v):
                    replies=[[ms,5.2,23,0,0] for ms in (34,60,86)]
                    full=[1,2,98,10,0,0,100,0,232,3,0,0,0,0,0,1,96,10,0,0,31,0,52,23,0,0,0,98,10,1,0]
                    raw=full[:]
                    raw[22]=round(10*v)
                    if case=='alarm':raw[25]=1
                    a.last_anomaly=dict(id=4,volts=v,samples=replies,trigger_payload=raw,
                        short_frames=[dict(ms=r[0],payload=[52,23,0,0,0]) for r in replies],
                        full_confirmation=dict(payload=full))
                    show.recheck(t,4,v,replies)
                trigger(2.43,4.8)
                self.assertEqual(show.confirm,12)
                if case!='during':
                    for i in range(12):
                        a.volts[2]=5. if case=='weak' and i==4 else 5.2
                        show.run(2.54+.02*i,{})
                if case!='moving':show.cue_path=None
                if case=='write':a.steps+=1
                if case=='shift':a.pos[0]+=3
                if case=='load':a.current_load[3]=128
                if case not in ('healthy','third','late_low'):
                    with self.assertRaisesRegex(RuntimeError,'recurring voltage'):
                        trigger(2.82 if case=='early' else 3.688,4.7)
                else:
                    trigger(3.688,4.7)
                    self.assertEqual(show.confirm,12)
                    if case=='late_low':
                        a.volts[1]=5.
                        with self.assertRaisesRegex(RuntimeError,'unstable wake'):
                            show.tick(3.80,{})
                    else:
                        for i in range(12):
                            show.run(3.80+.02*i,{})
                        self.assertEqual(show.confirm,0)
                        if case=='third':
                            with self.assertRaisesRegex(RuntimeError,'recurring voltage'):
                                trigger(4.10,4.8)
                self.assertFalse(a.commands)

    def test_resume_speed_requires_consecutive_measured_motion_and_fresh_direction(self):
        a=Arm()
        a.goal=HIGH[:]
        a.update()
        c=SimpleNamespace(a=a,phase='read',queue=[],reason='',valid_samples=0,pan_steps=0,greeted=False)
        show=FromLook(c,0.,'greet',60)
        show.timeout=60.
        show.review_velocity={3:-40.}
        a.pos[3]=2600
        scans=[dict(sampled_at=.02,ticks=[0,0,0,2603,0]),dict(sampled_at=.05,ticks=[0,0,0,2601,0])]
        a.last_anomaly=dict(held_scans=scans)
        self.assertAlmostEqual(show.measured_resume_speed(3,.09,-55.),-25.)
        self.assertEqual(show.measured_resume_speed(3,.09,55.),0.)
        self.assertEqual(show.measured_resume_speed(3,.20,-55.),0.)
        a.pos[3]=2601
        self.assertEqual(show.measured_resume_speed(3,.09,-55.),0.)

    def test_pitch_preload_holds_at_zero_and_reverses_continuously(self):
        a=Arm()
        a.goal=HIGH[:]
        a.update()
        c=SimpleNamespace(a=a,phase='read',queue=[],reason='',valid_samples=0,pan_steps=0,greeted=False)
        show=FromLook(c,0.,'greet',60)
        c.phase='notice'
        show.timeout=60.
        show.pitch_lead=4.
        show.cue_path=None
        show.cue_lock=show.pan_resumes
        show.face_stamp=.02
        with patch('contact_show4.s_curve',side_effect=[(0.,0.),(-12.,-50.)]):
            show.notice_pose(.02,a.goal[0])
            self.assertEqual(show.pitch_lead,4.)
            a.goal[3]=show.sent_pitch
            show.notice_pose(.04,a.goal[0])
        self.assertLess(show.pitch_lead,4.)
        self.assertGreaterEqual(show.pitch_lead,4.-44.*.02)

    def test_pitch_turn_coasts_through_zero_only_with_fresh_matching_evidence(self):
        for sign in (-1.,1.):
            for case in ('turn','waiting','stale','cue','near','opposed','slow','rest','braking'):
                with self.subTest(sign=sign,case=case):
                    a=Arm()
                    a.goal=HIGH[:]
                    a.update()
                    c=SimpleNamespace(a=a,phase='read',queue=[],reason='')
                    show=FromLook(c,0.,'greet',60)
                    c.phase='notice'
                    if case!='cue':
                        show.cue_path=None
                    show.waiting_person=case=='waiting'
                    show.pitch_rate_peak=5. if case=='slow' else 32.
                    show.face_solution={'pitch_ticks':a.pos[3]+10*sign}
                    show.filtered_pitch=a.pos[3]+(2 if case=='near' else 10)*sign
                    show.face_speed=0.
                    show.face_acceleration=(-12. if case=='braking' else 12.)*sign
                    show.pitch_lead=-4.*sign
                    show.pitch_lead_rate=0. if case=='rest' else 72.*sign
                    show.update_pitch_lead(.02,.21 if case=='stale' else .04,
                                           (-3. if case=='opposed' else 3.)*sign)
                    if case=='turn':
                        self.assertGreater(sign*show.pitch_lead_rate,0.)
                        self.assertTrue(-4.<sign*show.pitch_lead<=-2.)
                    else:
                        self.assertEqual((show.pitch_lead,show.pitch_lead_rate),(-4.*sign,0.))

    def test_short_return_retains_running_bias_only_until_shaft_moves(self):
        for sign in (-1.,1.):
            for case in ('stuck','moving','near','stale','opposite','cue','loaded'):
                with self.subTest(sign=sign,case=case):
                    a=Arm()
                    a.goal=HIGH[:]
                    a.update()
                    c=SimpleNamespace(a=a,phase='read',queue=[],reason='')
                    show=FromLook(c,0.,'greet',60)
                    c.phase='notice'
                    if case!='cue':
                        show.cue_path=None
                    a.feedback[3][0]=a.pos[3]+sign*(8 if case=='loaded' else 1)
                    show.filtered_pitch=a.pos[3]+sign*(2 if case=='near' else 6)
                    show.face_solution={'pitch_ticks':show.filtered_pitch}
                    show.subject_pitch_rate=-2.*sign
                    show.pitch_rate_peak=12.
                    show.face_speed=5.*sign
                    show.face_acceleration=22.*sign
                    show.pitch_shaft_rate=12.*sign if case=='moving' else 0.
                    show.pitch_lead=(5.5 if case=='loaded' else 4.8)*sign
                    before=sign*show.pitch_lead
                    show.update_pitch_lead(.02,.18 if case=='stale' else .04,
                                           (-5. if case=='opposite' else 5.)*sign)
                    if case=='stuck':
                        self.assertTrue(4.8<sign*show.pitch_lead<5.)
                    else:
                        self.assertLessEqual(sign*show.pitch_lead,before)
                    if case=='moving':
                        self.assertGreaterEqual(sign*show.pitch_lead,4.75)

    def test_short_and_long_pitch_reversals_take_up_friction_at_the_same_rate(self):
        offsets=[]
        for speed in (4.,45.):
            a=Arm()
            a.goal=HIGH[:]
            a.update()
            c=SimpleNamespace(a=a,phase='read',queue=[],reason='',valid_samples=0,pan_steps=0,greeted=False)
            show=FromLook(c,0.,'greet',60)
            c.phase='notice'
            show.timeout=60.
            show.pitch_lead=-7.
            show.pitch_rate_peak=35.
            with patch('contact_show4.s_curve',return_value=(speed,0.)):
                for frame in range(1,11):
                    t=.02*frame
                    show.face_stamp=t
                    a.goal=show.notice_pose(t,a.goal[0])
            offsets.append(show.pitch_lead)
        self.assertAlmostEqual(offsets[0],offsets[1])
        self.assertGreater(offsets[0],5.)
        self.assertLess(offsets[0],7.)

    def test_centered_stationary_face_keeps_absolute_wrist_preload_until_bearing_changes(self):
        a=Arm()
        a.goal=HIGH[:]
        a.update()
        c=SimpleNamespace(a=a,phase='read',queue=[],reason='',valid_samples=0,pan_steps=0,greeted=False)
        show=FromLook(c,0.,'greet',60)
        show.cue_path=None
        show.face_solution={'pitch_ticks':2668}
        a.pos[3],a.goal[3],a.feedback[3][0]=2670,2674,2674
        show.filtered_pitch=2668.
        for jitter in (.2,-.3,.4):
            show.face_offset=2668.+jitter-show.neutral[3]
            self.assertTrue(show.settle_pitch_lead(.02,.05))
            self.assertAlmostEqual(show.neutral[3]+show.face_offset+show.pitch_lead,2674)
        show.filtered_pitch=2664.
        lead=show.pitch_lead
        show.settle_pitch_lead(.02,.05)
        self.assertLess(show.pitch_lead,lead)

    def test_stopped_face_keeps_taking_up_a_measured_four_count_error(self):
        a=Arm()
        a.goal=HIGH[:]
        a.update()
        c=SimpleNamespace(a=a,phase='read',queue=[],reason='',valid_samples=0,pan_steps=0,greeted=False)
        show=FromLook(c,0.,'greet',60)
        show.cue_path=None
        a.pos[3],a.goal[3],a.feedback[3][0]=2664,2670,2670
        show.filtered_pitch=2668.
        show.face_solution={'pitch_ticks':2668}
        show.pitch_lead=1.53
        for _ in range(26):
            self.assertTrue(show.settle_pitch_lead(.02,.05))
        self.assertGreater(show.pitch_lead,5.)
        a.pos[3]=2668
        for _ in range(40):
            show.settle_pitch_lead(.02,.05)
        self.assertLess(abs(show.pitch_lead_rate),.01)
        self.assertLess(show.pitch_lead,11.)
        a.pos[3]=2664
        for _ in range(120):
            show.settle_pitch_lead(.02,.05)
        self.assertEqual(show.pitch_lead,11.)
        self.assertFalse(show.settle_pitch_lead(.02,.25))
        a.feedback[3][0]=2664
        self.assertFalse(show.settle_pitch_lead(.02,.05))
        a.feedback[3][0]=2670
        show.subject_pitch_rate=-20.
        self.assertFalse(show.settle_pitch_lead(.02,.05))

    def test_wrist_preload_withdrawal_does_not_reverse_advancing_target(self):
        for direction in (-1.,1.):
            for braking in (False,True):
                arm=Arm()
                arm.goal=HIGH[:]
                arm.update()
                c=SimpleNamespace(a=arm,phase='read',queue=[],reason='',valid_samples=0,pan_steps=0,greeted=False)
                show=FromLook(c,0.,'greet',60)
                show.cue_path=None
                show.pitch_rate_peak=32.
                show.face_speed=10.*direction
                show.face_acceleration=(-8. if braking else 8.)*direction
                show.subject_pitch_rate=12.*direction
                show.pitch_shaft_rate=32.*direction
                arm.feedback[3][0]=arm.pos[3]+int(7*direction)
                show.pitch_lead=7.11*direction
                show.pitch_lead_rate=-18.52*direction
                start=show.pitch_lead
                show.update_pitch_lead(.02,.05,13.*direction)
                advance=direction*(show.pitch_lead-start+.02*show.face_speed)
                if braking:
                    self.assertLess(advance,0.)
                else:
                    self.assertGreaterEqual(advance,.0999)
                    self.assertGreaterEqual(direction*show.pitch_lead_rate,-5.)
                    # In the measured positive turn the neutral was 2655 and
                    # the fractional offset advanced from -62.4 to -62.2.
                    old_goal=round(2655+direction*(-62.4)+start)
                    new_goal=round(2655+direction*(-62.2)+show.pitch_lead)
                    self.assertEqual(old_goal,new_goal)

    def test_wrist_running_bias_uses_recent_subject_motion_at_equal_planner_speed(self):
        a=Arm()
        a.goal=HIGH[:]
        a.update()
        c=SimpleNamespace(a=a,phase='read',queue=[],reason='',valid_samples=0,pan_steps=0,greeted=False)
        show=FromLook(c,0.,'greet',60)
        show.cue_path=None
        show.face_speed=6.
        for peak,expected in ((5.,2.5),(22.,7.)):
            show.pitch_lead=show.pitch_lead_rate=0.
            show.pitch_rate_peak=peak
            for _ in range(45):
                show.update_pitch_lead(.02,.05,6.)
            self.assertAlmostEqual(show.pitch_lead,expected,places=3)

    def test_slow_pitch_unloads_previous_direction_before_planner_reverses(self):
        a=Arm()
        a.goal=HIGH[:]
        a.update()
        c=SimpleNamespace(a=a,phase='read',queue=[],reason='',valid_samples=0,pan_steps=0,greeted=False)
        show=FromLook(c,0.,'greet',60)
        show.cue_path=None
        show.pitch_rate_peak=5.
        show.pitch_lead=4.
        show.face_speed=1.
        show.subject_pitch_rate=.45
        show.subject_pitch_accel=-4.
        for _ in range(15):
            show.update_pitch_lead(.02,.05,1.)
        self.assertLess(show.pitch_lead,0.)
        prior=show.pitch_lead
        show.update_pitch_lead(.02,.30,1.)
        self.assertEqual(show.pitch_lead,prior)

    def test_continuing_speed_word_rise_is_limited_but_reversal_is_immediate(self):
        a=Arm()
        a.goal=HIGH[:]
        a.update()
        c=SimpleNamespace(a=a,phase='read',queue=[],reason='',valid_samples=0,pan_steps=0,greeted=False)
        show=FromLook(c,0.,'greet',60)
        c.phase='notice'
        show.cue_path=None
        show.last=1.04
        q=a.goal[:]
        q[0]-=1
        q[3]+=2
        show.follow_speed_words={1:(1.,a.goal[0],-1,17,.5),4:(1.,a.goal[3],1,16,.5)}
        packets=show.smooth_follow_words(q,{1:72,4:100})
        self.assertEqual((packets[1][3],packets[4][3]),(27,29))
        q[0]=a.goal[0]+1
        self.assertEqual(show.smooth_follow_words(q,{1:72,4:100})[1][3],72)
        show.follow_speed_words[4]=(1.,a.goal[3],1,16,.98)
        a.pos[3]=a.feedback[3][0]
        q[3]=a.pos[3]+2
        self.assertEqual(show.smooth_follow_words(q,{1:72,4:100})[4][3],100)
        show.last=1.2
        self.assertEqual(show.smooth_follow_words(q,{1:72,4:100})[4][3],100)
        show.waiting_person=True
        self.assertFalse(show.smooth_follow_words(q,{1:72,4:100}))
        self.assertFalse(show.follow_speed_words)

    def test_breakaway_boost_requires_remaining_shaft_travel(self):
        a=Arm()
        a.goal=HIGH[:]
        a.update()
        c=SimpleNamespace(a=a,phase='read',queue=[],reason='',valid_samples=0,pan_steps=0,greeted=False)
        show=FromLook(c,0.,'greet',60)
        c.phase='notice'
        show.cue_path=None
        show.last=1.02
        for direction in (-1,1):
            q=a.goal[:]
            for k in (0,3):
                q[k]+=direction
            show.follow_speed_words={i:(1.,a.goal[i-1],direction,32,.98) for i in (1,4)}
            for ahead in (0,1,-1):
                for k in (0,3):
                    a.pos[k]=q[k]+direction*ahead
                    a.feedback[k][0]=a.pos[k]
                words=show.smooth_follow_words(q,{1:78,4:90})
                expected=(78,90) if ahead<0 else (37,39)
                self.assertEqual((words[1][3],words[4][3]),expected,(direction,ahead))

    def test_late_one_tick_packet_does_not_bank_unused_acceleration(self):
        a=Arm()
        a.goal=HIGH[:]
        a.update()
        c=SimpleNamespace(a=a,phase='read',queue=[],reason='',valid_samples=0,pan_steps=0,greeted=False)
        show=FromLook(c,0.,'greet',60)
        c.phase='notice'
        show.cue_path=None
        show.last=1.10
        q=a.goal[:]
        q[0]-=1
        a.pos[0]=q[0]-1
        a.feedback[0][0]=a.goal[0]
        show.follow_speed_words={1:(1.,a.goal[0],-1,36,.50)}
        self.assertEqual(show.smooth_follow_words(q,{1:61})[1][3],41)
        a.pos[0]=q[0]+1
        self.assertEqual(show.smooth_follow_words(q,{1:61})[1][3],61)

    def test_word_drop_eases_only_for_a_lagging_shaft_and_obeys_caller_cap(self):
        a=Arm()
        a.goal=HIGH[:]
        a.update()
        c=SimpleNamespace(a=a,phase='read',queue=[],reason='',valid_samples=0,pan_steps=0,greeted=False)
        show=FromLook(c,0.,'greet',60)
        c.phase='notice'
        show.cue_path=None
        show.last=1.02
        show.face_speed=40.
        q=a.goal[:]
        q[3]+=2
        a.feedback[3][0]=a.goal[3]
        show.follow_speed_words[4]=(1.,a.goal[3],1,65,.2)
        show.pitch_shaft_rate=12.
        self.assertEqual(show.smooth_follow_words(q,{4:16},{4:34})[4][3],34)
        show.pitch_shaft_rate=44.
        self.assertEqual(show.smooth_follow_words(q,{4:16},{4:34})[4][3],16)

    def test_sub_four_tick_face_motion_keeps_asking_for_travel(self):
        a=Arm()
        a.goal=HIGH[:]
        a.update()
        c=SimpleNamespace(a=a,phase='read',queue=[],reason='',valid_samples=0,pan_steps=0,greeted=False)
        show=FromLook(c,0.,'greet',60)
        c.phase='notice'
        show.timeout=60.
        show.face_stamp=.02
        show.subject_pitch_rate=2.5
        show.pitch_rate_peak=3.
        show.filtered_pitch=show.neutral[3]
        with patch('contact_show4.s_curve',return_value=(0.,0.)) as ramp:
            show.notice_pose(.02,a.goal[0])
        self.assertGreater(ramp.call_args.args[2],2.)
        show.subject_pitch_rate=show.pitch_rate_peak=0.
        with patch('contact_show4.s_curve',return_value=(0.,0.)) as ramp:
            show.notice_pose(.04,a.goal[0])
        self.assertEqual(ramp.call_args.args[2],0.)

    def test_pitch_short_review_needs_independent_full_target_readback(self):
        for mismatch,expected in ((0,3),(1,12)):
            a=Arm()
            a.goal=HIGH[:]
            a.update()
            c=SimpleNamespace(a=a,phase='read',queue=[],reason='',valid_samples=0,pan_steps=0,greeted=False)
            show=FromLook(c,0.,'greet',60)
            c.phase='notice'
            full=bytearray(31)
            full[0],full[22]=1,52
            full[2:4]=(a.goal[3]+mismatch).to_bytes(2,'little')
            full[27:29]=a.goal[3].to_bytes(2,'little')
            replies=[[ms,5.2,24,0,0] for ms in (32,59,86)]
            a.last_anomaly={'id':4,'samples':replies,'short_frames':replies,'full_confirmation':{'payload':full}}
            show.recheck(.10,4,4.8,replies)
            self.assertEqual(show.confirm,expected)

    def test_camera_branch_after_measured_look(self):
        for person in (False,True):
            with self.subTest(person=person):
                arm=Arm()
                arm.goal=HIGH[:]
                arm.update()
                controller=SimpleNamespace(a=arm,phase='read',queue=[],reason='',valid_samples=0,
                                           pan_steps=0,greeted=False)
                show=FromLook(controller,0.,'greet',12)
                show.recheck(.01,4,4.6,[(ms,5.2,25,0,0) for ms in (33,61,86)])
                phases=[]
                for tick in range(1,6500):
                    now=tick*.02
                    arm.update()
                    if not phases or controller.phase!=phases[-1]:
                        phases.append(controller.phase)
                    target=image(now,arm.pos[0],2200) if person and now>5 else {}
                    show.tick(now,target)
                    if show.finished:
                        break
                self.assertTrue(show.finished)
                self.assertEqual(phases[0],'waking')
                self.assertEqual(controller.phase,'desk_handoff')
                self.assertEqual(controller.show_outcome,'followed' if person else 'no_person')
                self.assertEqual('notice' in phases,person)

    def test_tracking_pitch_waits_for_reference_without_blocking_pan(self):
        a=Arm()
        a.goal=HIGH[:]
        a.update()
        c=SimpleNamespace(a=a,phase='read',queue=[],reason='',valid_samples=0,pan_steps=0,greeted=False)
        show=FromLook(c,0.,'greet',60)
        c.phase='notice'
        ref=a.goal[3]+8
        a.feedback[3]=[ref,0,0,0,0,1]
        q=a.goal[:]
        q[0]+=1
        q[3]-=2
        show.send(q)
        self.assertEqual(a.goal[0],q[0])
        self.assertEqual(a.goal[3],HIGH[3])
        a.feedback[3][0]-=2
        show.send(q)
        self.assertEqual(a.goal[3],q[3])

    def test_loaded_pitch_meters_pending_reference_without_holding_pan(self):
        for sign in (-1,1):
            for effort,pending,allowed in ((164,0,3),(175,1,1),(197,0,1),(207,0,0),(229,0,0)):
                a=Arm()
                a.goal=HIGH[:]
                a.update()
                c=SimpleNamespace(a=a,phase='read',queue=[],reason='',valid_samples=0,pan_steps=0,greeted=False)
                show=FromLook(c,0.,'greet',60)
                c.phase='notice'
                shaft=2736
                a.pos[3]=shaft
                old=shaft+sign*10
                a.goal[3]=old
                a.feedback[3]=[old-sign*pending,0,effort,0,0,pending]
                a.current_load[3]=effort
                q=a.goal[:]
                q[0]+=1
                q[3]+=sign*3
                show.send(q)
                self.assertEqual(a.goal[0],q[0])
                self.assertEqual(a.goal[3],old+sign*allowed)
                q[3]=a.goal[3]-sign
                show.send(q)
                self.assertEqual(a.goal[3],old+sign*(allowed-1))

    def test_face_above_and_below_drives_pitch_with_shoulders_visible(self):
        from scenes import AXIS
        a=Arm()
        a.goal=HIGH[:]
        a.update()
        c=SimpleNamespace(a=a,phase='read',queue=[],reason='',valid_samples=0,pan_steps=0,greeted=False)
        show=FromLook(c,0.,'greet',21)
        locked=None
        offsets=[]
        for i in range(4200):
            t=i*.02
            a.update()
            elapsed=0 if locked is None else t-locked
            f=image(t,a.pos[0],HIGH[0])
            # Shoulders stay centred while a diagonal face moves up, down, then disappears.
            y=(-75 if elapsed<6 else 75)-(a.pos[3]-HIGH[3])
            x=28+(a.pos[0]-HIGH[0])
            nose=[.5+(x*AXIS[0]+y*AXIS[1])/640,.5+(x*AXIS[1]-y*AXIS[0])/360]
            if elapsed<13:
                f.update(kind='shoulders',nose=nose,nose_score=.95)
            before=a.goal[:]
            show.tick(t,f)
            if c.phase=='notice':
                if locked is None:locked=t
                offsets.append((elapsed,show.face_offset))
                self.assertLessEqual(abs(before[3]-a.goal[3]),2)
            if show.finished:break
        self.assertEqual(c.phase,'desk_handoff')
        self.assertLess(min(v for t,v in offsets if t<6),-40)
        self.assertGreater(max(v for t,v in offsets if 6<t<13),40)
        held=[v for t,v in offsets if 15<t<19]
        self.assertAlmostEqual(min(held),max(held),places=8)
        self.assertEqual(round(min(held)),round(max(held)))
        self.assertEqual(a.goal,HIGH)

    def test_camera_ray_solves_both_joint_angles_at_a_pitched_pose(self):
        import math
        from contact_show4 import face_bearing,FOCAL_PX,RAD_PER_TICK
        from scenes import AXIS
        for start,pan,tilt in ((0,0,0),(100,-.17,.09),(-110,.12,-.10)):
            pitch=start*RAD_PER_TICK
            down=math.sin(pitch+tilt)
            forward=math.cos(pitch+tilt)*math.cos(pan)
            right=-math.cos(pitch+tilt)*math.sin(pan)
            z=forward*math.cos(pitch)+down*math.sin(pitch)
            u=right*FOCAL_PX/z
            v=(down*math.cos(pitch)-forward*math.sin(pitch))*FOCAL_PX/z
            point=(.5+(u*AXIS[0]+v*AXIS[1])/640,.5+(u*AXIS[1]-v*AXIS[0])/360)
            y,p=face_bearing(point,LOOK[3]+start)
            self.assertAlmostEqual(y,pan,places=5)
            self.assertAlmostEqual(p,tilt,places=5)

    def test_moving_face_projection_follows_both_measured_axes_at_camera_rate(self):
        from follow_bench4 import MovingFace
        from contact_show4 import face_bearing,RAD_PER_TICK
        import math
        target=MovingFace()
        target.frame(0.,LOOK[0],LOOK[3])
        obs=target.frame(5.,LOOK[0]-25,LOOK[3]+12)
        self.assertIs(target.frame(5.02,LOOK[0],LOOK[3]),obs)
        pan,tilt=face_bearing(obs['nose'],LOOK[3]+12)
        self.assertAlmostEqual(pan/RAD_PER_TICK,25+125*math.sin(2*.68),places=4)
        self.assertAlmostEqual(tilt/RAD_PER_TICK,-12+70*math.sin(2*.67),places=4)

    def test_restart_from_live_desktop(self):
        h=dict(torque_on=[1]*5,locked=[1]*5,actual_caps=[1000]*5,raw_goals=READ[:],
               ticks=DESK[:],feedback=[[v,0,0,0,0,0] for v in READ],temps=[23,25,35,25,25])
        at_desk(h)
        daily_start(h)
        for t in (40,42,45,47,50,59):
            daily_start(dict(h,temps=[t]*5))
        for temps in (None,[],[23,25,60,25,25],[23,25,61,25,25],[23,25,0,25,25]):
            hot=dict(h,temps=temps)
            at_desk(hot)
            with self.assertRaisesRegex(RuntimeError,'temperature outside demo range'):
                daily_start(hot)
        h['torque_on'][2]=0
        with self.assertRaises(RuntimeError):
            daily_start(h)
