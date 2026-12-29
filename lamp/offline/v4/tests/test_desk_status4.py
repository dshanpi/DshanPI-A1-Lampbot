import json
from pathlib import Path
import tempfile
import unittest

from desk_status4 import status


class DeskStatus(unittest.TestCase):
    def setUp(self):
        temp=tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root=Path(temp.name)
        records=self.root/'offline/v4/records'
        records.mkdir(parents=True)
        self.log=records/'desk-contact-123.jsonl'
        self.h=dict(at=5.,controller='cold-observer4',phase='pause',ids=[1,2,3,4,5],
                    locked=[1]*5,torque_on=[1]*5,feedback_valid=True,feedback=[[0]*6]*5,
                    ticks=[2081,1751,2040,3173,2586],raw_goals=[2080,1744,2006,3171,2592])
        (self.root/'scene-state.json').write_text(json.dumps(self.h))

    def add(self,stage,**fields):
        with self.log.open('a') as f:
            print(json.dumps(dict(stage=stage,data=dict(self.h,**fields))),file=f)

    def test_distinguish_live_position_from_last_result(self):
        self.add('notice',tracking_input='generated_moving_face')
        self.add('desk_verified',show_outcome='followed')
        self.assertEqual(status(self.root,5.1)['last_run']['result'],'unverified')
        self.add('final_readback')
        s=status(self.root,5.1)
        self.assertTrue(s['desk_held'])
        self.assertEqual(s['last_run']['input'],'generated_moving_face')
        self.assertEqual(s['last_run']['result'],'desk_verified')
        self.assertFalse(status(self.root,9.)['desk_held'])
        self.add('stopped',reason='voltage repeated')
        self.assertEqual(status(self.root,5.1)['last_run']['result'],'stopped')

    def test_temperature_check_does_not_hide_held_pose(self):
        for t in (0,23,39,40,43,45,59,60,61):
            temps=[23,25,t,25,25]
            (self.root/'scene-state.json').write_text(json.dumps(dict(self.h,temps=temps)))
            s=status(self.root,5.1)
            self.assertTrue(s['desk_held'])
            self.assertEqual(s['demo_temperature_trip_c'],60)
            self.assertEqual(s['demo_temperature_ok'],0<t<60)
            self.assertFalse(status(self.root,10.)['demo_temperature_ok'])
        for temps in (None,[23]*4,[23,23,'23',23,23]):
            (self.root/'scene-state.json').write_text(json.dumps(dict(self.h,temps=temps)))
            self.assertFalse(status(self.root,5.1)['demo_temperature_ok'])

    def test_distinguish_low_confirmation_from_a_recovered_read(self):
        for mv in (47,52):
            record=dict(id=4,volts=4.7,full_confirmation=dict(payload=[0]*22+[mv]+[0]*8),
                        samples=[] if mv==47 else [[26,5.2,23,0,0]])
            self.add('tracking_interrupted',reason='voltage repeated',last_anomaly=record)
            self.add('stopped',reason='voltage repeated')
            run=status(self.root,5.1)['last_run']
            self.assertEqual(run['result'],'stopped')
            self.assertEqual(run['voltage_review'],dict(axis=4,trigger_v=4.7,confirmation_v=mv/10,
                                                       short_v=[] if mv==47 else [5.2]))

    def test_tracking_stop_uses_that_ticks_complete_scan(self):
        replies=[dict(axis=i,raw=[0]*20+[52,4,52,27]+[0]*7) for i in range(1,6)]
        replies[3]['raw'][23]=40
        for complete in (False,True):
            self.log.write_text('')
            self.add('tracking_interrupted',reason='check temperature/supply',
                     prior_scan=dict(complete=True,replies=replies),
                     tick_scan=dict(complete=complete,replies=replies))
            self.add('final_readback',temps=[27]*5,volts=[5.2]*5,load=[28]*5)
            self.add('stopped',reason='check temperature/supply')
            run=status(self.root,5.1)['last_run']
            self.assertEqual(run['result'],'stopped')
            self.assertEqual('stop_scan' in run,complete)
            if complete:
                self.assertEqual(run['stop_scan'],dict(temps=[27,27,27,40,27],volts=[5.2]*5,load=[52]*5))
                self.assertEqual(run['after_stop']['temps'],[27]*5)

    def test_pre_relief_current_is_distinct_from_live_hold(self):
        self.add('coordinated',volts=[5.1]*5,load=[24,40,476,0,24],
                 feedback=[[0,0,0,0x806b,0,0]]*5)
        self.add('relieved_hold',load=[24,40,352,0,24])
        self.add('final_readback')
        self.add('stopped',reason='current or drive limit')
        run=status(self.root,5.1)['last_run']
        self.assertEqual(run['last_coordinated']['current_raw'][2],107)
        self.assertEqual(run['last_coordinated']['load'][2],476)
        self.assertEqual(run['result'],'stopped')
        self.assertNotIn('voltage_review',run)

    def test_recovery_does_not_hide_the_previous_stop(self):
        self.add('stopped',reason='elbow failed to break away')
        self.log=self.log.with_name('desk-contact-124.jsonl')
        self.add('return_resume')
        self.add('desk_verified')
        self.add('final_readback')
        s=status(self.root,5.1)
        self.assertTrue(s['last_run']['return_only'])
        self.assertEqual(s['last_run']['result'],'desk_verified')
        self.assertEqual(s['before_return']['result'],'stopped')

    def test_support_and_stopped_recovery_do_not_hide_original_stall(self):
        self.add('stopped',reason='original stall')
        self.log=self.log.with_name('desk-contact-124.jsonl')
        self.add('support_precheck')
        self.add('support_verified')
        self.log=self.log.with_name('desk-contact-125.jsonl')
        self.add('return_resume')
        self.add('stopped',reason='recovery stall')
        self.log=self.log.with_name('desk-contact-126.jsonl')
        self.add('return_resume')
        self.add('desk_verified')
        self.add('final_readback')
        s=status(self.root,5.1)
        self.assertEqual(s['last_run']['result'],'desk_verified')
        self.assertEqual(s['before_return']['reason'],'original stall')
        self.assertEqual(s['recovery_steps'][0]['reason'],'recovery stall')
        self.assertTrue(s['recovery_steps'][1]['support_only'])
        self.assertNotIn('recovery_origin_missing',s)
        for n in range(127,136):
            self.log=self.log.with_name(f'desk-contact-{n}.jsonl')
            self.add('support_precheck')
        self.assertTrue(status(self.root,5.1)['recovery_origin_missing'])

    def test_malformed_or_unpowered_never_passes(self):
        self.add('desk_verified')
        self.add('final_readback',torque_on=[1,1,0,1,1])
        self.assertEqual(status(self.root,5.1)['last_run']['result'],'unverified')
        self.log.write_text('{')
        self.assertEqual(status(self.root,5.1)['last_run']['result'],'unverified')
