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

    def test_malformed_or_unpowered_never_passes(self):
        self.add('desk_verified')
        self.add('final_readback',torque_on=[1,1,0,1,1])
        self.assertEqual(status(self.root,5.1)['last_run']['result'],'unverified')
        self.log.write_text('{')
        self.assertEqual(status(self.root,5.1)['last_run']['result'],'unverified')
