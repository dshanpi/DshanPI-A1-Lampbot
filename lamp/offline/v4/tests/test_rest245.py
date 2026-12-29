import unittest
from copy import deepcopy
from unittest.mock import patch

import exit4
from natural4 import unpowered
from rest245 import OBSERVED, summarize
from trajectory4 import DESK


class RestTest(unittest.TestCase):
    def setUp(self):
        self.frame = dict(ticks=list(OBSERVED), locked=[1]*5, torque_on=[0]*5,
                          raw_goals=[0]*5, load=[0]*5, actual_caps=[1000]*5,
                          temps=[27]*5, volts=[5.2]*5,
                          feedback=[[p,0,0,0,0,0] for p in OBSERVED],
                          wrist5_payload=(bytes(22)+bytes([52,27])+bytes(7)).hex(),
                          before={k:[52,27,0,0,0] for k in ('4','5')},
                          after={k:[52,27,0,0,0] for k in ('4','5')}, rereads={})

    def rows(self, altered):
        for n in range(500):
            yield dict(phase='passive245', frame=n+1, mono=n*.13,
                       data=altered if n==289 else self.frame)

    def test_observation_only(self):
        unpowered(self.frame, OBSERVED)
        self.assertFalse(exit4.identified(OBSERVED))
        self.assertEqual(exit4.pose_mismatches(OBSERVED)['B'], [2,4,5])
        self.frame['ticks'][3]+=1
        with self.assertRaises(RuntimeError):
            unpowered(self.frame, OBSERVED)

    def test_recovered_dip_is_retained(self):
        altered = deepcopy(self.frame)
        altered['before']['5'][0] = 43
        with self.assertRaises(ValueError):
            summarize(self.rows(altered), 'passive245', 500)
        altered['rereads']['5'] = [[5.2,27,0,0]]*3
        summary = summarize(self.rows(altered), 'passive245', 500)
        self.assertEqual(summary['voltage_range'], [4.3,5.2])
        self.assertEqual(summary['events'][0]['frame'], 290)
        self.assertEqual(summary['voltage_events'], 1)
        self.assertTrue(summary['events'][0]['reread_in_range'])

    def test_refuse_drift_and_torque(self):
        for key in ('ticks', 'torque_on', 'raw_goals'):
            altered = deepcopy(self.frame)
            altered[key][1] += 1
            with self.assertRaises(ValueError):
                summarize(self.rows(altered), 'passive245', 500)

    def test_full_virtual_sequence(self):
        from preview245 import run
        try:
            with patch('servo.request', side_effect=AssertionError('unexpected serial request')):
                report = run()
        except ModuleNotFoundError as exc:
            if exc.name in ('cv2','numpy','rknnlite'):
                self.skipTest(str(exc))
            raise
        self.assertEqual(report['measured_origin'],OBSERVED)
        for key in ('absent','followed'):
            state = report[key]['startup']
            self.assertLess(state['raised_s'], state['first_light_s'])
            self.assertLess(state['first_light_s'], state['desk_held_s'])
            self.assertEqual(report[key]['final'],DESK)
