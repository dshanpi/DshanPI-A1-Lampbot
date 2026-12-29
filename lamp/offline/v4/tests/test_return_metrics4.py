import unittest

from return_metrics4 import holds, measure


class ReturnMetricsTest(unittest.TestCase):
    def test_only_count_time_at_the_same_encoder(self):
        samples = [dict(at=t, data=dict(ticks=[0,0,e,0,0]))
                   for t,e in [(0,2154),(.15,2154),(.25,2154),(.35,2148),(.45,2148)]]
        self.assertEqual(holds(samples),dict(max_ms=250, total_200ms=250))

    def test_separate_recovery_and_incomplete_runs(self):
        desk = dict(ticks=[2080,1744,2044,3171,2592],raw_goals=[2080,1744,2006,3171,2592],
                    torque_on=[1]*5)
        rows = [dict(stage=s,data=desk) for s in ('return_resume','desk_verified','final_readback')]
        self.assertFalse(measure(rows)['completed_return'])
        self.assertTrue(measure(rows)['return_only'])
        rows[0]['stage'] = 'return_entry'
        self.assertFalse(measure(rows)['completed_return'])
        rows.append(dict(stage='stopped',data=dict(reason='elbow failed to break away')))
        self.assertEqual(measure(rows)['result'],'stopped')

    def test_recovery_reports_stuck_shaft_without_passing_demo(self):
        desk=dict(ticks=[2080,1744,2044,3171,2592],raw_goals=[2080,1744,2006,3171,2592],
                  torque_on=[1]*5,volts=[5.2]*5,temps=[29]*5,feedback=[[0]*6]*5,load=[0]*5)
        rows=[dict(stage='return_resume',data=desk),
              dict(stage='coordinated',data=desk,at=-4.),
              dict(stage='return_elbow_acceleration',data={})]
        frames=[(0.,2170,2655,2160,88)]
        frames.extend((.50+.507*i/25,2130,2800+2*i,2092-round(14*i/25),308+round(116*i/25))
                      for i in range(26))
        for t,e,w,q,drive in frames:
            d=dict(desk,ticks=[2217,1500,e,w,2592],raw_goals=[2217,1485,q,2655,2592],
                   feedback=[[q,0,0,0,0,0]]*5,load=[0,0,drive,0,0])
            rows.append(dict(stage='coordinated',at=t,data=d))
        rows.append(dict(stage='coordinated',at=5.,data=desk))
        rows.extend(dict(stage=s,data=desk) for s in ('desk_verified','final_readback'))
        m=measure(rows)
        self.assertTrue(m['return_only'])
        self.assertFalse(m['completed_return'])
        self.assertEqual(m['duration_s'],5.)
        self.assertEqual(m['longest_travel_hold'],dict(tick=2130,duration_ms=507,samples=26,
                         reference=[2092,2078],goal=[2092,2078],load=[308,424]))
        self.assertFalse(measure(rows[2:])['completed_return'])
        direct=[rows[0],dict(stage='return_resume_check',data=desk)]+rows[3:]
        result=measure(direct)
        self.assertEqual(result['duration_s'],5.)
        self.assertTrue(result['return_only'])
        self.assertFalse(result['completed_return'])
