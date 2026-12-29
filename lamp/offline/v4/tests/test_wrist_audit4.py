import unittest

from wrist_audit4 import audit, confirmation


def event(at=1.0):
    return dict(id=4, at=at, volts=4.7, state=0,
                full_confirmation=dict(payload=[1]+[0]*21+[52,27]+[0]*7),
                samples=[[t,5.2,27,0,0] for t in (7,34,60)])


def sensor(t, temp):
    return dict(complete=True, at=t, replies=[
        dict(axis=i, raw=[1]+[0]*21+[52,temp if i==4 else 27]+[0]*7)
        for i in range(1,6)])


class WristAuditTest(unittest.TestCase):
    def test_stale_events_are_not_counted_twice(self):
        rows=[dict(stage='notice', at=t, data=dict(last_anomaly=event(when)))
              for t,when in ((1,1),(1.01,1),(1.07,1.065))]
        self.assertEqual(audit(rows)[1], {'higher_on_rereads':2})

    def test_another_low_is_preserved(self):
        ev=event()
        ev['full_confirmation']['payload'][22]=47
        ev['samples']=[]
        self.assertEqual(confirmation(ev), 'low_again_full')
        ev=event()
        ev['samples'][1][1]=4.8
        self.assertEqual(confirmation(ev), 'low_again_short')
        self.assertEqual(confirmation(dict(event(), samples=[])), 'missing_short')
        self.assertEqual(confirmation(dict(event(), full_confirmation=None)), 'missing_full')

    def test_stop_requires_bracketing_scans_and_same_axis(self):
        interrupted=dict(prior_scan=sensor(1,27), tick_scan=sensor(1.021,40))
        rows=[dict(stage='tracking_interrupted', at=1.025, data=interrupted),
              dict(stage='final_readback', at=1.065, data=dict(temps=[27]*5,volts=[5.2]*5))]
        self.assertEqual(audit(rows)[0]['isolated_high_stop'],1)
        rows[1]['at']=1.23
        self.assertFalse(audit(rows)[0]['isolated_high_stop'])
        rows[1]['at']=1.065
        interrupted['tick_scan']['complete']=False
        self.assertFalse(audit(rows)[0]['isolated_high_stop'])

    def test_separate_spikes_from_persistent_heat_and_sample_gaps(self):
        def peaks(temps, period):
            rows=[dict(stage='notice',at=i*period,data=dict(temps=[v]*5,volts=[5.2]*5))
                  for i,v in enumerate(temps)]
            return audit(rows)[0]['short_temperature_peaks']
        self.assertEqual(peaks((27,33,27),.02),1)
        self.assertEqual(peaks((27,33,33),.02),0)
        self.assertEqual(peaks((27,33,27),.3),0)
