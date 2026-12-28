import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from follow_metrics4 import inclusive_pauses, tracking_ripple


class TrackingRippleTest(unittest.TestCase):
    def measure(self, stages, scorer=tracking_ripple):
        with TemporaryDirectory() as directory:
            path = Path(directory) / 'trace.jsonl'
            with path.open('w') as out:
                for t, stage in stages:
                    q = [round(50*t)]*5
                    row = dict(at=t, stage=stage, data=dict(ticks=q, goals=q))
                    out.write(json.dumps(row) + '\n')
            return scorer(path)

    def test_review_gap_includes_the_initial_blocking_read(self):
        samples = [(0., 'notice')] + [(2+i*.02, 'notice') for i in range(21)]
        result = self.measure(samples + [(2.50,'recheck'), (2.70,'notice'), (2.72,'gesture')])
        self.assertEqual(result['review_gaps'], dict(count=1,max_ms=300,total_s=.3,incomplete=False))
        for axis in ('base','wrist'):
            self.assertEqual(result[axis],dict(rms_error=0.,overspeed_p90=0.))

    def test_interrupted_review_is_not_reported_as_a_completed_gap(self):
        result = self.measure([(0.,'recheck'), (1.,'notice'), (2.,'recheck'), (2.5,'stopped')])
        self.assertEqual(result['review_gaps'], dict(count=0,max_ms=0,total_s=0.,incomplete=True))

    def test_global_hold_counts_for_each_axis_and_stops_at_end_of_follow(self):
        result=self.measure([(0.,'notice'), (.02,'notice'), (.12,'recheck'),
                             (.17,'recheck'), (.34,'notice'), (.36,'gesture'),
                             (.46,'recheck')],inclusive_pauses)
        for axis in ('base','wrist'):
            self.assertEqual(result[axis],dict(count=1,max_ms=320,total_s=.32))
        self.assertEqual(result['reviews'],[dict(axes=[],ms=320,next_goal_ms=320)])
        self.assertFalse(result['incomplete'])
