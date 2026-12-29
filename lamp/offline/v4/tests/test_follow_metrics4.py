import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from follow_metrics4 import moving_face_pauses, speed_word_steps, face_sweep_accuracy, short_sweep_tracking_error, short_sweep_planner, loaded_plateaus, inclusive_pauses, reversal_pauses, short_wrist_turns, small_target_response, tracking_ripple, wrist_turns


class TrackingRippleTest(unittest.TestCase):
    def test_reversal_pause_merges_review_but_excludes_unobserved_gap(self):
        with TemporaryDirectory() as directory:
            path=Path(directory)/'turn.jsonl'
            for stage in ('recheck','notice'):
                trace=[(0.,'notice',0,0),(.02,'notice',14,14),(.04,'notice',11,14),
                       (.06,'notice',10,14),(.19,stage,10,13),(.23,'notice',10,12),
                       (.25,'notice',9,11)]
                rows=[dict(at=t,stage=s,data=dict(goals=[q]*5,ticks=[p,0,0,0,0]))
                      for t,s,q,p in trace]
                path.write_text(''.join(json.dumps(r)+'\n' for r in rows))
                result=reversal_pauses(path)
                self.assertEqual(result['base']['response_max_ms'],210)
                self.assertEqual(result['base']['pauses_100ms'],int(stage=='recheck'))
                self.assertEqual(result['base']['longest_ms'],190 if stage=='recheck' else 20)
                self.assertEqual(result['wrist']['unresolved'],1)

    def measure(self, stages, scorer=tracking_ripple):
        with TemporaryDirectory() as directory:
            path = Path(directory) / 'trace.jsonl'
            with path.open('w') as out:
                for t, stage in stages:
                    q = [round(50*t)]*5
                    row = dict(at=t, stage=stage, data=dict(ticks=q, goals=q))
                    out.write(json.dumps(row) + '\n')
            return scorer(path)

    def test_sweep_tracking_error_preserves_lag_and_removes_constant_pose_offset(self):
        stages=[(0.,'notice')]+[(20.+i*.02,'notice') for i in range(11)]
        with TemporaryDirectory() as directory:
            p=Path(directory)/'tiny.jsonl'
            for delayed in (False,True):
                rows=[]
                for i,(t,stage) in enumerate(stages):
                    target=min(i,6)
                    actual=105+(min(i,4) if delayed else target)
                    rows.append(dict(at=t,stage=stage,data=dict(short_pitch_goal=target,ticks=[actual]*5)))
                p.write_text(''.join(json.dumps(r)+'\n' for r in rows))
                result=short_sweep_tracking_error(p)
                self.assertAlmostEqual(result['sampled_s'],.20)
                self.assertEqual(result['centered_rms_ticks']>0.,delayed)

    def test_moving_face_distinguishes_stationary_bearing_and_rechecks(self):
        with TemporaryDirectory() as directory:
            p=Path(directory)/'bearing.jsonl'
            rows=[dict(at=0.,stage='notice',data={})]
            for n in range(40):
                face=dict(stamp=20.+n*.02,pan_ticks=n,pitch_ticks=0)
                d=dict(ticks=[100]*5,tracking_input='generated_moving_face',face_bearing=face)
                rows.append(dict(at=face['stamp'],stage='recheck' if n==20 else 'notice',data=d))
            p.write_text(''.join(json.dumps(r)+'\n' for r in rows))
            result=moving_face_pauses(p)
            self.assertEqual(result['base']['count'],2)
            self.assertLess(result['base']['max_ms'],320)
            self.assertEqual(result['wrist']['count'],0)

    def test_speed_word_score_excludes_launches_reversals_and_held_gaps(self):
        with TemporaryDirectory() as directory:
            p=Path(directory)/'words.jsonl'
            sequence=[('notice',50,10),('notice',49,18),('notice',48,42),
                      ('notice',49,84),('recheck',49,84),('notice',50,100)]
            rows=[dict(at=i*.02,stage=stage,data=dict(issued_speed_words=[[1,q,v]]))
                  for i,(stage,q,v) in enumerate(sequence)]
            p.write_text(''.join(json.dumps(r)+'\n' for r in rows))
            self.assertEqual(speed_word_steps(p)['base'],dict(samples=1,up_20=1,largest_rise=24))

    def test_face_sweep_uses_distinct_camera_frames_and_both_encoder_endpoints(self):
        frames=[(0.,0,50,50),(21.,1,50,48),(21.02,1,50,48),(22.,2,60,63)]
        with TemporaryDirectory() as directory:
            p=Path(directory)/'walk.jsonl'
            rows=[]
            for t,stamp,target,actual in frames:
                bearing=dict(stamp=stamp,pan_ticks=target,pitch_ticks=2*target,measured_ticks=[actual,2*actual])
                rows.append(dict(stage='notice',at=t,data=dict(tracking_input='generated_moving_face',face_bearing=bearing)))
            p.write_text(''.join(json.dumps(row)+'\n' for row in rows))
            result=face_sweep_accuracy(p)
            self.assertEqual(result['base'],dict(frames=2,rms_ticks=2.55,target_span=10,
                                                 encoder_span=15,beyond_low=2,beyond_high=3))
            self.assertEqual(result['wrist']['encoder_span'],30)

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
            self.assertEqual(result[axis],dict(count=1,max_ms=320,total_s=.32,with_review=1))
        self.assertEqual(result['reviews'],[dict(axes=[],ms=320,next_goal_ms=320)])
        self.assertFalse(result['incomplete'])

    def test_wrist_turn_includes_review_and_reports_unfinished_reversal(self):
        # The first three counts of actual reverse travel span a voltage hold.
        samples=[(0,'notice',100,99),(.1,'notice',120,116),(.2,'notice',117,118),
                 (.3,'recheck',117,118),(.5,'notice',110,115),(.6,'notice',95,97),
                 (.7,'notice',98,96),(.8,'gesture',100,102)]
        with TemporaryDirectory() as directory:
            path=Path(directory)/'trace.jsonl'
            with path.open('w') as out:
                for t,stage,q,pos in samples:
                    out.write(json.dumps(dict(at=t,stage=stage,data=dict(goals=[q]*5,ticks=[pos]*5)))+'\n')
            self.assertEqual(wrist_turns(path),dict(count=1,unresolved=1,median_ms=300,max_ms=300))

    def test_loaded_plateau_excludes_wait_before_reference_and_gaps(self):
        with TemporaryDirectory() as directory:
            path=Path(directory)/'shaft.jsonl'
            with path.open('w') as out:
                for n in range(38):
                    q=min(110,100+max(0,n-10))
                    pos=100 if n<21 else 106
                    stage='recheck' if 24<=n<=26 else 'notice'
                    d=dict(ticks=[pos]*5,goals=[q]*5,feedback=[[q]]*5)
                    out.write(json.dumps(dict(at=.02*n,stage=stage,data=d))+'\n')
            result=loaded_plateaus(path)
            for value in result.values():
                self.assertEqual(value,dict(count=1,max_ms=200,max_release_ticks=6))

    def test_small_motion_clock_counts_planner_rest_only_under_stimulus(self):
        with TemporaryDirectory() as directory:
            path=Path(directory)/'slow.jsonl'
            with path.open('w') as out:
                for n in range(51):
                    t=n*.02
                    d=dict(short_pitch_goal=3*t,pitch_motion=dict(path_speed=0. if n<26 else 3.))
                    out.write(json.dumps(dict(at=t,stage='notice',data=d))+'\n')
            values=short_sweep_planner(path)
            self.assertAlmostEqual(values['target_moving_s'],.88,delta=.021)
            self.assertAlmostEqual(values['planner_at_rest_s'],.38,delta=.021)

    def test_short_turn_counts_unanswered_small_command(self):
        samples=[(0,100,100),(.1,115,115),(.2,112,114),(.3,106,113),
                 (.4,109,113),(.5,114,117)]
        with TemporaryDirectory() as directory:
            path=Path(directory)/'short.jsonl'
            with path.open('w') as out:
                for t,q,pos in samples:
                    out.write(json.dumps(dict(at=t,stage='notice',data=dict(goals=[q]*5,ticks=[pos]*5)))+'\n')
            self.assertEqual(short_wrist_turns(path),[(9,None),(8,100)])

    def test_small_target_score_excludes_expression_and_includes_review(self):
        samples=[('notice',8,100,None), ('recheck',1,99,None), ('notice',-8,85,None),
                 ('notice',0,89,'hello'), ('notice',8,124,None), ('notice',-8,125,None)]
        with TemporaryDirectory() as directory:
            path=Path(directory)/'probe.jsonl'
            with path.open('w') as out:
                for stage,signal,pos,cue in samples:
                    out.write(json.dumps(dict(stage=stage,data=dict(short_pitch_goal=signal,
                              ticks=[pos]*5,head_cue=cue)))+'\n')
            self.assertEqual(small_target_response(path),[15,-1])
