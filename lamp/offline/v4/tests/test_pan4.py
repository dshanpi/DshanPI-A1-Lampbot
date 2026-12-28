"""Synthetic position feedback only. No device access."""
import math
import unittest
from types import SimpleNamespace

from pan4 import GAIN, PanFollow, TravelPan, WalkingPan, WalkingTravelPan, LEFT, RIGHT, MAX_A, MAX_J, MAX_V


class TestPan(unittest.TestCase):
    def test_reference_keeps_advancing_when_shaft_catches_up(self):
        for direction in (1,-1):
            a=SimpleNamespace(goal=[2100],pos=[2100],feedback=[[2100]],hold=False)
            filt=WalkingTravelPan()
            filt.assist=True
            filt.lead_limit=9.
            consecutive=0
            for i in range(25):
                old=a.goal[0]
                path=2100+direction*.9*i
                if i>=10:
                    a.pos[0]=old
                q=filt.step(a,1.+i*.02,path)
                a.goal[0]=a.feedback[0][0]=q
                consecutive=consecutive+1 if q==old else 0
                self.assertLessEqual(consecutive,2)

    def test_still_shaft_gets_bounded_lead_on_both_sides(self):
        for direction in (1,-1):
            a=SimpleNamespace(goal=[2100],pos=[2100],feedback=[[2100]],hold=False)
            filt=WalkingTravelPan()
            filt.assist=True
            filt.lead_limit=9.
            for tick in range(8):
                path=2100.+direction*.60*tick
                old=a.goal[0]
                target=filt.step(a,1.+.02*tick,path)
                self.assertTrue(0 <= direction*(target-old) <= 3)
                self.assertLessEqual(abs(target-path),9.5)
                a.goal[0]=a.feedback[0][0]=target
            self.assertGreaterEqual(direction*(target-2100),8)
            self.assertEqual(filt.step(a,1.16,path),target)

    def test_walking_pan_continues_across_crawl_speed_without_countersteps(self):
        a = SimpleNamespace(goal=[2100], pos=[2100], feedback=[[2100]], hold=False)
        filt = WalkingTravelPan()
        path = 2100.
        tick = 0
        for direction in (1, -1):
            for speed in (4, 12, 18, 19, 24, 60, 100, 24, 18, 12, 0):
                for _ in range(15):
                    old = a.goal[0]
                    path += .02*direction*speed
                    q = filt.step(a, 1.+tick*.02, path)
                    self.assertTrue(0 <= direction*(q-old) <= 3)
                    if speed == 0:
                        self.assertEqual(q, old)
                    self.assertLessEqual(abs(path-q), 5.5)
                    a.pos[0] = a.feedback[0][0] = a.goal[0] = q
                    tick += 1

    def test_walking_observer_filters_pixel_jitter_and_resets_after_loss(self):
        f = WalkingPan()
        landmark = ('nose', 270)
        for i in range(60):
            t = 1. + .06*i
            bearing = 2100 + 4*i
            pan = bearing + round(8*math.sin(.15*i))
            jitter = 2 if i % 2 else -2
            f.record(t, pan)
            f.see(t, t, (landmark, GAIN*(pan-bearing) + jitter))
            if i > 12:
                self.assertAlmostEqual(f.world_rate, 4/.06, delta=8.)
        f.see(t+.02, t, (landmark, -200.))
        self.assertAlmostEqual(f.world_rate, 4/.06, delta=8.)
        f.record(t+.6, pan)
        f.see(t+.6, t+.6, (landmark, 0.))
        self.assertEqual(f.world_rate, 0.)
        self.assertEqual(f.world, pan)

    def test_low_speed_missing_frame_brakes_without_reversing(self):
        a=SimpleNamespace(goal=[2100],pos=[2100],feedback=[[2100]],hold=False,pan_acc=2)
        follow=PanFollow()
        follow.record(1.,2100)
        follow.see(1.,1.,(('shoulders',270),-20))
        follow.last=1.02
        follow.velocity=22.
        follow.acceleration=10.
        follow.missed(1.02,1.01)
        follow.drive(a,1.04)
        self.assertEqual(follow.brake,'gap')
        self.assertTrue(0<follow.velocity<=22.)
        self.assertEqual(follow.stamp,1.)

    def test_walking_pan_slows_on_one_missing_frame_then_stops_on_sustained_loss(self):
        a=SimpleNamespace(goal=[2100],pos=[2100],feedback=[[2100]],hold=False,pan_acc=2)
        follow=WalkingPan()
        follow.record(1.,2100)
        follow.see(1.,1.,(('nose',270),-20))
        follow.last=1.02
        follow.velocity=55.
        follow.missed(1.04,1.03)
        follow.drive(a,1.04)
        self.assertEqual(follow.brake,'gap')
        self.assertLessEqual(follow.velocity,55.)
        for i in range(3,24):
            t=1.+.02*i
            follow.drive(a,t)
        self.assertEqual(follow.velocity,0.)
        self.assertEqual(follow.stamp,1.)

    def test_pan_filter_never_reverses_to_compensate_at_cruise(self):
        for direction in (-1,1):
            a=SimpleNamespace(goal=[2100],pos=[2100],feedback=[[2100]],hold=False)
            damper=TravelPan()
            for i in range(60):
                previous=a.goal[0]
                a.pos[0]=previous+(2 if i%5==0 else -2)
                a.feedback[0][0]=previous
                q=damper.step(a,1+i*.02,2100+i*.48*direction)
                self.assertIn(direction*(q-previous),(0,1,2))
                self.assertLessEqual(abs(q-(2100+i*.48*direction)),6.5)
                a.goal[0]=q

    def test_reverse_crawl_preserves_float_path_and_parks_on_loss(self):
        # Even a lagging encoder cannot push the goal far enough from the
        # fractional path to trigger a rebase in the online follower.
        for bias in (-6,0,6):
            a=SimpleNamespace(goal=[2100],pos=[2100],feedback=[[2100]],hold=False)
            filt=TravelPan()
            for tick in range(150):
                path=2100-tick*.24
                a.pos[0]=round(path)+bias
                a.feedback[0][0]=a.goal[0]
                goal=filt.step(a,1+tick*.02,path)
                self.assertLessEqual(abs(goal-a.goal[0]),2)
                self.assertLessEqual(abs(goal-path),6)
                a.goal[0]=goal
            for tick in range(150,180):
                self.assertEqual(filt.step(a,1+tick*.02,path),a.goal[0])

    def trace(self, start=2080, direction=1, damping=False, mode='edge', seconds=7):
        a = SimpleNamespace(goal=[start], pos=[start], feedback=[[start]],
                            hold=False, pan_acc=20 if damping else 0)
        f = PanFollow()
        rows = []
        for k in range(round(seconds * 50) + 1):
            t = k * .02
            a.pos[0] = a.feedback[0][0] = a.goal[0]
            f.record(t, a.pos[0])
            if k % 3 == 0:
                pair = (('shoulders', 270), -100 * direction)
                if k > 120 and mode == 'silent':
                    pass
                elif k > 120 and (mode == 'invalid' or mode == 'gap' and k < 132):
                    f.see(t, t - .05, None)
                else:
                    f.see(t, t - .05, pair)
            remaining = seconds - t if mode == 'timeout' else math.inf
            q = f.drive(a, t, remaining=remaining)
            self.assertLessEqual(abs(q - a.goal[0]), 3)
            self.assertTrue(RIGHT <= q <= LEFT)
            self.assertLessEqual(abs(f.velocity), MAX_V)
            a.goal[0] = q
            rows.append((q, direction * f.velocity, f.acceleration, f.brake))
        return rows

    def assert_planned(self, rows):
        for before, after in zip(rows, rows[1:]):
            self.assertLessEqual(abs(after[1] - before[1]), MAX_A * .02 + 1e-8)
            self.assertLessEqual(abs(after[2] - before[2]), MAX_J * .02 + 1e-8)

    def test_stop_at_both_edges(self):
        for damping in (False, True):
            for edge, d in ((LEFT, 1), (RIGHT, -1)):
                with self.subTest(edge=edge, damping=damping):
                    rows = self.trace(edge - d * 103, d, damping)
                    self.assertGreater(max(r[1] for r in rows), 65.)
                    self.assert_planned(rows)
                    self.assertTrue(0 < d * (edge - rows[-1][0]) <= 3)
                    self.assertLess(abs(rows[-1][1]), .1)
                    self.assertEqual(len(set(r[0] for r in rows[-50:])), 1)

    def test_can_turn_away_from_boundary(self):
        for edge, d in ((LEFT, -1), (RIGHT, 1)):
            rows = self.trace(edge, d, seconds=2)
            self.assertGreater(d * (rows[-1][0] - edge), 60)

    def test_timeout_while_target_moving(self):
        rows = self.trace(mode='timeout', seconds=4)
        self.assert_planned(rows)
        self.assertGreater(rows[120][1], 65.)
        self.assertLess(abs(rows[-1][1]), .2)
        self.assertEqual(rows[-1][3], 'timeout')

    def test_loss_and_freeze(self):
        # Last good observation at 2.40 s was captured at 2.35 s. Subsequent
        # invalid frames may not extend the 2.77 s hard cutoff.
        for mode in ('invalid', 'silent'):
            for d in (-1, 1):
                with self.subTest(mode=mode, direction=d):
                    rows = self.trace(direction=d, damping=True, mode=mode, seconds=3.5)
                    speed = [r[1] for r in rows[120:140]]
                    self.assertGreater(speed[0], 65.)
                    self.assertLess(speed[7], 65.)
                    self.assertLess(max(abs(x - y) for x, y in zip(speed, speed[1:])), 9.)
                    self.assertEqual(speed[-1], 0.)
                    self.assertEqual(len(set(r[0] for r in rows[138:])), 1)

    def test_reacquire_before_timeout(self):
        rows = self.trace(mode='gap', seconds=4)
        self.assertLess(rows[130][1], 40.)
        self.assertTrue(all(r[1] > 0 for r in rows[120:]))
        self.assertGreater(rows[-1][1], 65.)

    def test_guard_and_reordering(self):
        f = PanFollow()
        a = SimpleNamespace(goal=[2100], pos=[2100], feedback=[[2100]])
        pair = (('shoulders', 270), -100)
        for k in range(90):
            t = k * .02
            f.record(t, a.pos[0])
            f.see(t, t - .05, pair)
            a.pos[0] = a.feedback[0][0] = a.goal[0] = f.drive(a, t)
        f.missed(t + .02, t - .02)
        f.see(t + .02, t - .03, pair)
        self.assertAlmostEqual(f.stamp, t - .05)
        a.feedback[0][0] += 13
        self.assertEqual(f.drive(a, t + .02), a.goal[0])
        self.assertEqual(f.velocity, 0.)
        self.assertEqual(f.drive(a, t + .50), a.goal[0])
        self.assertIsNone(f.last)


if __name__ == '__main__':
    unittest.main()
