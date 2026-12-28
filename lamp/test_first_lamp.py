"""Run on Linux with python3 -m unittest test_first_lamp. Never opens a device."""
from contextlib import contextmanager
from unittest import TestCase
from unittest.mock import Mock, patch
import first_lamp as app


class FirstLampTest(TestCase):
    def setUp(self):
        self.p = dict(desk=[2000]*5,via=[2000,2100,2100,2150,2000],
                      look=[2000,2200,2300,2400,2000],left=[2100,2200,2300,2400,2000],
                      right=[1900,2200,2300,2400,2000])

    def test_path_continuity(self):
        for keys in [('desk','via','look'),('look','via','desk')]:
            pts=[self.p[k] for k in keys]
            path=app.PathMotion(pts,42)
            prev=path.sample(0)
            self.assertEqual(prev,pts[0])
            for i in range(int(path.duration/.02)+3):
                q=path.sample(i*.02)
                self.assertLessEqual(max(abs(a-b) for a,b in zip(q,prev)),1)
                prev=q
            self.assertEqual(prev,pts[-1])

    def test_rejects_reversed_center_and_changed_wrist(self):
        for values in ([2050,2200,2300,2400,2000],[1900,2200,2500,2400,2000]):
            with self.assertRaises(RuntimeError):app.validate(dict(self.p,right=values))

    def test_both_camera_outcomes_return_to_desk(self):
        for person in (True,False):
            arm=Mock(goal=self.p['look'][:])
            def travel(points,speed=42,detect=None):
                if detect:
                    for _ in range(4):
                        if detect():return True
                arm.goal=points[-1]
                return False
            arm.travel.side_effect=travel
            ticks=iter(i*.10 for i in range(4000))
            camera=Mock()
            camera.observation.side_effect=lambda:(next(ticks),.55 if person else None)
            levels=[]
            @contextmanager
            def light():yield levels.append
            with patch.object(app,'Drive',return_value=arm),patch.object(app,'Camera',return_value=camera), patch.object(app,'light',light),patch.object(app.time,'sleep'),patch.object(app.time,'monotonic',side_effect=lambda:next(ticks)):
                app.demo(None,self.p)
            self.assertEqual(arm.write.called,person)
            self.assertEqual(arm.arrived.call_args.args[0],self.p['desk'])
            self.assertEqual(levels[-1],15)
            camera.stop.set.assert_called_once()
