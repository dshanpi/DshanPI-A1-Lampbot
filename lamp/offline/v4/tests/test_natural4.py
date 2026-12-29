import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
from types import SimpleNamespace
from contact_preview4 import REST, ORDER, CONTACT, Takeup
from natural_report4 import audit
import natural4

class TakeupTest(unittest.TestCase):
    def test_offline_entry_and_outcomes(self):
        from natural_preview4 import preview
        from trajectory4 import DESK
        result = preview()
        self.assertEqual(result['ideal_inward_steps'], 75)
        for key, outcome in [('absent','no_person'),('followed','followed')]:
            show = result[key]
            self.assertEqual(show['final'], DESK)
            self.assertEqual(show['show_outcome'], outcome)
            self.assertEqual([p for _,p in show['events'][:2]], ['rise','waking'])
            self.assertLessEqual(max(show['max_delta']), 3)

    def setUp(self):
        self.time = 0.
        self.limits = [1000]*5
        self.q = [0]*5
        self.sent = []
        self.n = 0

    def write(self, i, address, data):
        self.assertIn(i, ORDER)
        self.assertGreaterEqual(self.n, 500)
        self.assertGreaterEqual(self.time, 60.)
        if address == 48:
            self.assertEqual(data, bytes((25,0)))
            self.limits[i-1] = 25
        else:
            self.assertEqual(address, 41)
            self.assertEqual(data[:1]+data[3:], bytes((2,0,0,16,0)))
            q = int.from_bytes(data[1:3], 'little')
            self.assertEqual(q, CONTACT[i-1])
            self.q[i-1] = q
        self.sent.append((i,address))

    def capture(self):
        self.n += 1
        wrist = {'4':[52,27,0,0,0], '5':[52,27,0,0,0]}
        return dict(before=wrist,after=wrist.copy(),
                    raw_goals=self.q[:], ticks=list(REST), load=[0]*5, volts=[5.2]*5,
                    locked=[1]*5, torque_on=[int(bool(v)) for v in self.q], temps=[27]*5,
                    actual_caps=self.limits[:],
                    feedback=[[q or p,0,0,0,0,0] for q,p in zip(self.q,REST)])

    def run_stage(self, change=lambda h:None):
        def sleep(dt):
            self.time += dt
        def read():
            h = self.capture()
            change(h)
            return h
        clock = SimpleNamespace(monotonic=lambda:self.time, sleep=sleep)
        return Takeup(clock, read, self.write).run()

    def test_order_and_cap(self):
        h = self.run_stage()
        self.assertEqual(h['raw_goals'], [2068,1066,3154,2812,2587])
        self.assertEqual(self.sent, [(i,r) for i in ORDER for r in (48,41)])

    def test_changed_origin(self):
        def drift(h):
            if self.n == 492:h['ticks'][3] += 1
        with self.assertRaises(RuntimeError):self.run_stage(drift)
        self.assertFalse(self.sent)

    def test_short_read_invalid_even_if_full_scan_healthy(self):
        def bad(h):
            if self.n==450:h['after']['5']=[43,27,0,0,0]
        with self.assertRaisesRegex(RuntimeError, 'independent wrist'):
            self.run_stage(bad)
        self.assertFalse(self.sent)

    def test_fault_stops_before_elbow(self):
        def alarm(h):
            if self.q[3]:h['feedback'][3][4] = 1
        with self.assertRaises(RuntimeError):self.run_stage(alarm)
        self.assertEqual(self.sent[-1], (4,41))

    def test_full_frame_dip_stops_even_with_two_good_short_reads(self):
        def dip(h):
            if self.n == 60:
                h['volts'][4] = 4.6
        with self.assertRaises(RuntimeError):
            self.run_stage(dip)
        self.assertFalse(self.sent)


class PassiveTest(unittest.TestCase):
    def setUp(self):
        from contextlib import nullcontext
        import start4
        self.req = {'cmd': 'pause', 'seq': 1}
        self.state = dict(phase='pause', seq=1, controller='cold-observer4')
        self.data = dict(ticks=list(REST), raw_goals=[0]*5, load=[0]*5, volts=[5.2]*5,
                         locked=[1]*5, torque_on=[0]*5, temps=[27]*5, actual_caps=[1000]*5,
                         wrist5_payload=(bytes(22)+bytes([52, 27])+bytes(7)).hex(),
                         feedback=[[p,0,0,0,0,0] for p in REST])
        self.temp = TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.file = Path(self.temp.name)/'record.jsonl'
        for name, kw in [
                ('natural4.identify', {}),
                ('natural4.bus', dict(return_value=nullcontext(None))),
                ('natural4.sample', dict(side_effect=lambda *a, **kw: self.data.copy())),
                ('natural4.load', dict(side_effect=lambda f: self.req if f == start4.REQUEST else self.state)),
                ('natural4.time.sleep', {}),
                ('boot4.available', {}),
                ('natural4.read_exact', dict(side_effect=self.short)),
                ('natural4.independent', dict(return_value=[[5.2,27,0,0]]*3))]:
            mock = patch(name, **kw)
            mock.start()
            self.addCleanup(mock.stop)
        self.n = 0

    def short(self, fd, i, address, count):
        self.assertEqual((i, address, count), ((4,5,5,4)[self.n%4], 62, 5))
        self.n += 1
        return [43 if self.n == 2 else 52, 31 if self.n == 4 else 27, 0, 0, 0]

    def test_evidence_roundtrip(self):
        natural4.record(self.file)
        rows = list(map(json.loads, self.file.read_text().splitlines()))
        result, events, jumps = audit(rows)
        self.assertEqual(result['below_5V'], {'4': 0, '5': 1})
        self.assertEqual(result['triplets_recovered'], 1)
        self.assertEqual(events[0][3:6], (4.3, 5.2, 5.2))
        self.assertEqual(jumps[0][3:], (27, 27, 31))
        with self.assertRaises(ValueError):
            audit(rows[:-1])
        rows[0]['data']['rereads']['5'].pop()
        with self.assertRaises(ValueError):
            audit(rows)
        with self.assertRaises(FileExistsError):
            natural4.record(self.file)

    def test_no_torque_or_motion_accepted(self):
        self.data['torque_on'][2] = 1
        with self.assertRaises(RuntimeError):
            natural4.record(self.file)
        self.assertEqual(self.n, 0)

    def test_refuses_other_controller(self):
        self.req['cmd'] = 'show4'
        with self.assertRaises(RuntimeError):
            natural4.record(self.file)
        self.assertFalse(self.file.exists())
