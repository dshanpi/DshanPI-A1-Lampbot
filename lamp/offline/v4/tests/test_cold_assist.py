"""Replay archived five-servo replies against an in-memory write register."""
import json
import unittest
from contextlib import ExitStack
from copy import deepcopy
from pathlib import Path
from unittest.mock import patch

import assist4, climb4, cold4, fold_assist4, raised4, unweight4
from jog_test import pack
from servo import word


def archived_replies():
    replies = {}
    sequence = []
    # An installed board can contain additional trials and unsanitized copies.
    # Replay each original stage exactly once in acquisition order.
    stages = (
        'inward-1798274908619018710-data',
        'relief-1798275197329525805',
        'climb-1798275322343400606',
        'climb-1798275535280050068',
        'climb-1798275729882150358',
        'unweight-1798275932203229082',
        'raised-1798276079728920372',
    )
    for name in stages:
        path = Path('records') / (name + '.jsonl')
        for h in map(json.loads,path.read_text().splitlines()):
            if 'raw_goals' not in h or (name.startswith('raised-') and h['phase']!='validate'):
                continue
            key = tuple(h['raw_goals']), tuple(h['actual_caps']), tuple(h['torque_on'])
            if not sequence or sequence[-1]!=key:
                sequence.append(key)
            if min(h['volts'])<5:
                continue
            error = sum(abs(r[0]-q) for r,q in zip(h['feedback'],h['goals']))
            moving = sum(bool(r[1] or r[5]) for r in h['feedback'])
            rank = (-error,-moving)
            if key not in replies or rank>=replies[key][0]:
                replies[key] = rank,h
    return {key:h for key,(_,h) in replies.items()},sequence


class ColdAssist(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.replies,cls.measured_states = archived_replies()

    def setUp(self):
        self.now = 0.
        self.raw = [0]*5
        self.torque = [0]*5
        self.caps = [1000]*5
        self.writes = []
        self.register_states = []
        self.phases = []
        self.climb_times = []
        self.fault = ''
        self.trip = False

    def sample(self, fd):
        key = tuple(self.raw), tuple(self.caps), tuple(self.torque)
        h = deepcopy(self.replies[key])
        if self.fault=='climb_voltage' and self.raw==climb4.MID:
            self.trip=True
            h['volts'][4]=4.3
        if self.fault in ('voltage','load','wrist') and self.raw==[2050,1050,3116,2768,2626]:
            self.trip = True
            if self.fault=='voltage':h['volts'][4]=4.3
            if self.fault=='load':h['load'][2]=260
            if self.fault=='wrist':h['ticks'][3]+=12
        return h

    def write(self, arm, axis, reg, data):
        self.assertIn(axis,(1,2,3,4,5))
        self.assertFalse(self.trip,'write after fault')
        k=axis-1
        if reg==41:
            self.assertEqual(data[0],2)
            self.assertEqual(word(data[3:5]),0)
            self.assertIn(word(data[5:7]),(16,18,24))
            self.raw[k] = word(data[1:3])
            self.torque[k]=1
        else:
            self.assertEqual(reg,48)
            self.caps[k] = word(data)
        # Every post-write target/cap/torque tuple occurred in a physical trace.
        state = tuple(self.raw),tuple(self.caps),tuple(self.torque)
        self.assertIn(state,self.replies)
        self.register_states.append(state)
        self.writes.append((axis,reg,tuple(self.raw)))

    def read(self, fd, axis, address, size):
        self.assertIn(axis,(1,2,3,4,5))
        k=axis-1
        h=self.sample(fd)
        if (address,size)==(56,2):return pack(h['ticks'][k])
        self.assertEqual((address,size),(40,31))
        d=bytearray(31)
        d[0]=self.torque[k]
        d[2:4]=pack(self.raw[k])
        d[8:10]=pack(self.caps[k])
        d[15]=h['locked'][k]
        d[16:18]=pack(h['ticks'][k])
        ref,speed,load,current,error,moving=h['feedback'][k]
        d[18:20],d[20:22],d[27:29],d[29:31]=map(pack,(speed,load,ref,current))
        d[22:24]=bytes((round(10*h['volts'][k]),h['temps'][k]))
        d[25:27]=bytes((error,moving))
        return bytes(d)

    def sleep(self,dt):
        self.now+=dt
        self.assertLess(self.now,440.)

    def run_arm(self):
        modules = (cold4,assist4,climb4,unweight4,raised4)
        def cancel():
            if self.fault=='cancel' and self.raw==climb4.MID:
                self.trip=True
                raise RuntimeError('cancelled')
        def publish(h,phase):
            self.phases.append(phase)
            if phase=='lift_clear':
                self.climb_times.append(self.now)
        with ExitStack() as stack:
            for module in modules:
                stack.enter_context(patch.object(module,'identify'))
                stack.enter_context(patch.object(module,'sample',self.sample))
            stack.enter_context(patch.object(assist4,'independent',return_value=[[5.2,25,0,0]]*3))
            stack.enter_context(patch.object(climb4,'independent',return_value=[[5.2,25,0,0]]*3))
            stack.enter_context(patch.object(cold4,'read_exact',self.read))
            stack.enter_context(patch('lamp_arm.read',self.read))
            stack.enter_context(patch('lamp_arm.Arm.put',lambda arm,i,r,d:self.write(arm,i,r,d)))
            stack.enter_context(patch('time.monotonic',lambda:self.now))
            stack.enter_context(patch('time.sleep',self.sleep))
            arm=cold4.Cold(None,cancel,publish)
            arm.approach()
            return arm

    def test_archived_segment_chain(self):
        arm=self.run_arm()
        self.assertTrue(arm.stock_verified and arm.inward_complete and arm.shoulder_clear)
        self.assertEqual(arm.goal,raised4.END)
        self.assertEqual(self.caps,[1000]*5)
        self.assertEqual(self.torque,[1]*5)
        self.assertEqual(arm.pos,[2050,1137,3101,2769,2625])
        self.assertEqual(min(q[2] for i,r,q in self.writes if i==3 and r==41),3086)
        self.assertEqual(self.register_states,self.measured_states[1:])
        self.assertLess(self.climb_times[-1]-self.climb_times[0],11.)
        self.assertEqual(self.phases.count('lift_clear'),len(self.climb_times))
        self.assertEqual(self.phases[self.phases.index('lift_clear'):][:len(self.climb_times)],
                         ['lift_clear']*len(self.climb_times))

    def test_wrong_start_geometry(self):
        h=deepcopy(self.replies[tuple(assist4.START),tuple(assist4.CAP),(1,)*5])
        self.assertTrue(fold_assist4.measured_entry(h))
        for key,k,offset in [('ticks',2,-25),('goals',4,1)]:
            wrong=deepcopy(h)
            wrong[key][k]+=offset
            self.assertFalse(fold_assist4.measured_entry(wrong))
        for key,value in (('actual_caps',1000),('torque_on',0),('locked',0),('raw_goals',2881)):
            wrong=deepcopy(h)
            wrong[key][2]=value
            with self.assertRaises(RuntimeError):
                fold_assist4.measured_entry(wrong)
        for key,k,value in (('ticks',3,2773),('ticks',1,1040),('load',1,48),('load',2,252)):
            wrong=deepcopy(h)
            wrong[key][k]=value
            with self.assertRaises(RuntimeError):
                fold_assist4.measured_entry(wrong)
        held=json.loads(Path('records/held-latest.json').read_text())['joint']
        self.assertFalse(fold_assist4.measured_entry(held))

    def test_all_recorded_quiet_entry_frames(self):
        files=('inward-1798274908619018710-data','relief-1798275111120474997','relief-1798275197329525805')
        geometries=set()
        for name in files:
            rows=map(json.loads,(Path('records')/(name+'.jsonl')).read_text().splitlines())
            quiet=[h for h in rows if h['goals']==assist4.START and min(h['volts'])>=5 and
                   all(r[0]==q and not r[1] and not r[5] for r,q in zip(h['feedback'],assist4.START))]
            self.assertGreater(len(quiet),25)
            self.assertTrue(all(fold_assist4.measured_entry(h) for h in quiet))
            geometries.update((tuple(h['ticks']),tuple(h['load'])) for h in quiet)
        self.assertIn(((2050,1036,3145,2769,2624),(0,0,240,0,24)),geometries)
        self.assertGreaterEqual(len(geometries),3)

    def test_assist_stops_on_feedback_fault(self):
        for fault in ('load','voltage','wrist'):
            with self.subTest(fault=fault):
                self.setUp()
                self.fault=fault
                with self.assertRaises(RuntimeError):
                    self.run_arm()
                self.assertTrue(self.trip)
                self.assertEqual(self.raw,[2050,1050,3116,2768,2626])
                self.assertEqual(self.caps,assist4.CAP)
                self.assertEqual(self.torque,[1]*5)

    def test_cancel_at_segment_boundary(self):
        self.fault='cancel'
        with self.assertRaisesRegex(RuntimeError,'cancelled'):
            self.run_arm()
        self.assertTrue(self.trip)
        self.assertEqual(self.raw,climb4.MID)
        self.assertEqual(self.caps,assist4.CAP)
        self.assertEqual(self.torque,[1]*5)

    def test_live_climb_voltage_dip_stops(self):
        self.fault='climb_voltage'
        with self.assertRaisesRegex(RuntimeError,'voltage'):
            self.run_arm()
        self.assertTrue(self.trip)
        self.assertEqual(self.raw,climb4.MID)
        self.assertEqual(self.caps,assist4.CAP)
        self.assertEqual(self.torque,[1]*5)
