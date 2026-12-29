"""Exercise the desk request and held-feedback paths without a serial port."""
import fcntl
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import desk_contact_start4 as entry
from desk_dispatch4 import dispatch
from test_pitch_temperature4 import ThermalTrial


class CommandDeadline(unittest.TestCase):
    def test_busy_lock_preserves_original_owner(self):
        with tempfile.TemporaryDirectory() as name, patch('desk_dispatch4.BASE',Path(name)):
            with (Path(name)/'dispatch.lock').open('a') as owner:
                fcntl.flock(owner,fcntl.LOCK_EX)
                with patch('desk_dispatch4.time.monotonic',side_effect=[0.,1.1]), \
                     self.assertRaisesRegex(RuntimeError,'dispatch busy'),dispatch():
                    self.fail('entered locked section')
            with dispatch():
                pass

    def test_expired_service_does_not_touch_bus(self):
        with tempfile.TemporaryDirectory() as name, patch.object(entry,'BASE',Path(name)), \
             patch.object(entry.os,'execv') as observe, patch.object(entry,'bus') as bus:
            records=Path(name)/'offline/v4/records'
            records.mkdir(parents=True)
            entry.worker({},15,-1)
            bus.assert_not_called()
            observe.assert_called_once()
            row=json.loads(next(records.glob('*.jsonl')).read_text())
            self.assertEqual(row['data']['reason'],'expired desk start')


def held_read(v,ms,first=False):
    a=v.arm
    a.volts[3]=4.8
    raw=bytearray(v.scan()[1][4])
    raw[16:18]=a.pos[3].to_bytes(2,'little')
    raw[27:29]=raw[2:4]
    full=raw[:]
    full[22]=52
    samples=[[t,5.2,27,0,0] for t in (7,34,60)]
    d=a.last_anomaly=dict(id=4,volts=4.8,trigger_payload=raw,trigger_at=ms/1000,
                            full_confirmation=dict(payload=full),samples=samples,
                            short_frames=[dict(ms=s[0],payload=[52,27,0,0,0]) for s in samples])
    if first:
        d['held_scans']=[dict(at=t,ticks=a.pos[:],load=a.current_load[:],feedback=a.feedback,
                              raw_goals=a.goal[:],volts=[5.2]*5) for t in (.019,.047)]
    return d


class HeldPitchPair(unittest.TestCase):
    def pair(self,change=None):
        v=ThermalTrial()
        s=v.session.show
        a=v.arm
        x=held_read(v,0,True)
        s.recheck(v.now,4,4.8,x['samples'])
        self.assertEqual(s.confirm,1)
        v.now+=.065
        y=held_read(v,65)
        if change:change(v,y)
        s.recheck(v.now,4,4.8,y['samples'])
        self.assertEqual(s.confirm,12)
        self.assertTrue(y['held_pitch_repeat'])
        a.volts[3]=5.2
        return v

    def test_repeat_restarts_full_hold(self):
        v=self.pair()
        for n in range(12,0,-1):
            self.assertEqual(v.session.show.confirm,n)
            v.tick()
        self.assertEqual(len(v.arm.commands),v.base_commands)
        self.assertFalse(v.session.show.confirm)
        for _ in range(15):v.tick()
        self.assertGreater(len(v.arm.commands),v.base_commands)

    def test_no_recovery_on_bad_evidence(self):
        for change in (
                lambda v,d:d.update(trigger_at=.01),
                lambda v,d:d['full_confirmation']['payload'].__setitem__(22,48),
                lambda v,d:d['samples'][0].__setitem__(1,4.8),
                lambda v,d:v.arm.pos.__setitem__(0,v.arm.pos[0]+1),
                lambda v,d:v.arm.feedback[0].__setitem__(5,1),
                lambda v,d:v.arm.current_load.__setitem__(2,490)):
            with self.subTest(change=change),self.assertRaises(RuntimeError):self.pair(change)

    def test_third_dip_and_late_fault(self):
        v=self.pair()
        z=held_read(v,130)
        with self.assertRaisesRegex(RuntimeError,'recurring voltage'):
            v.session.show.recheck(v.now+.065,4,4.8,z['samples'])
        v=self.pair()
        for _ in range(11):v.tick()
        v.arm.volts[1]=5.
        with self.assertRaisesRegex(RuntimeError,'unstable held pitch supply'):v.tick()
        self.assertEqual(len(v.arm.commands),v.base_commands)


class WristBraking(unittest.TestCase):
    def test_settled_drift_is_anchored_and_cannot_follow_a_moving_face(self):
        for sign in (-1,1):
            for fault in ('none','bearing','drift','load','reference','young','stale'):
                with self.subTest(fault=fault,sign=sign):
                    v=ThermalTrial()
                    s,a=v.session.show,v.arm
                    s.cue_path=None
                    s.waiting_person=False
                    s.filtered_pitch=2668.
                    s.face_solution={'pitch_ticks':2668}
                    s.face_offset=2668.-s.neutral[3]
                    s.pitch_shaft_rate=s.face_speed=s.subject_pitch_accel=s.subject_pitch_rate=0.
                    a.pos[3]=2668+sign*2
                    a.feedback[3][0]=a.goal[3]=2668+sign*6
                    a.current_load[3]=45
                    for _ in range(5 if fault=='young' else 24):
                        s.face_clock+=.02
                        self.assertTrue(s.settle_pitch_lead(.02,.05))
                    a.pos[3]+=sign*2
                    s.pitch_shaft_rate=sign*12.
                    if fault=='bearing':s.face_solution['pitch_ticks']-=sign
                    if fault=='drift':a.pos[3]+=sign
                    if fault=='load':a.current_load[3]=120
                    if fault=='reference':a.feedback[3][0]-=sign
                    s.settle_pitch_lead(.02,.18 if fault=='stale' else .05)
                    self.assertEqual(s.pitch_drift_held,fault=='none')
                    if fault=='none':
                        self.assertAlmostEqual(s.pitch_lead,sign*6.)
                        self.assertEqual(s.pitch_lead_rate,0.)

    def test_resume_after_brief_roll_check_requires_pitch_motion(self):
        for side in (1,-1):
            for fault in ('none','wrong','stale','late','load','alarm','held','slow'):
                with self.subTest(side=side,fault=fault):
                    v=ThermalTrial()
                    s,a=v.session.show,v.arm
                    t=v.now
                    s.cue_path=None
                    s.review_started=t-.085
                    s.review_axes={5}
                    s.review_velocity={3:side*28.}
                    s.face_speed=0.
                    p=a.pos[3]
                    s.filtered_pitch=p+side*17
                    s.face_solution={'pitch_ticks':s.filtered_pitch}
                    a.feedback[3][0]=a.goal[3]=p+side*5
                    a.current_load[3]=40
                    scans=[]
                    for i in (3,4):
                        feedback=[r[:] for r in a.feedback]
                        feedback[3][0]=p+side*i
                        scans.append(dict(ticks=a.pos[:],feedback=feedback,load=a.current_load[:],
                                          raw_goals=a.goal[:],volts=[5.2]*5))
                    a.last_anomaly=dict(held_scans=scans,volts=4.8)
                    s.watch_pitch_restart(t,side*40.)
                    self.assertIsNotNone(s.pitch_restart)
                    s.resume_moving_pitch(t+.02,.02,side*40.,True)
                    self.assertEqual(s.face_speed,0.)
                    a.pos[3]+=side*2
                    s.pitch_shaft_rate=side*(0 if fault=='slow' else 22.)
                    if fault=='load':a.current_load[3]=100
                    if fault=='alarm':a.volts[4]=4.9
                    s.resume_moving_pitch(t+(.11 if fault=='late' else .04),
                                    .15 if fault=='stale' else .02,
                                    side*(-40. if fault=='wrong' else 40.),fault!='held')
                    self.assertEqual(s.face_speed,side*16. if fault=='none' else 0.)

    def test_only_brake_a_measured_overshoot_in_a_wide_sweep(self):
        for side in (1,-1):
            v=ThermalTrial()
            s=v.session.show
            s.cue_path=None
            s.pitch_rate_peak=28.
            s.face_speed=3.*side
            s.face_acceleration=-19.*side
            s.subject_pitch_rate=12.*side
            s.subject_pitch_accel=-26.*side
            s.pitch_lead=7.*side
            s.pitch_lead_rate=0.
            s.filtered_pitch=v.arm.pos[3]-7*side
            s.face_solution=dict(pitch_ticks=s.filtered_pitch)
            s.pitch_shaft_rate=0.
            self.assertTrue(3<s.pitch_braking_excess(.04)<4)
            self.assertEqual(s.pitch_braking_excess(.2),0)
            s.update_pitch_lead(.02,.04,2.*side)
            self.assertTrue(6.<side*s.pitch_lead<7.)
            for key,val in [('waiting_person',True),('cue_path',object()),('face_speed',20.),
                            ('pitch_rate_peak',8.),('subject_pitch_accel',24.*side),
                            ('face_solution',dict(pitch_ticks=v.arm.pos[3])),('pitch_shaft_rate',30.)]:
                with patch.object(s,key,val):
                    self.assertEqual(s.pitch_braking_excess(.04),0)
            v.arm.current_load[3]=170
            self.assertEqual(s.pitch_braking_excess(.04),0)
