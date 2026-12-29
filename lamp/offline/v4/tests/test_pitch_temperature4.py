"""Exercise the live tracking state machine with a simulated bus."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from bridge4 import Session
from contact_show4 import DeskArm, FromLook
from simulate import Arm, image
from trajectory4 import HIGH


class ThermalTrial:
    def __init__(self):
        a=self.arm=Arm()
        a.desk_temp_limit=DeskArm.desk_temp_limit
        a.goal=HIGH[:]
        a.stock_verified=True
        a.active_caps=[1000]*5
        a.update()
        a.fd=object()
        c=SimpleNamespace(a=a,phase='read',queue=[],reason='',valid_samples=0,pan_steps=0,greeted=False)
        s=self.session=Session.__new__(Session)
        s.command={'seq':1}
        s.c=c
        s.finished=False
        s.clock=lambda:self.now
        s.sensor=self.short
        self.now=0.
        s.show=FromLook(c,self.now,'greet',60)
        for j in range(500):
            self.now+=.020
            a.update()
            s.show.tick(self.now,image(self.now,a.pos[0],2200))
            if c.phase=='notice':
                break
        assert c.phase=='notice'
        a.update()
        a.temp=[24,29,31,27,26]
        a.last_sensor_scan=self.scan()
        a.check=self.poll
        self.readings=[]
        self.short_reply=bytes([52,27,0,0,0])
        self.command=s.command
        self.full_temp=27
        self.fault=None
        self.base_commands=len(a.commands)

    def scan(self):
        a=self.arm
        frames={}
        for i,g in enumerate(a.goal):
            d=bytearray(31)
            d[0]=d[15]=1
            d[2:4]=g.to_bytes(2,'little')
            d[8:10]=(1000).to_bytes(2,'little')
            d[22]=round(a.volts[i]*10)
            d[23]=a.temp[i]
            frames[i+1]=bytes(d)
        return self.now,frames

    def poll(self):
        self.arm.update()
        self.arm.temp[3]=self.temp
        self.arm.last_sensor_scan=self.scan()
        if self.fault:self.fault(self.arm)

    def short(self,fd,axis,reg,count):
        self.readings.append((axis,reg,count))
        self.now+=.001
        return self.short_reply

    def full(self,fd):
        a=self.arm
        self.now+=.014
        temps=a.temp[:]
        temps[3]=self.full_temp
        return dict(raw_goals=a.goal[:],ticks=a.pos[:],volts=a.volts[:],temps=temps,locked=[1]*5,
                    torque_on=a.torque[:],load=a.current_load[:],actual_caps=a.active_caps[:],
                    feedback=a.feedback[:])

    def tick(self,temp=27):
        self.now+=.020
        self.temp=temp
        fake=SimpleNamespace(time=lambda:self.now,sleep=lambda dt:setattr(self,'now',self.now+dt))
        with patch('contact_show4.time',fake),patch('bridge4.sample',self.full):
            self.session.tick(lambda:self.command,lambda:image(self.now,self.arm.pos[0],2310))


class TemperatureReview(unittest.TestCase):
    def test_warm_tracking_and_hard_trip(self):
        v=ThermalTrial()
        v.arm.temp=[59,59,59,39,59]
        v.arm.last_sensor_scan=v.scan()
        for temperature in range(40,60):
            v.tick(temperature)
            self.assertFalse(v.session.show.confirm)
        before=len(v.arm.commands)
        with self.assertRaisesRegex(RuntimeError,'temperature outside demo range'):
            v.tick(60)
        self.assertEqual(v.readings,[])
        self.assertEqual(len(v.arm.commands),before)
        self.assertEqual(v.session.c.phase,'fault_hold')

    def test_warm_elbow_does_not_prevent_pitch_confirmation(self):
        v=ThermalTrial()
        v.arm.temp[2]=43
        v.arm.last_sensor_scan=v.scan()
        v.tick(40)
        for _ in range(12):v.tick()
        self.assertFalse(v.session.show.confirm)
        self.assertFalse(v.session.finished)
        self.assertEqual(len(v.readings),3)

    def test_hold_then_restart_with_fresh_feedback(self):
        v=ThermalTrial()
        v.tick(40)
        s=v.session
        self.assertEqual(v.readings,[(4,62,5)]*3)
        self.assertEqual(v.arm.temp[3],40)
        self.assertEqual(s.motion_io['pitch_temperature']['trigger'][23],40)
        for n in range(12,0,-1):
            self.assertEqual(s.show.confirm,n)
            v.tick()
        self.assertEqual(len(v.arm.commands),v.base_commands)
        self.assertFalse(s.show.confirm)
        self.assertIsNone(s.show.pitch_temperature_base)
        for _ in range(15):v.tick()
        self.assertGreater(len(v.arm.commands),v.base_commands)
        self.assertFalse(s.finished)
        with self.assertRaises(RuntimeError):v.tick(40)
        self.assertEqual(s.c.phase,'fault_hold')

    def test_reject_repeated_warm_or_invalid_reply(self):
        for reply in (None,b'',bytes([52,40,0,0,0]),bytes([52,31,0,0,0]),
                      bytes([47,27,0,0,0]),bytes([52,27,0,1,0])):
            with self.subTest(reply=reply):
                v=ThermalTrial()
                v.short_reply=reply
                with self.assertRaises(RuntimeError):v.tick(40)
                self.assertEqual(len(v.arm.commands),v.base_commands)
                self.assertTrue(v.session.finished)
        v=ThermalTrial()
        v.full_temp=40
        with self.assertRaises(RuntimeError):v.tick(40)
        self.assertEqual(v.readings,[])

    def test_no_review_after_missing_or_warm_history_or_other_fault(self):
        for fault in ('missing','warm','stale','voltage','alarm','load','other_temp','phase','high'):
            with self.subTest(fault=fault):
                v=ThermalTrial()
                a=v.arm
                if fault=='missing':a.last_sensor_scan=None
                if fault=='warm':
                    a.temp[3]=37
                    a.last_sensor_scan=v.scan()
                if fault=='stale':v.now+=.11
                if fault=='voltage':a.volts[3]=4.8
                if fault=='alarm':v.fault=lambda a:a.feedback[3].__setitem__(4,1)
                if fault=='load':v.fault=lambda a:a.current_load.__setitem__(3,245)
                if fault=='other_temp':a.temp[2]=40
                if fault=='phase':v.session.c.phase='scan'
                with self.assertRaises(RuntimeError):v.tick(42 if fault=='high' else 40)
                self.assertEqual(v.readings,[])
                self.assertEqual(len(a.commands),v.base_commands)

    def test_review_cannot_share_or_shorten_hold(self):
        for problem in ('voltage','drift','cancel','repeat','no_frame','clock','moving','shaft'):
            with self.subTest(problem=problem):
                v=ThermalTrial()
                v.tick(41)
                for _ in range(11):v.tick()
                if problem=='voltage':v.arm.volts[4]=4.6
                if problem=='drift':v.arm.goal[3]+=1
                if problem=='cancel':v.command={'seq':2}
                if problem=='no_frame':v.fault=lambda a:setattr(a,'last_sensor_scan',None)
                if problem=='moving':v.fault=lambda a:a.feedback[3].__setitem__(5,1)
                if problem=='shaft':v.fault=lambda a:a.pos.__setitem__(3,a.pos[3]+4)
                if problem=='clock':v.now+=.2
                with self.assertRaises(RuntimeError):v.tick(40 if problem=='repeat' else 27)
                self.assertEqual(len(v.arm.commands),v.base_commands)
                self.assertEqual(v.session.c.phase,'fault_hold')

    def test_cancel_between_serial_transactions(self):
        v=ThermalTrial()
        def cancel(*args):
            v.command={}
            return v.short(*args)
        v.session.sensor=cancel
        with self.assertRaisesRegex(RuntimeError,'cancelled'):v.tick(40)
        self.assertEqual(len(v.readings),1)
        self.assertEqual(len(v.arm.commands),v.base_commands)
