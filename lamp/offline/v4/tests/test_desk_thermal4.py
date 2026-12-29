"""Desk-specific boundary checks with synthetic packets. No serial port."""
from unittest import TestCase
from unittest.mock import patch

from contact_show4 import DeskArm
from desk_contact_start4 import run
from desk_thermal4 import valid_desk_temperatures
from scene4 import health, valid_joint_temperatures
from trajectory4 import HIGH


def frame(temps):
    return dict(temps=temps, locked=[1]*5, torque_on=[1]*5, actual_caps=[1000]*5,
                volts=[5.2]*5, ticks=HIGH[:], goals=HIGH[:], raw_goals=HIGH[:],
                feedback=[[q,0,0,0,0,0] for q in HIGH])


def packet(h,axis,reg,count):
    assert 1<=axis<=5 and (reg,count)==(40,31)
    d=bytearray(31)
    d[0]=d[15]=1
    d[2:4]=d[16:18]=d[27:29]=HIGH[axis-1].to_bytes(2,'little')
    d[8:10]=(1000).to_bytes(2,'little')
    d[22]=round(h['volts'][axis-1]*10)
    d[23]=h['temps'][axis-1]
    return bytes(d)


class DeskTrip(TestCase):
    def test_preflight_and_driver_reject_every_hot_axis(self):
        for k in range(5):
            with self.subTest(axis=k+1), patch('lamp_arm.read',side_effect=packet):
                h=frame([59]*5)
                arm=DeskArm(h,h,lambda:None)
                health(arm)
                self.assertFalse(arm.warning)
                self.assertEqual(arm.torque[:5],[1]*5)
                h['temps'][k]=60
                h['volts'][3]=4.8
                with self.assertRaisesRegex(RuntimeError,'temperature outside demo range'):
                    arm.check()
                with self.assertRaisesRegex(RuntimeError,'temperature outside demo range'):
                    DeskArm(h,h,lambda:None)
                self.assertEqual(arm.steps,0)

    def test_invalid_and_maintenance_data(self):
        for bad in (None,[],[29]*4,[True]*5,[float('nan')]*5,['30']*5,[0]*5,[61]*5):
            self.assertFalse(valid_desk_temperatures(bad))
        self.assertFalse(valid_joint_temperatures([40]*5))
        self.assertFalse(valid_joint_temperatures([24,24,47,24,24],True))
        self.assertFalse(valid_joint_temperatures([24,24,50,24,24],True,True))

    def capture(self,mode,frames,short=()):
        # Stop at the first hand-off to a planner. Neither planner may run.
        class PlannerReached(Exception):
            pass
        def entry(fd,previous,capture,*args):
            return capture('demo_entry')
        with patch('desk_contact_start4.identify'), patch('desk_contact_start4.load',return_value={}), \
             patch('desk_contact_start4.sample',side_effect=frames), \
             patch('desk_contact_start4.independent',return_value=short), \
             patch('contact_show4.daily',side_effect=entry), \
             patch('contact_show4.held_scan_return',return_value=True), \
             patch('contact_show4.recenter_held_scan',side_effect=PlannerReached):
            if mode==14:
                with self.assertRaises(PlannerReached):
                    run(None,{},lambda *_:None,mode)
            else:
                run(None,{},lambda *_:None,mode)

    def test_lift_and_return_have_same_limit(self):
        for mode in (14,15,24):
            self.capture(mode,[frame([59]*5)])
            for i in range(5):
                h=frame([32]*5)
                h['temps'][i]=60
                with self.assertRaisesRegex(RuntimeError,'temperature outside demo range'):
                    self.capture(mode,[h])

    def test_voltage_review_cannot_mask_temperature_trip_or_load(self):
        h=frame([43]*5)
        h['volts'][3]=4.8
        ok=frame([59]*5)
        short=[[5.2,59,0,0]]*3
        self.capture(15,[h,ok],short)
        for frames,rows in (([h,ok],short[:2]+[[5.2,60,0,0]]),
                            ([h,frame([60]*5)],short),
                            ([dict(h,temps=[60]*5),ok],short)):
            with self.assertRaisesRegex(RuntimeError,'temperature outside demo range'):
                self.capture(15,frames,rows)
        with self.assertRaisesRegex(RuntimeError,'persistent wrist voltage'):
            self.capture(15,[h,ok],[[4.7,29,0,0]]*3)
        ok['feedback'][2][2]=481
        with self.assertRaisesRegex(RuntimeError,'current or drive limit'):
            self.capture(15,[ok])
