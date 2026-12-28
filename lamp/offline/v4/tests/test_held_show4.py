import unittest
from contextlib import nullcontext
from unittest.mock import Mock,patch

import held_show4 as show
from trajectory4 import DESK,LOOK,READ


class ShowFromSupport(unittest.TestCase):
    def scene(self,action):
        initial=dict(seq=13,pickup_assist=action in ('assist','current_review','coupled'),coupled_lift=action=='coupled',
                     pickup_current_review=action=='current_review',from_desk=action=='repeat',
                     goals=[2037,1739,2202,3089,2588],raw_goals=[2037,1739,2202,3089,2588],
                     ticks=[2039,1757,2227,3098,2590],torque_on=[1]*5,locked=[1]*5)
        prior=dict(mode='auto',intent='normal',brightness=15,color='warm')
        values={'options.json':prior,'state.json':dict(at=200.,camera_open=True),'target.json':dict(stamp=100.)}
        history=[]
        def save(key,value):
            values[key]=value
            history.append(value)
        def perform(fd,frame,report,check):
            if action=='assist':self.assertIs(frame.get('pickup_assist'),True)
            if action=='current_review':
                self.assertTrue(frame['pickup_assist'] and frame['pickup_current_review'])
            if action=='coupled':
                self.assertTrue(frame['pickup_assist'] and frame['coupled_lift'])
                self.assertFalse(frame['pickup_current_review'])
            if action=='cancel':
                values['options.json']=dict(prior,brightness=8)
                raise RuntimeError('cancelled')
            if action=='early':
                report(frame,'waking')
            if action=='rollback':
                report(frame,'working_retract')
                return frame,dict(completed=False)
            report(dict(frame,ticks=LOOK,light='wake'),'waking')
            final=dict(frame,goals=READ,raw_goals=READ,ticks=DESK)
            report(final,'read')
            return final,dict(show_outcome='no_person',completed=True)
        with patch.object(show,'dispatch',side_effect=nullcontext),patch.object(show,'load',side_effect=values.__getitem__), \
             patch.object(show,'store',side_effect=save),patch.object(show,'sample',return_value=initial), \
             patch.object(show.time,'time',return_value=200.),patch.object(show.time,'monotonic',return_value=100.), \
             patch.object(show.HeadView,'observe',return_value=None),patch('working_rise4.run',side_effect=perform) as pickup, \
             patch.object(show,'run_from_desk',side_effect=perform) as repeat:
            report=Mock()
            try:
                _,result=show.run(1,initial,report,lambda:None)
            except RuntimeError:
                self.assertIn(action,('early','cancel'))
                result={}
            if action=='repeat':
                repeat.assert_called_once()
                pickup.assert_not_called()
        return values['options.json'],result,report

    def test_confirmed_read_restores_lighting(self):
        options,receipt,_=self.scene('desk')
        self.assertTrue(receipt['desk_reached'] and receipt['look_reached'])
        self.assertEqual(options['intent'],'normal')

    def test_hold_and_early_wake(self):
        for outcome in ('rollback','early'):
            options,receipt,publish=self.scene(outcome)
            self.assertFalse(receipt.get('desk_reached'))
            self.assertEqual(options['brightness'],15)
            self.assertNotIn('waking',[c.args[1] for c in publish.call_args_list])

    def test_new_command_survives_cancellation(self):
        options,_,_=self.scene('cancel')
        self.assertEqual(options['brightness'],8)

    def test_assist_and_repeat_desk_dispatch(self):
        for action in ('assist','current_review','repeat','coupled'):
            _,receipt,_=self.scene(action)
            self.assertTrue(receipt['desk_reached'])

    def test_normal_show_from_verified_desk_waits_for_arrival_and_scans(self):
        from test_bridge4 import owner
        from simulate import image
        for person in (False,True):
            arm=owner()[0].a
            phases=[]
            clock=[100.]
            def sleep(dt):clock[0]+=dt
            def load(key):
                if key=='options.json':return dict(dim_after=30,off_after=60)
                if person:return image(clock[0],arm.pos[0],2215)
                return dict(stamp=clock[0]-.025,valid=False)
            def sample(_):
                return dict(goals=arm.goal[:],raw_goals=arm.goal[:],ticks=arm.pos[:],
                            torque_on=[1]*5,feedback=arm.feedback)
            def publish(h,phase):
                if not phases or phases[-1]!=phase:phases.append(phase)
                if phase=='waking':self.assertLessEqual(show.diff(LOOK,h['ticks']),22)
            with patch('witness4.WitnessArm',return_value=arm),patch('witness4.load',side_effect=load), \
                 patch.object(show,'sample',side_effect=sample),patch.object(show,'load',side_effect=load), \
                 patch.object(show.time,'monotonic',side_effect=lambda:clock[0]),patch.object(show.time,'sleep',side_effect=sleep):
                final,receipt=show.run_from_desk(None,dict(sample(None),seq=100,seconds=12),publish,lambda:None)
            self.assertTrue(receipt['completed'])
            self.assertEqual(receipt['show_outcome'],'followed' if person else 'no_person')
            self.assertEqual(phases[0],'to_look')
            self.assertIn('waking',phases)
            self.assertEqual(phases[-1],'read')
            self.assertEqual(final['goals'],READ)
