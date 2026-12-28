"""Archived cold registers followed by virtual mechanics. No board or camera."""
import json
import unittest
from contextlib import ExitStack, nullcontext
from types import SimpleNamespace
from unittest.mock import patch

import test_cold_assist as archived
import start4
from jog_test import pack
from link4 import submit
from scenes import Controller
from servo import position_packet
from simulate import Arm, image
from station4 import Station
from trajectory4 import DESK, READ


class ColdShow(unittest.TestCase):
    def test_assisted_worker_to_sixty_second_show(self):
        bus = archived.ColdAssist()
        bus.setUp()
        bus.replies,bus.measured_states=archived.archived_replies()
        now = lambda: bus.now
        def advance(dt):
            bus.now+=dt
            self.assertLess(bus.now,590.)
        clock = SimpleNamespace(time=now, monotonic=now, time_ns=lambda:round(now()*1e9), sleep=advance)
        claim = dict(cmd='cold-start4',session='a'*32,seq=12,stamp=now())
        old = dict(cmd='read',seq=11)
        job = dict(claim=claim,previous=old,pid=23,born='simulated')
        cfg = dict(mode='auto',intent='normal',dim_after=30,off_after=60)
        mem = {start4.REQUEST:old,start4.STATE:{},'options.json':cfg}
        transitions = []
        packets = []
        speeds = [0]*5
        kin = Arm()
        stable = None
        surrogate = None
        recorded_sample = bus.sample
        recorded_read = bus.read

        def sample(fd):
            return surrogate if surrogate is not None else recorded_sample(fd)

        def read(fd,i,reg,size):
            data = bytearray(recorded_read(fd,i,reg,size))
            if surrogate is not None and reg==40 and size==31:
                data[6:8] = pack(speeds[i-1])
            return bytes(data)

        def sync(fd,changes,caps):
            nonlocal surrogate
            self.assertIsNotNone(stable)
            self.assertEqual(mem[start4.REQUEST]['cmd'],'show4')
            packet = position_packet(changes,caps)
            self.assertTrue(set(packet[7:-1:7]) <= {1,2,3,4,5})
            packets.append(packet)
            for axis,target in changes.items():
                bus.raw[axis-1]=target
                speeds[axis-1]=caps[axis]
            kin.goal=bus.raw[:]
            kin.update()
            feedback=[[target,0,load,0,0,0] for target,load in zip(kin.goal,kin.current_load)]
            surrogate=dict(stable,goals=kin.goal,ticks=kin.pos,raw_goals=kin.goal,feedback=feedback,load=kin.current_load)

        def put(name,value):
            mem[name]=json.loads(json.dumps(value))
            if name==start4.RECEIPT:
                self.fail(value['error'])
            if name==start4.STATE:
                self.assertEqual(value['cold_origin'],claim['session'])
                if not transitions or transitions[-1][0]!=value['phase']:
                    transitions.append((value['phase'],now()))

        def serve(arm,*,get,save,clock,sleep,abort):
            nonlocal stable
            self.assertTrue(arm.shoulder_clear and arm.stock_verified and arm.inward_complete)
            self.assertEqual(bus.register_states,bus.measured_states[1:])
            self.assertEqual(arm.pos,[2050,1137,3101,2769,2625])
            stable=recorded_sample(None)
            c=Controller(arm,now(),cfg)
            c.mode=c.phase='read'
            vision=lambda:image(now(),arm.pos[0],2260) if c.phase in ('scan','notice') else dict(stamp=now())
            station=Station(c,'virtual-owner',lambda:mem[start4.REQUEST],lambda:mem['options.json'],vision,now)
            arm.allow=lambda:station.run and station.run.command==mem[start4.REQUEST]
            def tick(dt):
                sleep(dt)
                station.cycle()
                save(start4.STATE,station.status())
            while not station.ready:tick(.12)
            self.assertEqual(mem[start4.REQUEST],claim)
            self.assertFalse(packets)
            def client_get(name):
                if name=='state.json':return dict(at=now(),camera_open=True,camera_fault='')
                if name=='target.json':return vision()
                return mem[name]
            client_clock=SimpleNamespace(time=now,monotonic=now,time_ns=lambda:round(now()*1e9),sleep=tick)
            request=submit(client_get,put,'greet',60,False,client_clock,expected_request=claim)
            run=station.run
            while station.run:tick(.02)
            self.assertEqual(run.show.completed,2)
            self.assertTrue(c.greeted and c.detected)
            self.assertEqual((arm.pos,arm.goal,arm.torque[:5]),(DESK,READ,[1]*5))
            self.assertTrue(all(bus.torque))
            self.assertEqual(bus.caps,[1000]*5)
            count=len(packets)
            put(start4.REQUEST,dict(cmd='stop',seq=request['seq']+1,session=request['session'],stamp=now()))
            tick(.12)
            self.assertIsNone(station.run)
            self.assertGreater(count,0)
            self.assertEqual(len(packets),count)
            self.assertEqual(arm.torque[:5],[1]*5)

        with ExitStack() as stack:
            for mod in (archived.cold4,archived.assist4,archived.climb4,archived.raised4,archived.unweight4):
                stack.enter_context(patch.object(mod,'identify'))
                stack.enter_context(patch.object(mod,'sample',sample))
            stack.enter_context(patch.object(bus,'sample',sample))
            patches={'cold4.read_exact':read,'lamp_arm.read':read,
                     'lamp_arm.sync_positions':sync,'time.time':now,'time.monotonic':now,'time.sleep':advance}
            patches['lamp_arm.Arm.put']=lambda arm,i,r,d:bus.write(arm,i,r,d)
            for key,method in patches.items():stack.enter_context(patch(key,method))
            start4.worker(job,mem.get,put,dispatch=nullcontext,stopped=lambda:False,clock=clock,
                alive=lambda pid:'simulated',acquire=lambda:nullcontext(None),identity=lambda fd:None,
                snapshot=sample,open_trace=lambda seq:nullcontext(lambda row:None),serve=serve)
        phases=[name for name,t in transitions]
        self.assertIn('lift_clear',phases)
        self.assertEqual(phases[phases.index('rise'):],['rise','waking','look','scan','notice','gesture','front','to_read','read'])
        times=dict(transitions)
        self.assertAlmostEqual(times['gesture']-times['notice'],60.,delta=.12)

if __name__=='__main__':unittest.main()
