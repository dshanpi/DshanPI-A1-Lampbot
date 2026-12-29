"""No hardware or real service starts. Exercise both sides of the boot handshake."""
from contextlib import nullcontext
from copy import deepcopy
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch
import time

import boot4
import start4
from exit4 import REST
from simulate import simulate
from startup_light import StartupLight
from arm_startup import ArmWelcome, revision


class BootTest(TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.cfg = dict(mode='on', intent='normal', brightness=15)
        self.file = self.root/'options.json'
        self.file.write_text('{}')
        self.version = revision(self.file)
        self.token = 'a'*32
        self.q = dict(cmd='show4', session='owner', seq=55, style='greet',
                      arm_boot=self.token, stamp=140.)
        self.h = dict(controller='V4', cold_origin=self.token, active=True, five_only=True,
                      session='owner', ids=[1,2,3,4,5], torque_on=[1]*5, feedback_valid=True,
                      style='greet', at=200., seq=55, phase='rise', light='dim')
        self.stub(boot4, 'BASE', self.root)

    def stub(self, module, key, value):
        p = patch.object(module, key, value)
        self.addCleanup(p.stop)
        return p.start()

    def light(self, name='boot', options=None):
        return StartupLight('arm-first', self.root, name, options or self.cfg,
                            self.version, 10., 100.)

    def armed(self, name='boot'):
        light = self.light(name)
        arm = light.arm
        arm.started = True
        arm.origin = self.token
        return light, arm

    def test_once_off_late_restart_and_operator(self):
        for intent in ('sunset', 'show4', 'standby'):
            self.assertIsNone(self.light(intent, dict(self.cfg, intent=intent)).arm)
        self.assertIsNone(self.light('off', dict(self.cfg, mode='off')).arm)
        with patch.dict('os.environ', LAMP_ARM_INSTALLED_BOOT='install'):
            self.assertIsNone(self.light('install').arm)
        late = ArmWelcome(self.root, self.version, 120)
        late.prepare()
        self.assertTrue(late.done.is_set())
        light, arm = self.armed('boot')
        restarted = self.light()
        self.assertTrue(restarted.arm.done.is_set())
        self.assertFalse(restarted.arm.started)
        new = dict(self.cfg, mode='off')
        self.assertIs(light.apply(new, (0,1), {}, 20), new)
        self.assertTrue(arm.done.is_set())
        self.assertFalse(light.scene)

    def test_failure_before_lift_never_opens_light_on_its_own(self):
        light, arm = self.armed()
        frame = bytes([24,20,16])*35
        arm.finish('当前五轴不符合断电重启后的折叠起点。')
        for now in (11., 15., 800.):
            light.apply(self.cfg, self.version, {}, now)
            self.assertEqual(light.first_light(frame,now), bytes(105))
            self.assertTrue(arm.report(now)['arm_waiting_for_light_command'])
        again = self.light()
        again.apply(self.cfg, self.version, {}, 805.)
        self.assertEqual(again.first_light(frame,805.),bytes(105))
        self.assertFalse(again.arm.started)
        again.apply(self.cfg, self.version, dict(controller='cold-observer4',active=True,phase='pause'),805.1)
        self.assertEqual(again.first_light(frame,805.1),bytes(105))
        again.apply(self.cfg, (0,2), {}, 806.)
        self.assertEqual(again.first_light(frame,806.),frame)
        self.assertFalse(again.arm.report(806.)['arm_waiting_for_light_command'])
        self.assertIsNone(self.light().arm)

    def test_marker_error_stays_dark_until_new_setting(self):
        with patch.object(Path,'write_text', side_effect=OSError('read only')):
            light = self.light()
        self.assertTrue(light.arm.done.is_set())
        self.assertFalse(light.arm.started)
        self.assertEqual(light.first_light(b'abc',11.),bytes(3))
        light.apply(self.cfg,(2,2),{},12.)
        self.assertEqual(light.first_light(b'abc',12.),b'abc')

    def test_early_fault_with_torque_stays_dark(self):
        light, arm = self.armed()
        arm.command = self.q
        h = dict(self.h, phase='fault_hold', reason='elbow did not catch up')
        light.apply(self.cfg,self.version,h,150.)
        self.assertEqual(arm.phase,'interrupted')
        self.assertEqual(light.first_light(b'abc',150.),bytes(3))
        light.apply(self.cfg,(2,2),{},151.)
        self.assertEqual(light.first_light(b'abc',151.),b'abc')

    def test_successful_lift_releases_dark_marker(self):
        light, arm = self.armed()
        arm.command = self.q
        h = dict(self.h,arm_mono=145.,phase='waking',light='wake',wake_at=145.)
        light.apply(self.cfg,self.version,h,145.1)
        self.assertTrue(arm.raised)
        self.assertFalse((self.root/'.arm-dark-boot').exists())
        self.assertIsNone(self.light().arm)

    def test_wait_dark_through_both_reviews_rise_then_greet_and_restore(self):
        for person in (False, True):
            light, arm = self.armed(str(person))
            for phase, seconds in (('recheck',10), ('recheck',40), ('inward',66), ('read',130)):
                h = dict(self.h, phase=phase, seq=1, clean_seconds=seconds)
                light.apply(self.cfg, self.version, h, 10+seconds, 200)
                self.assertEqual(arm.camera, seconds >= 30)
                self.assertEqual(light.first_light(b'abc', 10+seconds), bytes(3))
            arm.command = self.q
            result = simulate(folded=True, person=person)
            for dt, phase in result['events']:
                t = self.q['stamp'] + dt
                h = dict(self.h, phase=phase, show_outcome=result['show_outcome'])
                if phase == 'waking':
                    h.update(wake_at=t, light='wake')
                c = light.apply(self.cfg, self.version, h, t, 200)
                if phase != 'read':
                    self.assertEqual(c['show4_token'], self.q['seq'])
                self.assertEqual(light.first_light(b'abc', t), bytes(3) if phase=='rise' else b'abc')
            self.assertIs(c, self.cfg)
            self.assertEqual(arm.phase, 'complete')
            self.assertEqual(arm.report(t)['arm_boot'], '')
            self.assertFalse(light.scene)

    def test_bad_wake_never_counts_as_lifted(self):
        for i, change in enumerate([dict(seq=9), dict(session='other'), dict(at=198.),
                                    dict(feedback_valid=False), dict(wake_at=1.), dict(torque_on=[0]*5),
                                    dict(cold_origin='old'), dict(phase='fault_hold')]):
            light, arm = self.armed(str(i))
            arm.command = self.q
            h = dict(self.h, phase='waking', light='wake', wake_at=145.)
            h.update(change)
            light.apply(self.cfg, self.version, h, 146., 200.)
            self.assertFalse(arm.raised)

    def test_allow_existing_stall_relief_to_finish(self):
        light, arm = self.armed('relief')
        arm.command = self.q
        h = dict(self.h, phase='fault_hold', relief_status='review', reason='elbow')
        light.apply(self.cfg, self.version, h, 180., 200.)
        self.assertEqual(arm.report(180.)['arm_boot'], self.token)
        light.apply(self.cfg, self.version, dict(h, relief_status='verified'), 181., 200.)
        self.assertTrue(arm.done.is_set())

    def test_wall_time_correction_and_lost_owner(self):
        light, arm = self.armed('ntp')
        arm.command = self.q
        h = dict(self.h, arm_mono=145., phase='waking', light='wake', wake_at=145.)
        light.apply(self.cfg, self.version, h, 145.1, 360.)
        self.assertTrue(arm.raised)
        light.apply(self.cfg, self.version, {}, 147.2, 362.)
        self.assertTrue(arm.done.is_set())
        self.assertIn('中断', arm.reason)

    def test_led_loop_writes_black_until_wake_and_two_blinks(self):
        try:
            import desk_lamp as led
        except ModuleNotFoundError as exc:
            if exc.name in ('cv2', 'rknnlite', 'numpy'):
                self.skipTest(str(exc))
            raise
        light, arm = self.armed('led')
        arm.camera = True
        arm.command = self.q
        arm.command['stamp'] = 144.
        config = dict(led.DEFAULT, mode='auto', intent='normal')
        camera = Mock(error='')
        model = Mock(raised=False)
        model.predict.return_value = (None, 0., 0, '')
        reports, writes = [], []
        # Run the actual rendering loop with a virtual clock, LED and camera.
        times = [143.,144.,145.,145.4,145.85,146.52,147.83,148.67,149.15,149.3,150.,151.,153.]
        now = lambda: times[0]
        def current():
            t = now()
            camera.frame = (t, object())
            h = dict(self.h, at=t+100., wake_at=145., mode='smart', profile='compact')
            if t < 144.:
                h.update(seq=1, phase='read', light='full')
            elif 145. <= t < 149.2:
                h.update(phase='waking', light='wake')
            elif 149.2 <= t < 151.:
                h.update(phase='scan', light='curious')
            elif t >= 151.:
                h.update(phase='read', mode='read', light='full', show_outcome='no_person')
            return h
        def write(fd, frame):
            if times:
                writes.append((now(), max(frame)))
            self.assertEqual(len(frame), 105)
            return len(frame)
        def save(path, data):
            if path == led.STATE:
                reports.append(data)
        stop = SimpleNamespace(is_set=lambda:not times, wait=lambda dt:times.pop(0))
        self.stub(led, 'os', SimpleNamespace(open=lambda *a:9, O_WRONLY=1, close=lambda f:None,
                                            environ={}, write=write))
        self.stub(led, 'time', SimpleNamespace(monotonic=now, time=lambda:now()+100))
        self.stub(led, 'threading', SimpleNamespace(Event=lambda:stop))
        self.stub(led, 'fcntl', Mock(LOCK_EX=1, LOCK_NB=2))
        self.stub(led, 'signal', Mock())
        self.stub(led, 'watchdog', Mock())
        self.stub(led, 'Preview', Mock())
        self.stub(led, 'CameraTap', Mock(return_value=Mock(demand=lambda t:False)))
        self.stub(led, 'People', lambda:model)
        self.stub(led, 'Latest', lambda:camera)
        self.stub(led, 'scene_status', current)
        self.stub(led, 'config_snapshot', lambda:(config, self.version))
        self.stub(led, 'StartupLight', lambda *args:light)
        self.stub(led, 'save', save)
        led.main()
        self.assertFalse(any(peak for t,peak in writes if t <= 145.))
        self.assertTrue(all(r['brightness']==0 for r in reports if r['at'] <= 245.))
        peaks = dict(writes)
        self.assertGreater(peaks[145.85], peaks[146.52])
        self.assertGreater(peaks[147.83], peaks[145.85])
        self.assertGreater(peaks[147.83], peaks[148.67])
        self.assertEqual(reports[-1]['arm_phase'], 'complete')
        self.assertEqual(reports[-1]['brightness'], 15)

    def test_worker_refuses_actual_unqualified_pose_and_missing_camera(self):
        for pos, reason in (([2068,1066,3155,2812,2587], '折叠起点'), (list(REST), '灯头画面')):
            clock = SimpleNamespace(t=1.)
            clock.time = clock.monotonic = lambda: clock.t
            clock.sleep = lambda d: setattr(clock, 't', clock.t+d)
            claim = dict(cmd='cold-start4', session=self.token, stamp=1., seq=2)
            job = dict(claim=claim, previous={}, boot_revision=self.version, pid=1, born='test')
            mem = {}
            def get(name):
                if name == 'state.json':
                    return dict(arm_boot=self.token, arm_at=clock.t, camera_open=False)
                return mem.get(name, {})
            sample = dict(ticks=pos, goals=pos, torque_on=[0]*5, raw_goals=[0]*5,
                          actual_caps=[1000]*5, locked=[1]*5, load=[0]*5, temps=[28]*5,
                          volts=[5.2]*5, feedback=[[p,0,0,0,0,0] for p in pos])
            motor = Mock()
            def run():
                start4.worker(job, get, mem.__setitem__, dispatch=nullcontext, stopped=lambda:False,
                              clock=clock, alive=lambda p:'test', acquire=lambda:nullcontext(None),
                              identity=Mock(), snapshot=lambda fd:deepcopy(sample), adopt=motor,
                              open_trace=lambda _:nullcontext(Mock()))
            if pos == list(REST):
                run()
                self.assertGreaterEqual(clock.t, 61.)
            else:
                with self.assertRaisesRegex(RuntimeError, reason):
                    run()
                motor.assert_not_called()
                self.assertNotIn(start4.REQUEST, mem)
            motor.return_value.approach.assert_not_called()
            self.assertIn(reason, mem[start4.RECEIPT]['error'])

    def test_lease_revocation_and_heartbeat(self):
        mem = {start4.REQUEST:self.q, 'options.json':self.cfg,
               'state.json':dict(arm_boot=self.token, arm_at=149.)}
        view = boot4.owner_view(mem.get, self.token, self.version, SimpleNamespace(monotonic=lambda:150.))
        self.assertEqual(view('options.json')['intent'], 'show4')
        for stamp, token in ((148., self.token), (151., self.token), (149., 'old')):
            mem['state.json'].update(arm_at=stamp, arm_boot=token)
            with self.assertRaises(RuntimeError):
                view('options.json')
        mem['state.json'].update(arm_at=149., arm_boot=self.token)
        self.file.unlink()
        self.file.write_text('{"mode":"off"}')
        with self.assertRaises(RuntimeError):
            view('options.json')
        mem[start4.REQUEST] = dict(cmd='stop')
        self.assertIs(view('options.json'), self.cfg)

    def test_cold_approval_rejects_stale_camera_and_old_show(self):
        status = dict(arm_boot=self.token, arm_at=149.8, camera_open=True, frames=42)
        mem = {'state.json':status, 'target.json':dict(frame=42, stamp=148.)}
        def verify():
            boot4.check_lease(mem.get, self.token, self.version, 150., camera=True)
        with self.assertRaisesRegex(RuntimeError, '灯头画面'):
            verify()
        mem['target.json']['stamp'] = 149.9
        verify()
        status['camera_fault'] = 'timeout'
        with self.assertRaisesRegex(RuntimeError, '灯头画面'):
            verify()
        bad = dict(self.h, phase='read', show_outcome='followed')
        self.assertFalse(boot4.idle(dict(self.q, seq=56), bad))
        self.assertFalse(boot4.idle(self.q, dict(bad, phase='fault_hold')))
        self.assertFalse(boot4.idle(self.q, dict(bad, reason='stop')))

    def test_rest_observation_never_teaches_an_unrecognized_pose(self):
        p = [2068,1066,3155,2812,2587]
        self.stub(boot4, 'available', Mock())
        self.stub(boot4, 'read', lambda name:dict(cmd='pause', seq=1))
        self.stub(boot4, 'bus', lambda:nullcontext(None))
        self.stub(boot4, 'identify', lambda fd:[[i] for i in range(1,6)])
        frame = dict(ticks=p, locked=[1]*5, torque_on=[0]*5, raw_goals=[0]*5, load=[0]*5,
                     actual_caps=[1000]*5, temps=[25]*5, volts=[5.2]*5,
                     feedback=[[q,0,0,0,0,0] for q in p])
        self.stub(boot4, 'sample', lambda fd:frame)
        save = self.stub(boot4, 'store', Mock())
        clock = SimpleNamespace(monotonic=lambda:0., sleep=lambda dt:None)
        result = boot4.observe_rest(clock)
        self.assertEqual((result['frames'], result['matched_frames']), (500, 0))
        self.assertEqual(result['minimum'], result['maximum'])
        frame['torque_on'][2] = 1
        with self.assertRaises(RuntimeError):
            boot4.observe_rest(clock)
        save.assert_not_called()

    def test_launch_single_real_submit_with_virtual_options(self):
        arm = ArmWelcome(self.root, self.version, time.monotonic())
        arm.previous = dict(cmd='pause', seq=1)
        mem = {start4.REQUEST:arm.previous, 'options.json':self.cfg,
               start4.STATE:dict(controller='cold-observer4', phase='pause', seq=1)}
        def get(name):
            if name == 'state.json':
                return dict(at=time.time(), arm_boot=arm.origin, brightness=0, camera_open=True,
                            arm_at=time.monotonic()-.1, frames=4)
            if name == 'target.json':
                return dict(stamp=time.monotonic()-.04, frame=4)
            return mem.get(name, {})
        def put(name, q):
            self.assertEqual(name, start4.REQUEST)
            self.assertEqual(q['cmd'], 'show4')
            mem[name] = deepcopy(q)
            mem[start4.STATE].update(seq=q['seq'], phase='rise', at=time.time())
        def ready(job):
            claim = mem[start4.REQUEST] = job['claim']
            self.assertEqual(job['boot_revision'], self.version)
            mem[start4.STATE] = dict(self.h, cold_origin=claim['session'], ready4=True,
                seq=claim['seq'], phase='read', actual_caps=[1000]*5, stock_verified=True,
                at=time.time(), temps=[26]*5, volts=[5.2]*5, goals=[1]*5, ticks=[1]*5,
                feedback=[[1,0,0,0,0,0]]*5)
        self.stub(Path, 'is_socket', lambda _:True)
        self.stub(boot4, 'read', get)
        self.stub(boot4, 'store', put)
        self.stub(boot4, 'dispatch', nullcontext)
        self.stub(start4, 'unit_occupied', lambda:bool(arm.origin))
        self.stub(start4, 'launch', ready)
        boot4.launch(arm)
        self.assertEqual(arm.command, mem[start4.REQUEST])
        self.assertEqual(arm.command['arm_boot'], arm.origin)
        self.assertEqual(arm.command['seconds'], 60)
        self.assertEqual(mem['options.json']['intent'], 'normal')
        self.assertFalse(boot4.idle(arm.command, mem[start4.STATE]))
        self.assertTrue(boot4.idle(arm.command, dict(mem[start4.STATE], phase='read', show_outcome='no_person')))
        with self.assertRaises(RuntimeError):
            boot4.available()
