import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import moods
from lampbot_client import Lamp
from startup_light import StartupLight


class CustomerLightTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.opts = dict(mode='on', intent='normal', brightness=15)

    def start(self, boot='first', scene='meet'):
        return StartupLight(scene, self.root, boot, self.opts, 17, 0., 100.)

    def test_boot_once_and_restore_settings(self):
        first = self.start()
        self.assertEqual(first.apply(self.opts, 17, {}, 2.)['intent'], 'meet')
        self.assertIs(first.apply(self.opts, 17, {}, 60.), self.opts)
        self.assertEqual(self.start().scene, '')
        self.assertEqual(self.start('second').scene, 'meet')

    def test_power_cut_during_show_recovers_customer_lighting(self):
        self.opts.update(mode='auto', intent='show4', show4_token=43, preflight=96.,
                         show4_style='greet', color='night', brightness=8)
        original = self.opts.copy()
        (self.root / '.startup-light-boot').write_text('previous')
        welcome = self.start()
        observer = dict(active=True, controller='cold-observer4', phase='pause')
        self.assertEqual(welcome.apply(self.opts, 17, observer, 0.)['intent'], 'meet')
        for instance in (welcome, self.start()):
            desk = instance.apply(self.opts, 17, observer, 60.)
            self.assertEqual((desk['mode'], desk['intent'], desk['track'], desk['preflight']),
                             ('on', 'normal', False, 0))
            self.assertEqual((desk['color'], desk['brightness']), ('night', 8))
        self.assertEqual(self.opts, original)

    def test_live_controller_and_new_request_supersede_stale_show(self):
        self.opts.update(mode='auto', intent='show4', show4_token=43)
        for age in (0., 61.):
            for phase in ('search', 'fault_hold'):
                welcome = self.start(f'boot-{age}-{phase}')
                welcome.apply(self.opts, 17, {}, age)
                owner = dict(active=True, controller='V4', phase=phase)
                self.assertIs(welcome.apply(self.opts, 17, owner, age), self.opts)
                self.assertIs(welcome.apply(self.opts, 17, {}, age+1), self.opts)
        welcome = self.start('next')
        changed = dict(self.opts, show4_token=44)
        self.assertIs(welcome.apply(changed, 18, {}, 0.), changed)
        self.assertIs(welcome.apply(changed, 18, {}, 1.), changed)

    def test_disabled_customer_mode_preserves_show_request(self):
        self.opts.update(mode='auto', intent='show4')
        self.assertIs(self.start(scene='off').apply(self.opts, 17, {}, 0.), self.opts)

    def test_dark_first_frame_reaches_the_selected_light(self):
        welcome = self.start()
        frame = bytes((18,25,9))*35
        self.assertEqual(welcome.first_light(frame, 0), bytes(105))
        self.assertEqual(welcome.first_light(frame, .4), bytes((9,12,4))*35)
        self.assertEqual(welcome.first_light(frame, .8), frame)

    def test_takeover_cancels_scene(self):
        for revision, owner in ((18, {}), (17, dict(active=True, phase='rise'))):
            welcome = self.start(str(revision))
            self.assertIs(welcome.apply(self.opts, revision, owner, 1.), self.opts)
            self.assertIs(welcome.apply(self.opts, 17, {}, 2.), self.opts)

    def test_power_off_and_timed_presets(self):
        self.opts.update(mode='off')
        self.assertFalse(self.start().scene)
        self.opts.update(mode='auto', intent='sunset')
        self.assertFalse(self.start('second').scene)
        self.opts.update(intent='meet')
        self.assertEqual(self.start('third').scene, 'meet')

    def test_sunrise_ends_at_selected_light(self):
        base = (18, 25, 9)
        frames = [moods.render(base, 'sunrise', age, 100) for age in range(19)]
        self.assertTrue(all(len(frame) == 105 for frame in frames))
        self.assertTrue(all(a <= b for prev, cur in zip(frames, frames[1:]) for a, b in zip(prev, cur)))
        self.assertNotEqual(frames[9], frames[9][:3] * 35)
        self.assertEqual(frames[-1], bytes(base) * 35)

    def test_interactive_welcome_follows_waves_reacquires_and_returns(self):
        welcome = self.start()
        greeting = moods.Greeting()
        phases = set()
        spots = {}
        for frame in range(60 * 20):
            t = frame / 20
            options = welcome.apply(self.opts, 17, {}, t)
            present = 6 <= t < 25 or 29 <= t < 57
            hand = True if 16 <= t < 18 else False
            x = .15 if t < 21 else .85
            greeting.update(options, 100 + t, t, present, hand, x if present else None)
            phases.add(greeting.phase)
            if t in (14, 24, 28, 33):
                spots[t] = (greeting.spot, greeting.strength)
        self.assertEqual(phases, {'wake', 'seek', 'hello', 'wave', 'look', 'settle'})
        self.assertEqual(greeting.count, 2)
        self.assertLess(spots[14][0], 0)
        self.assertGreater(spots[24][0], 0)
        self.assertLess(spots[28][1], .01)
        self.assertGreater(spots[33][1], .95)
        self.assertIs(welcome.apply(self.opts, 17, {}, 60), self.opts)

    @patch('lampbot_client.subprocess.run')
    def test_client_dispatches_only_supported_scenes(self, run):
        lamp = Lamp(self.root)
        lamp.scene('focus', minutes=25)
        run.assert_called_once_with([self.root / 'deskctl', 'focus', '--minutes', '25'],
                                    cwd=self.root, check=True)
        with self.assertRaises(ValueError):
            lamp.scene('release')
        with self.assertRaises(ValueError):
            lamp.scene('book', minutes=10)
