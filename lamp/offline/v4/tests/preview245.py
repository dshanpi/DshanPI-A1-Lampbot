"""Replay the measured 2/4/5 pose and the LED handshake without a device."""
import contextlib
import json
import sys
from pathlib import Path

from arm_startup import ArmWelcome
from lamp_arm import guard
from natural_preview4 import preview
from rest245 import OBSERVED
from startup_light import StartupLight
from trajectory4 import DESK, LOOK, diff


class Watch:
    def __init__(self):
        from desk_lamp import wake_level
        self.level = wake_level
        self.options = dict(mode='on', intent='normal', brightness=15)
        # Construct only the frame filter. There is no launch thread or boot marker.
        self.light = StartupLight.__new__(StartupLight)
        self.light.scene = 'arm-first'
        self.light.pending = None
        arm = ArmWelcome(Path('.'), (1,1), 0., runner=None)
        arm.started = True
        arm.origin = 'virtual'
        arm.command = dict(seq=1, session='sim', stamp=0.)
        self.light.arm = arm
        self.raised = self.lit = self.desk = None
        self.black = 0

    def __call__(self, t, a, c):
        h = dict(controller='V4', cold_origin='virtual', seq=1, session='sim',
                 active=True, feedback_valid=True, five_only=True, ids=a.ids,
                 torque_on=a.torque, arm_mono=t, style='greet', phase=c.phase,
                 light='wake' if c.phase=='waking' else 'full',
                 wake_at=c.wake_at, show_outcome=c.show_outcome)
        self.light.apply(self.options, (1,1), h, t, t)
        if c.phase == 'waking' and self.raised is None:
            guard(diff(a.pos,LOOK)<=22, 'not at raised position')
            self.raised = t
        level = self.level(t-c.wake_at,15) if c.phase=='waking' else 15
        # Challenge the output filter with a non-black input throughout ascent.
        output = self.light.first_light(bytes([level])*105,t)
        if self.raised is None:
            guard(not any(output), 'light before arrival')
            self.black += 1
        if any(output) and self.lit is None:
            self.lit = t
        if c.phase == 'read':
            guard(a.torque == [1]*5 and diff(a.pos,DESK)<=22, 'unverified virtual return')
            self.desk = t

    def result(self):
        guard(self.light.arm.phase == 'complete' and self.black and
              self.raised is not None and self.lit is not None and self.desk is not None and
              self.raised < self.lit < self.desk, 'bad virtual event order')
        return dict(black_frames=self.black, raised_s=round(self.raised,3),
                    first_light_s=round(self.lit,3), desk_held_s=round(self.desk,3))


def run():
    with contextlib.redirect_stdout(sys.stderr):
        return preview(OBSERVED, Watch)


if __name__ == '__main__':
    print(json.dumps(run(), indent=2))
