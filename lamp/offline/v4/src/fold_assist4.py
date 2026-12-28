"""Measured shoulder-assisted cold exit, using the cold owner's existing bus."""
from collections import deque

import assist4
import climb4
import raised4
import unweight4
from exit4 import identified
from lamp_arm import guard
from powerwatch4 import IDS


def measured_entry(h):
    # Keep ordinary inward travel when the elbow follows its target. At the
    # known plateau use the same full five-axis envelope as the measured
    # shoulder relief, including reference, load, alarm and torque checks.
    if h['goals'] != assist4.START or not 3144 <= h['ticks'][2] <= 3146:
        return False
    if any(r[0]!=q or r[1] or r[5] for r,q in zip(h['feedback'],assist4.START)):
        return False
    assist4.check(h,1035,initial=True)
    guard(min(h['volts'])>=5., 'shoulder assist entry voltage')
    return True


def proceed(arm, entry):
    guard(tuple(arm.ids)==IDS and arm.present==set(IDS) and not arm.inward_complete
          and identified(arm.start) and arm.goal==assist4.START
          and measured_entry(entry), 'unverified cold assist entry')
    fd, publish, cancel = arm.fd, arm.publish, arm.cancel
    # Each do() samples its own starting posture and has its own settling and
    # voltage checks. An interruption propagates to the existing hold handler.
    assist4.Relief(fd,publish,cancel).do()
    climb4.Relief(fd,publish,cancel,climb4.START).do(handoff_to_shoulder=True)

    settled = deque(maxlen=15)
    def record(h, phase):
        publish(h,phase)
        if phase=='shoulder':
            settled.append(h)

    unweight4.Relief(fd,record,cancel).do()
    guard(len(settled)==15,'missing shoulder hold feedback')
    for h in settled:
        raised4.confirm(h,assist4.CAP)
    raised4.verify_raised_hold(arm)
