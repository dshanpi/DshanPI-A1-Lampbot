"""Embedded shoulder and pitch-wrist speeds for a sampled V4 pose curve."""
from math import ceil

from servo import SceneSpeeds
from trajectory4 import CAPS

FLOOR = 20  # Earlier loaded Glide path, in encoder ticks per second.
# Allow travel by one count at the slowest command plus one control period
# to observe it. The pose planner caps each effective period at 26 ms.
REFERENCE_WINDOW = 1/FLOOR + .026


class ArrivalSpeeds:
    def __init__(self, goal, t):
        self.goal = tuple(goal)
        self.previous_time = t
        self.command_time = {axis:t for axis in (2,4)}
        self.reference = {axis:None for axis in (2,4)}
        self.lag = {axis:0 for axis in (2,4)}
        self.wait_since = {axis:None for axis in (2,4)}
        self.catch_up = {axis:False for axis in (2,4)}

    def observe(self, t, goal, feedback):
        # Arm.check has verified position/time/speed register readback before
        # this sample. A changed goal therefore went out on the previous tick.
        for axis in (2,4):
            k = axis-1
            ref = feedback[k][0]
            changed = self.goal[k] != goal[k]
            if changed:
                self.command_time[axis] = self.previous_time
            gap = goal[k]-ref
            prev = self.reference[axis]
            if gap == 0:
                self.wait_since[axis] = None
            elif prev is None or self.wait_since[axis] is None:
                self.wait_since[axis] = self.command_time[axis] if changed else t
            elif (ref-prev)*gap > 0 or self.lag[axis]*gap < 0:
                self.wait_since[axis] = t
            overdue = self.wait_since[axis] is not None and t-self.wait_since[axis] >= REFERENCE_WINDOW
            if abs(gap) >= 3 or overdue:
                self.catch_up[axis] = True
            elif changed and abs(gap) <= 1:
                self.catch_up[axis] = False
            self.reference[axis] = ref
            self.lag[axis] = gap
        self.goal = tuple(goal)
        self.previous_time = t

    def caps(self, target, velocity, scale, t):
        caps = SceneSpeeds(CAPS)
        for axis in (2,4):
            k = axis-1
            ticks = abs(target[k]-self.goal[k])
            elapsed = t-self.command_time[axis]
            if not ticks or self.catch_up[axis] or elapsed <= 0:
                continue
            # Two independently rounded targets contribute up to one tick of
            # displacement error. Avoid turning a one-tick/20 ms packet into
            # a spurious 50 ticks/s demand during a much slower trajectory.
            displacement_rate = max(0,ticks-1)/elapsed
            curve_rate = abs(velocity[k])*scale
            # One count was common on the measured stock-speed path. Recover
            # a second count over the same travel/readback window. A larger
            # or unchanging deficit uses the original ceiling above.
            catch_rate = max(0,abs(self.lag[axis])-1)/REFERENCE_WINDOW
            caps[axis] = min(CAPS[axis], ceil(max(FLOOR,curve_rate,displacement_rate)+catch_rate))
        return caps
