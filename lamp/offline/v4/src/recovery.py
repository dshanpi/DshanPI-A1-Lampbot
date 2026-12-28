"""Path-clock recovery after independent voltage rechecks."""
from bisect import bisect_right
from math import sqrt
from trajectory4 import AMAX, JMAX, TJ, jerk_ramp


class Recovery:
    def __init__(self):
        self.held=None
        self.ramp=None
        self.cruise_duration=None
        self.awaiting_write=False
    def pause(self,up,goal,actual):
        if self.held is None:
            self.held=(up,tuple(goal),actual[2])
        self.ramp=None
        self.cruise_duration=None
        self.awaiting_write=False

    def start_cruise(self, path, elapsed):
        # Prove that no joint changes nominal velocity during this restart.
        segment = bisect_right(path.knots, elapsed) - 1
        if not 0 <= segment < len(path.velocity) or elapsed < path.knots[segment] + path.width:
            return
        slope = 1 / (1 - TJ)
        curvature = slope / TJ
        duration = max(.84, slope / 1.8)
        for velocity, acceleration, jerk in zip(path.velocity[segment], AMAX, JMAX):
            duration = max(duration, abs(velocity)*slope/acceleration, sqrt(abs(velocity)*curvature/jerk))
        # The integrated velocity ramp covers half its duration in path time.
        # Include one complete update for the last frame straddling its end.
        if elapsed + duration/2 + .026 <= path.knots[segment + 1]:
            self.cruise_duration = duration
            self.cruise_elapsed = 0.

    def cruise_step(self, now, dt, requested_rate):
        if requested_rate < 1.:
            self.cruise_duration = None
        duration = self.cruise_duration
        if duration is None:
            return None
        old = self.cruise_elapsed
        new = old if now == self.ramp else old + dt
        rate, area = jerk_ramp(new / duration)
        advance = duration * (area - jerk_ramp(old / duration)[1])
        self.cruise_elapsed = new
        if new >= duration:
            self.cruise_duration = None
        return rate, advance

    def ceiling(self,now,goal,pos,load,path=None,elapsed=0.,*,supported_stationary=False):
        if self.held is not None:
            up,original,anchor=self.held
            if tuple(goal)!=original:
                raise RuntimeError('goal changed during recheck')
            if up:
                if pos[2]>anchor+1:
                    raise RuntimeError('elbow reversed during recheck')
                if not supported_stationary and pos[2]-goal[2]>=44 and load[2]>=352 and anchor-pos[2]<2:
                    raise RuntimeError('loaded elbow stationary after recheck')
            self.ramp=now
            self.held=None
            if path is not None:
                self.start_cruise(path, elapsed)
        if self.ramp is None:return 1.
        # Bound the path rate, with zero slope and curvature at both ends.
        u=min(1.,max(0.,(now-self.ramp)/.84))
        return u**3*(10.+u*(-15.+6.*u))
