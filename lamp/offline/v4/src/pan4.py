"""V4 horizontal tracking. Produces one bounded goal, never touches the bus."""
import math

from center_follow import CenterFollow, LEFT, RIGHT, MAX_A, MAX_J, MAX_V, s_curve
from lamp_arm import clamp


def edge_speed(distance):
    """Reserve travel for jerk, request filtering and integer position feedback."""
    # Solve d = v * delay + v**2 / (2 * MAX_A). The linear taper near
    # the end keeps the rounding and compliance correction out of the stop.
    d = max(0., distance - 2.)
    reserve = MAX_A * (MAX_A / MAX_J + .18)
    return min(MAX_V, 1.45 * d, math.sqrt(reserve**2 + 2 * MAX_A * d) - reserve)


class PanFollow(CenterFollow):
    def reset(self):
        super().reset()
        self.invalid_stamp = -math.inf
        self.remaining = math.inf
        self.loss = None
        self.brake = ''

    def stop_motion(self):
        super().stop_motion()
        self.loss = None
        self.brake = ''

    def missed(self, t, stamp):
        # An invalid or repeated camera frame must never renew the last
        # accepted observation or restart an in-progress stop.
        if self.stamp is not None and self.stamp < stamp <= t:
            self.invalid_stamp = max(self.invalid_stamp, stamp)

    def see(self, t, stamp, pair):
        if pair is None:
            self.missed(t, stamp)
        elif stamp > self.invalid_stamp:
            super().see(t, stamp, pair)

    def drive(self, a, t, remaining=math.inf):
        self.remaining = remaining
        # Keep the original PD, timing-gap reset and absolute .42 s cutoff.
        return super().drive(a, t)

    def _brake_loss(self, dt, v, acc):
        # A sudden loss at cruise leaves less time than a nominal S stop.
        # Apply a decreasing speed ceiling inside the existing watchdog.
        # The fallback can brake harder than the normal acceleration ramp.
        if self.loss is None:
            self.loss = (self.last - dt, self.velocity)
        start, speed = self.loss
        duration = self.stamp + .40 - start
        u = clamp((self.last - start) / duration, 0., 1.) if duration > 0 else 1.
        ceiling = speed * (1. - u*u*(3. - 2.*u))
        bounded = clamp(v, min(0., ceiling), max(0., ceiling))
        if bounded == 0:
            return 0., 0.
        if bounded != v and dt > 0:
            # Re-enter the ordinary S ramp without an acceleration spike or
            # unwanted reversal when the target reappears late in the stop.
            limit = min(MAX_A, math.sqrt(2. * MAX_J * abs(bounded)))
            acc = clamp((bounded - self.velocity) / dt, -limit, limit)
        return bounded, acc

    def _ramp(self, a, dt, desired, apply):
        if self.recentering:
            return super()._ramp(a, dt, desired, apply)
        pos, goal = a.pos[0], a.goal[0]
        lag = abs(pos - goal)
        internal = abs(a.feedback[0][0] - goal) if getattr(a, 'feedback', None) else 0
        allowed = MAX_V * clamp(min((22 - lag) / 6., (13 - internal) / 4.), 0., 1.)
        # Let the normal jerk-limited ramp settle before switching to a
        # gesture or return path. Continue to consume observations meanwhile.
        end = .8 * MAX_A * max(0., self.remaining - .36)
        cap = min(allowed, end)
        lo = -min(cap, edge_speed(goal - RIGHT))
        hi = min(cap, edge_speed(LEFT - goal))
        lost = (self.invalid_stamp > self.stamp or self.last - self.stamp >= .21
                or self.last - self.received >= .11)
        self.brake = ('loss' if lost else 'timeout' if end < MAX_V else
                      'edge' if desired < lo or desired > hi else '')
        if not lost:
            self.loss = None
        if not apply or lost:
            self.request = 0.
        else:
            desired = clamp(desired, lo, hi)
            tau = .080 if abs(desired) < 34 and self.velocity * desired > 0 else .045
            self.request += (1. - math.exp(-dt / tau)) * (desired - self.request)
        self.request = clamp(self.request, lo, hi)
        v, acc = s_curve(self.velocity, self.acceleration, self.request, dt)
        if lost:
            v, acc = self._brake_loss(dt, v, acc)
        self.velocity, self.acceleration = v, acc

        # Same three-tick packet, feedback and calibration backstops as V3.
        if getattr(a, 'pan_acc', None) == 20 and not a.hold and lag < 15 and internal < 8:
            path = self.servo_filter.path
            if path is None or abs(path - goal) > 3:
                path = goal
            q = self.servo_filter.step(a, self.last, clamp(path + v * dt, RIGHT, LEFT))
            self.fraction = 0.
        else:
            self.servo_filter.reset()
            self.fraction += v * dt
            step = clamp(round(self.fraction), -3, 3)
            self.fraction -= step
            q = clamp(goal + step, RIGHT, LEFT)
        if abs(q - pos) > 23 or internal >= 13:
            self.stop_motion()
            return goal
        if (q == LEFT and v > 0) or (q == RIGHT and v < 0):
            self.stop_motion()
        return q

    def report(self):
        return dict(super().report(), control='PD-S4', brake=self.brake)
