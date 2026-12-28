"""V4 horizontal tracking. Produces one bounded goal, never touches the bus."""
import math

from center_follow import CenterFollow, GAIN, LEFT, RIGHT, MAX_A, MAX_J, MAX_V, s_curve
from lamp_arm import clamp
from pan_damping import PanCompliance


def reverse_crawl_blend(velocity):
    speed=-velocity
    return clamp(min((speed-3.)/5.,(18.-speed)/4.),0.,1.)


class TravelPan(PanCompliance):
    """Retain the floating path and advance the servo reference in travel direction."""
    def reset(self):
        super().reset()
        self.crawl_tick=None

    def reverse_crawl(self,a,path,speed):
        # Compensate breakaway at the measured shaft. As velocity picks up,
        # let the position error shrink instead of storing another burst.
        latest=getattr(a,'crawl_position',None)
        pos=a.pos[0] if latest is None else latest
        old=a.goal[0]
        rate=self.rate+clamp(16.*(pos-a.pos[0]),-24.,24.)
        if pos!=self.crawl_tick:
            self.crawl_tick=pos
            self.tick_time=self.stamp
        # Build preload over one expected encoder count. Once the shaft
        # moves, ease the periodic correction and damp its measured speed.
        due=clamp((self.stamp-self.tick_time)*abs(speed),0.,1.)
        pulse=(1.+1.4*due)*reverse_crawl_blend(speed)*math.sin(self.stamp*math.tau*9.)
        effort=1.55+4.65*due+.65*(pos-path)+.18*min(0.,rate-speed)
        target=pos-clamp(effort-pulse,-2.4,7.)
        target=round(clamp(target,path-5.5,path+2.))
        return clamp(clamp(target,old-2,old+2),RIGHT,LEFT)

    def step(self,a,t,path):
        prior=self.path
        stamp=self.stamp
        prior_pos=getattr(self,'measured_pan',a.pos[0])
        self.measured_pan=a.pos[0]
        q=super().step(a,t,path)
        if prior is None or stamp is None or not .010<=t-stamp<=.040:
            self.rate=0.
            self.crawl_tick=None
            return q
        delta=path-prior
        if abs(delta)<.03:
            old=a.goal[0]
            self.crawl_tick=None
            if delta==0:return old
            return clamp(q,old,old+1) if delta>0 else clamp(q,old-1,old)
        # The drive needs a target ahead of its moving internal reference.
        # Bound the lead in encoder counts in both directions.
        speed=delta/(t-stamp)
        dt=t-stamp
        previous_rate=getattr(self,'rate',0.)
        self.rate=previous_rate+(a.pos[0]-prior_pos-previous_rate*dt)/(.070+dt)
        if -18.<=speed<=-3.:
            return self.reverse_crawl(a,path,speed)
        self.crawl_tick=None
        if 3.<=speed<=18.:
            # Stream pairs of counts at the planned motor speed. The
            # reference stays ahead between packets, including at 12/s.
            old=a.goal[0]
            lead=clamp(.30*speed,-5.,5.)
            dest=round(path+lead)
            return min(old+2,LEFT) if dest-old>=2 else old
        step=3 if abs(speed)>90. and abs(a.goal[0]-a.pos[0])<12 else 2
        if speed>0:
            return clamp(q,a.goal[0],min(LEFT,a.goal[0]+step))
        lead=clamp(.085*speed,-2.5,2.5)
        old=a.goal[0]
        # In the slower direction, blend measured speed damping into the
        # normal position compensation as the sweep reaches cruise speed.
        blend=clamp((abs(speed)-30.)/14.,0.,1.)
        trim=clamp(.10*(speed-self.rate),-3.,3.)
        q=round(path+lead+(1.-blend)*trim+blend*(q-path))
        q=clamp(q,old-step,old)
        return clamp(q,RIGHT,LEFT)


def edge_speed(distance,vmax=MAX_V,amax=MAX_A,jmax=MAX_J):
    """Reserve travel for jerk, request filtering and integer position feedback."""
    # Solve d = v * delay + v**2 / (2 * MAX_A). The linear taper near
    # the end keeps the rounding and compliance correction out of the stop.
    d = max(0., distance - 2.)
    reserve = amax * (amax / jmax + .18)
    return min(vmax, 1.45 * d, math.sqrt(reserve**2 + 2 * amax * d) - reserve)


class PanFollow(CenterFollow):
    max_acceleration=MAX_A
    max_jerk=MAX_J
    missed_grace=0.

    def reset(self):
        super().reset()
        self.servo_filter=TravelPan()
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
            limit = min(self.max_acceleration, math.sqrt(2. * self.max_jerk * abs(bounded)))
            acc = clamp((bounded - self.velocity) / dt, -limit, limit)
        return bounded, acc

    def _ramp(self, a, dt, desired, apply):
        if self.recentering:
            return super()._ramp(a, dt, desired, apply)
        pos, goal = a.pos[0], a.goal[0]
        lag = abs(pos - goal)
        internal = abs(a.feedback[0][0] - goal) if getattr(a, 'feedback', None) else 0
        allowed = self.max_speed * clamp(min((22 - lag) / 6., (13 - internal) / 4.), 0., 1.)
        # Let the normal jerk-limited ramp settle before switching to a
        # gesture or return path. Continue to consume observations meanwhile.
        end = .8 * self.max_acceleration * max(0., self.remaining - .36)
        cap = min(allowed, end)
        limits=(self.max_speed,self.max_acceleration,self.max_jerk)
        lo = -min(cap, edge_speed(goal - RIGHT,*limits))
        hi = min(cap, edge_speed(LEFT - goal,*limits))
        age=self.last-self.stamp
        gap=self.invalid_stamp>self.stamp or self.last-self.received>=.11
        lost=(age>=.21 or self.last-self.received>=.17 or
              (gap and (self.loss is not None or
                        (abs(self.velocity)>=30. and self.last-self.received>=self.missed_grace))))
        self.brake = ('loss' if lost else 'gap' if gap else 'timeout' if end < self.max_speed else
                      'edge' if desired < lo or desired > hi else '')
        if not lost:
            self.loss = None
        if gap and not lost:
            # One missing camera frame supplies no new target. Ease the
            # existing velocity towards rest without restarting the S ramp.
            self.request=self.velocity*math.exp(-dt/.095)
        elif not apply or lost:
            self.request = 0.
        else:
            desired = clamp(desired, lo, hi)
            slow = clamp((34.-abs(desired))/20.,0.,1.)
            tau = .045 + .105*slow
            self.request += (1. - math.exp(-dt / tau)) * (desired - self.request)
        self.request = clamp(self.request, lo, hi)
        v, acc = s_curve(self.velocity, self.acceleration, self.request, dt,*limits)
        if lost:
            v, acc = self._brake_loss(dt, v, acc)
        elif gap:
            v=clamp(v,min(0.,self.velocity),max(0.,self.velocity))
            if v==self.velocity:acc=0.
        self.velocity, self.acceleration = v, acc

        # Same three-tick packet, feedback and calibration backstops as V3.
        if getattr(a, 'pan_acc', None) == 20 and not a.hold and lag < 15 and internal < 8:
            path = self.servo_filter.path
            if path is None or abs(path - goal) > getattr(self.servo_filter,'path_window',6):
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

class WalkingTravelPan(PanCompliance):
    """A continuous velocity-dependent lead as the base changes direction."""
    lead_limit=4.
    path_window=11
    assist=False

    def reset(self):
        super().reset()
        self.last_position=None
        self.shaft_rate=0.
        self.breakaway_trim=0.
        self.packet_rate=None
        self.path_rate=0.
        self.command=None

    def step(self,a,t,path):
        previous=self.path
        stamp=self.stamp
        compensated=super().step(a,t,path)
        goal=a.goal[0]
        position=a.pos[0]
        last_position=self.last_position
        self.last_position=position
        if last_position is None or stamp is None or not .010<=t-stamp<=.040:
            self.shaft_rate=self.path_rate=0.
            self.packet_rate=None
            self.command=float(goal)
            return goal
        if round(self.command)!=goal:
            self.command=float(goal)
        dt=t-stamp
        velocity=(path-previous)/dt
        acceleration=clamp((velocity-self.path_rate)/dt,-184.,184.)
        self.path_rate=velocity
        self.shaft_rate+=(position-last_position-self.shaft_rate*dt)/(.060+dt)
        rate=self.shaft_rate if self.packet_rate is None else self.packet_rate
        self.packet_rate=rate+(position-last_position-rate*dt)/(.025+dt)
        if abs(velocity)<.1:
            return goal
        direction=math.copysign(1.,velocity)
        # Take up the change in load as the planned velocity crosses zero.
        lead=4.*math.tanh((velocity+.07*acceleration)/16.)
        extra=0.
        if self.assist:
            # Keep a rolling reference ahead of a stationary shaft. Fade
            # the correction as soon as measured motion reaches demand.
            deficit=abs(velocity)-max(0.,direction*self.shaft_rate)
            blend=clamp((deficit-5.)/24.,0.,1.)
            needed=direction*(position-path)+8.5
            extra=direction*blend*clamp(needed-direction*lead,0.,6.)
        tau=.045 if extra*self.breakaway_trim<=0 or abs(extra)>abs(self.breakaway_trim) else .17
        self.breakaway_trim+=dt/(tau+dt)*(extra-self.breakaway_trim)
        lead+=self.breakaway_trim
        offset=clamp(lead+.25*(compensated-round(path)),-self.lead_limit,self.lead_limit)
        delta=abs(path-previous)
        # Keep sending a moving reference as the shaft breaks loose.
        # Removing the entire preload in one frame used to park the motor
        # target for several packets while the planned path kept advancing.
        advance=direction*(path+offset-self.command)
        increment=clamp(advance,.75*delta,delta+min(.85,40.*dt))
        command=clamp(self.command+direction*increment,goal-3,goal+3)
        self.command=clamp(command,RIGHT,LEFT)
        return round(self.command)


class WalkingPan(PanFollow):
    """Tuned for the powered demo's 50 Hz loop and bounded synchronous pan writes."""
    max_speed=108.
    max_acceleration=184.
    max_jerk=960.
    # Briefly coast down on one dropped pose, before committing to the
    # loss ramp. Neither a missing nor a duplicate frame extends the deadline.
    missed_grace=.115

    def reset(self):
        super().reset()
        self.servo_filter=WalkingTravelPan()

    def see(self,t,stamp,pair):
        before=self.stamp
        previous_key=self.key
        super().see(t,stamp,pair)
        if self.stamp==before or pair is None:
            return
        # Estimate the target bearing at capture time, removing the turn of
        # the camera before differentiating successive positions.
        world=self.goal_at_frame-self.raw/GAIN
        if previous_key!=self.key or before is None or stamp-before>.32 or self.hit_count<=1:
            self.world_rate=0.
            self.world_acceleration=0.
            self.world=world
        else:
            dt=stamp-before
            # A pair of discrete observer poles keeps position and speed
            # on one clock. A noisy landmark cannot flip the speed estimate
            # as abruptly as differentiating two neighbouring frames.
            pole=math.exp(-dt/.12)
            predicted=self.world+self.world_rate*dt
            residual=world-predicted
            self.world=predicted+(1.-pole*pole)*residual
            prior_rate=self.world_rate
            self.world_rate=clamp(prior_rate+(1.-pole)**2*residual/dt,-150.,150.)
            acceleration=clamp((self.world_rate-prior_rate)/dt,-140.,140.)
            self.world_acceleration+=dt/(.22+dt)*(acceleration-self.world_acceleration)

    def _ramp(self,a,dt,desired,apply):
        # Recentering uses the base controller's tighter path rebase window.
        self.servo_filter.lead_limit=2.5 if self.recentering else 9.
        fresh=(not self.recentering and self.stamp is not None and
               self.last-self.stamp<=.30 and self.last-self.received<.19 and
               self.hit_count>=3 and hasattr(self,'world'))
        self.servo_filter.assist=(fresh and self.invalid_stamp<=self.stamp and self.remaining>.8)
        if fresh:
            v=self.world_rate+.18*self.world_acceleration
            if self.world_rate*self.world_acceleration<0.:
                # During braking, account for velocity-observer lag before
                # the acceleration-limited base reaches the turning point.
                v+=clamp(.13*self.world_acceleration,-12.,12.)
            # Quiet a stationary landmark while preserving walking speed.
            feed=v*(v*v/(v*v+9.))
            target=self.world+feed*min(.23,self.last-self.stamp+.10)
            # Friction take-up changes the motor setpoint before the person
            # changes direction. Close the outer loop on the continuous path
            # so it does not brake in response to its own breakaway correction.
            path=self.servo_filter.path
            if path is None or abs(path-a.goal[0])>self.servo_filter.path_window:
                path=a.goal[0]
            trim=clamp(.40*(path-a.pos[0]),-4.,4.)
            e=target-path+trim
            # Add subject speed to the position correction so a person
            # crossing the centre does not cause a stop and restart.
            desired=feed+2.25*e
            apply=abs(e)>4. or abs(feed)>6.
        return super()._ramp(a,dt,desired,apply)
