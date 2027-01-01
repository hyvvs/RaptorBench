"""Small bounded guidance primitives. Units are m, s and radians in ENU.

Wind here is ground velocity minus the measured EAS proxy along the body.
This residual includes sideslip, pressure and timing errors. It may suppress
acceleration, but cannot provide clearance or expand aircraft limits.
"""
from collections import deque
from dataclasses import dataclass
import math


def bounded(a, lo, hi):
    return min(hi, max(lo, a))


def range_rate(p, relative, velocity):
    """Signed change in true 3D range, positive for increasing separation."""
    r = math.hypot(*relative)
    if r < 1e-6:
        return 0.
    return sum(a * (b-c) for a,b,c in zip(relative, velocity,
               (p.east_mps,p.north_mps,p.climb))) / r


class AirMotion:
    def __init__(self):
        self.samples=deque(maxlen=32)
        self.drift=(0.,0.)
        self.variation=0.
        self.trust=False
        self.clear_track()

    def clear_track(self):
        """Discard feedback tied to one uninterrupted series of observations."""
        self._track=None
        self._last_fix=None
        self._residual=0.
        self._settled=0.
        self.speed_bias=0.
        self.distance_bias=0.
        self._trend=0.
        self._reset_trim()
        self._shortfall_s=0.
        self._peak_alt=None
        self.height_guard=False
        self.height_weight=0.
        self.range_preview=0.
        self._headings=deque(maxlen=80)
        self._turn_vote=0.
        self.pace_adjustment=0.
        self._response=deque(maxlen=40)
        self.response_time=0.
        self.lag_limit=None
        self.speed_trend=None
        self.response_weight=0.
        self.line_adjustment=0.
        self.height_spent=0.
        self.wind_change=0.

    def _response_limit(self,p,previous,fix,gap,error,dt,limits):
        """Track persistent lag while the range exceeds the uncertainty band.

        A high request alone is not evidence that the motor has run out
        of power. Compare fresh pose pairs and account for height spent
        gaining speed. This can only lower demand, never change the envelope.
        """
        self.line_adjustment=0.
        self.wind_change=0.
        if (gap<=error or not self.trust or previous.eas-p.eas<1. or
                getattr(previous,'altitude',-math.inf)<p.alt or
                (self._response and p.stamp-self._response[-1][0]>.35)):
            self._response.clear()
            self.response_time=self.response_weight=self.height_spent=0.
            self.speed_trend=None
            self.lag_limit=None
            return
        # A new frame paired with the same pose, or a new pose paired
        # with the same frame, adds no evidence about speed response.
        if dt<=0 or (self._response and p.stamp<=self._response[-1][0]):
            return
        self._response.append((p.stamp,p.eas,p.alt,previous.eas-p.eas))
        self.lag_limit=None
        while p.stamp-self._response[0][0]>3.:
            self._response.popleft()
        start,initial,alt,_=self._response[0]
        self.response_time=p.stamp-start
        if self.response_time<1.5:
            return
        self.speed_trend=(p.eas-initial)/self.response_time
        self.height_spent=max(0.,alt-p.alt)
        avg_lag=sum(v[3] for v in self._response)/len(self._response)
        # Fade out the preference if speed recovers or the lag clears.
        stall=bounded(1.-self.speed_trend/max(.1,limits.slew*.35),0.,1.)
        lag=bounded((avg_lag-1.)/2.,0.,1.)
        target=lag*stall
        self.response_weight+=(target-self.response_weight)*(-math.expm1(-dt/.7))
        # Reduce outstanding demand only for an uncommanded loss of
        # height, keeping a response margin for changes in wind.
        loss=bounded(self.height_spent/limits.half_height_m,0.,1.)
        available=max(0.,limits.max_eas-p.eas)
        shoulder=min(available,max(limits.response_s*limits.slew*3.,.32*(limits.max_eas-limits.min_eas)))
        self.lag_limit=available-self.response_weight*loss*(available-shoulder)

    def efficient_course(self,preferred,line,gap,desired):
        """Limit wasted cross-track motion when ground speed cannot keep up.

        Blend only toward the current measured bearing, within the original
        sightline cone and before any geometry or separation checks.
        """
        weight=self.response_weight*bounded(gap/(.12*desired),0.,1.)
        change=math.remainder(line-preferred,math.tau)
        self.line_adjustment=weight*bounded(change,-.14,.14)
        return math.remainder(preferred+self.line_adjustment,math.tau)

    def observe(self,p):
        self.speed_bias=0.
        if self.samples and p.stamp<=self.samples[-1][0]:
            return
        fwd=p.eas*math.cos(p.pitch)
        self.samples.append((p.stamp,p.east_mps-fwd*math.sin(p.yaw),
                             p.north_mps-fwd*math.cos(p.yaw)))
        while p.stamp-self.samples[0][0]>2.:
            self.samples.popleft()
        n=len(self.samples)
        self.drift=tuple(sum(row[j] for row in self.samples)/n for j in (1,2))
        self.variation=math.sqrt(sum((e-self.drift[0])**2+(v-self.drift[1])**2
                                     for _,e,v in self.samples)/n)
        self.trust=(n>=5 and p.stamp-self.samples[0][0]>=.4
                    and self.variation<=max(.5,.12*p.eas) and abs(p.roll)<.5
                    and math.hypot(*self.drift)<p.eas)

    def _feedback(self,p,gap,error,rate,previous,fix,limits):
        """Estimate persistent speed shortfall only on a continuous, clean track.

        A filtered difference between requested and reported speed captures
        bias without integrating a growing distance error during saturation.
        Fade the bias as the gap closes, and clear it in the deadband.
        """
        if (previous is None or fix is None or limits is None or
                previous.state!="FOLLOW" or previous.track!=fix.key or
                self._track!=(fix.key,fix.encounter) or
                not 0<=fix.t-self._last_fix<=.35):
            self.clear_track()
            if fix is not None:
                self._track=(fix.key,fix.encounter)
                self._last_fix=fix.t
            return .22*gap+.65*rate
        dt=fix.t-self._last_fix
        self._last_fix=fix.t
        self._response_limit(p,previous,fix,gap,error,dt,limits)
        self._settled=min(1.,self._settled+dt/.6)
        self._trend+=(rate-self._trend)*(-math.expm1(-dt/.45))
        # A speed target above achievable level flight can cause PX4 to
        # trade altitude for airspeed. Detect a persistent shortfall on an
        # uncommanded descent. This is not a throttle or stall estimator.
        lag=previous.eas-p.eas
        altitude=getattr(previous,'altitude',None)
        if (gap<=error or lag<(1. if self.height_guard else 2.) or
                altitude is None or altitude<p.alt):
            self._shortfall_s=0.
            self._peak_alt=None
            self.height_guard=False
            self.height_weight=0.
        elif dt>0:
            self._shortfall_s+=dt
            self._peak_alt=p.alt if self._peak_alt is None else max(p.alt,self._peak_alt)
            band=limits.half_height_m
            lost=self._peak_alt-p.alt
            if self._shortfall_s>=2. and (self.height_guard or lost>=.25*band):
                # Estimate sag through the time needed to unwind the
                # outstanding speed request. Retain the larger of recent
                # mean and instantaneous descent. This never grants clearance.
                unwind=limits.response_s+lag/limits.slew
                fall=max(-p.climb,lost/self._shortfall_s)
                room=p.alt-(limits.low_amsl+band)-fall*unwind
                # Taper from four half-bands of remaining room to full
                # correction at two. Release gradually as height recovers.
                strength=bounded((4.*band-room)/(2.*band),0.,1.)
                self.height_weight=max(strength,self.height_weight-.3*dt)
                self.height_guard=self.height_weight>0.
        # A persistent offset is different from a noisy fix during a turn.
        # Only correct the part outside the range interval, on a stable,
        # uninterrupted track. Clear the correction at either speed limit.
        if (gap<=error or rate<-.35 or not self.trust or self.height_guard or
                not limits.min_eas<previous.eas<limits.max_eas):
            self.distance_bias=0.
        elif dt>0:
            target=min(.5*limits.response_s*limits.slew, .12*(gap-error))
            self.distance_bias+=(target-self.distance_bias)*(-math.expm1(-dt/1.5))
        ceiling=min(.12*p.eas,.25*(limits.max_eas-limits.min_eas))
        lag=bounded(previous.eas-p.eas,-ceiling,ceiling)
        closing=-math.copysign(1.,gap)*rate
        if (abs(gap)<=error or gap*lag<=0 or closing>=.3 or self.height_guard or
                not limits.min_eas<previous.eas<limits.max_eas or not self.trust):
            self._residual=0.
        elif dt>0:
            self._residual+=(lag-self._residual)*(1.-math.exp(-dt/1.5))
        self.speed_bias=.55*self._residual*bounded(1.-closing/.3,0.,1.)
        # The opening rate already includes wind and actual ground speed.
        # Approach rate matching gradually as fresh observations accumulate.
        # Increase gain only for the portion outside stereo uncertainty.
        beyond=math.copysign(max(0.,abs(gap)-error),gap)
        self._wind_feedback(p,previous,gap,error,rate,dt,limits)
        return (.22*gap+.65*rate+self._settled*(.15*beyond+.33*rate)
                +self.speed_bias+self.distance_bias+self.range_trim-self.accel_damping)

    def _reset_trim(self):
        self._lag_trim=0.
        self._last_speed=None
        self._accel=0.
        self.accel_damping=0.
        self.range_trim=0.

    def _wind_feedback(self,p,previous,gap,error,rate,dt,limits):
        """Respond to measured lag and acceleration as ground drift changes.

        Wind is already present in the measured range rate. Learn a small
        speed offset from sustained lag without integrating the range error.
        Dampen the demand when the aircraft is gaining speed and closing.
        """
        if (gap<=error or not self.trust or self.height_guard or
                not limits.min_eas<previous.eas<limits.max_eas):
            self._reset_trim()
            return
        if self._last_speed is None or p.stamp-self._last_speed[0]>.35:
            self._reset_trim()
            self._last_speed=(p.stamp,p.eas)
            return
        stamp,eas=self._last_speed
        elapsed=p.stamp-stamp
        if elapsed>0. and dt>0.:
            budget=limits.slew*limits.response_s
            lag=bounded(previous.eas-p.eas,0.,budget)
            self._lag_trim+=(lag-self._lag_trim)*(-math.expm1(-dt/1.5))
            self._accel+=((p.eas-eas)/elapsed-self._accel)*(-math.expm1(-elapsed/.7))
            self._last_speed=(p.stamp,p.eas)
        # Withdraw the trim as the gap closes, height drops or the
        # aircraft is accelerating fast enough to catch up on its own.
        scale=self._settled*bounded((gap-error)/max(1.,error),0.,1.)
        self.range_trim=0.
        if (rate>=-.35 and not self.height_spent and p.climb>=-.15
                and previous.eas>p.eas):
            opening=bounded(1.+self._trend/.45,0.,1.)
            slow=bounded(1.5-self._accel/(.45*limits.slew),0.,1.)
            self.range_trim=.7*scale*self._lag_trim*opening*slow
        closing=bounded(-.1-self._trend,0.,1.)
        self.accel_damping=scale*closing*bounded(self._accel,0.,.5*limits.slew)

    def airspeed(self,p,relative,velocity,gap,error,desired,course,*,
                 previous=None,fix=None,limits=None):
        """Use measured closing rate even with headwind. No wind double counting."""
        rate=range_rate(p,relative,velocity)
        correction=self._feedback(p,gap,error,rate,previous,fix,limits)
        # Avoid continuing to add speed while the aircraft is already
        # closing. Include the time to unwind outstanding speed requests
        # through the slew limiter. Only use the closure supported by both
        # the latest fit and the filtered trend. Never accelerate on preview.
        self.range_preview=0.
        if (limits is not None and previous is not None and gap>error
                and self.trust and self._settled>=1. and max(rate,self._trend)<0.):
            unwind=max(0.,previous.eas-p.eas)/limits.slew
            lookahead=min(limits.horizon_m/limits.cruise_eas,
                          limits.response_s+unwind+max(0.,p.stamp-fix.t))
            self.range_preview=min(gap,-max(rate,self._trend)*lookahead)
            correction-=.37*self.range_preview
        if self.height_guard:
            # Follow actual airspeed down instead of holding a saturated
            # request. Downstream slew, floors and flight checks still apply.
            reserve=bounded(3.*limits.response_s*limits.slew,1.,2.)
            excess=max(0.,limits.max_eas-p.eas-reserve)
            correction=min(correction,reserve+(1.-self.height_weight)*excess)
        # The measured rate includes ground drift now. Account only for a
        # potential increase in tailwind after changing course. Never raise
        # the request based solely on an estimated wind.
        turn=math.remainder(course-math.atan2(p.east_mps,p.north_mps),math.tau)
        if correction>0:
            e,n=self.drift
            along=lambda a:e*math.sin(a)+n*math.cos(a)
            if self.trust:
                self.wind_change=along(course)-along(course-turn)
                correction=max(0.,correction-max(0.,self.wind_change))
            # Dampen acceleration in gusts, rapid turns and uncertain range.
            correction/=1.+self.variation/max(p.eas,1.)+min(1.,abs(turn)) + error/desired
            if self.lag_limit is not None:
                correction=min(correction,self.lag_limit)
        return p.eas+correction,rate

    def pace(self,preferred,line,course,p,velocity,previous,fix,gap,desired,limits,floor):
        """Prefer the outside of a sustained turn when further slowing is limited.

        Compare average observed velocity in two disjoint time windows.
        A time-weighted turn sign suppresses short bouts of noisy fits.
        Opposite turns reverse the sign. Missing evidence decays to zero.
        This is a preference before any path checks.
        """
        self.pace_adjustment=0.
        if not self.trust or previous is None or self._settled<1.:
            self._headings.clear()
            self._turn_vote=0.
            return preferred
        ve,vn,_=velocity
        samples=self._headings
        dt=fix.t-samples[-1][0] if samples else 0.
        if not samples or dt>0:
            samples.append((fix.t,ve,vn))
        while samples and fix.t-samples[0][0]>3.5:
            samples.popleft()
        deficit=-gap-fix.error
        if deficit<=0. or previous.eas>floor+limits.slew*limits.response_s:
            self._turn_vote=0.
            return preferred
        observation=0.
        if fix.t-samples[0][0]>=2.:
            def heading(rows):
                e=sum(v[1] for v in rows)
                n=sum(v[2] for v in rows)
                if math.hypot(e,n)>len(rows)*max(.5,2.*fix.error):
                    return math.atan2(e,n)
            before=heading([v for v in samples if fix.t-v[0]>=1.5])
            after=heading([v for v in samples if fix.t-v[0]<=1.2])
            if before is not None and after is not None:
                turn=math.remainder(after-before,math.tau)
                threshold=max(.04,2.*fix.error/desired)
                # Retain direction on a shallow turn near the decision
                # boundary, but require full evidence for a new direction.
                if turn*self._turn_vote<0. and abs(self._turn_vote)>.45:
                    threshold*=.65
                if threshold<abs(turn)<math.pi/2:
                    observation=-math.copysign(1.,turn)
        # Brief fluctuations around the turn threshold should not snap
        # the course back. Loss, change of track and reversal remain fast.
        if dt>0.:
            tau=bounded(2.*limits.response_s,.25,.85) if observation==0. else .25
            self._turn_vote+=(observation-self._turn_vote)*(-math.expm1(-dt/tau))
        strength=bounded((abs(self._turn_vote)-.45)/.4,0.,1.)
        if strength>0.:
            # Keep the existing sightline cone, including room for crab.
            side=math.copysign(1.,self._turn_vote)
            crab=math.remainder(course-p.yaw,math.tau)
            room=bounded(.35+side*crab,0.,.35)
            mix=strength*bounded(deficit/(.08*desired),0.,1.)
            offset=math.remainder(preferred-line,math.tau)
            self.pace_adjustment=mix*(side*room-offset)
        return preferred+self.pace_adjustment

    def report(self):
        return dict(drift_east_north_mps=self.drift,drift_spread_mps=self.variation,
                    speed_response_s=self.response_time,measured_acceleration_mps2=self.speed_trend,
                    response_limited=self.response_weight>.5,response_weight=self.response_weight,
                    height_spent_m=self.height_spent,lag_cap_mps=self.lag_limit,
                    line_adjustment_rad=self.line_adjustment,wind_change_mps=self.wind_change,
                    stable_drift=self.trust,speed_bias_mps=self.speed_bias,
                    distance_bias_mps=self.distance_bias,
                    range_trim_mps=self.range_trim,accel_damping_mps=self.accel_damping,
                    height_guard=self.height_guard,height_guard_fraction=self.height_weight,
                    range_preview_m=self.range_preview,
                    pace_adjustment_rad=self.pace_adjustment)


@dataclass(frozen=True)
class Lost:
    fix: object
    velocities: tuple
    # A previous position constrains admissible paths only. Never steer to it.
    def expanded(self,now,limits):
        spread=max((math.dist(a,b) for a in self.velocities for b in self.velocities),default=0.)
        return self.fix.error + max(0.,now-self.fix.t)*(limits.uncertainty_m/limits.response_s+spread)


def smoothed_course(old, proposed, dt, response):
    if old is None:
        return proposed
    alpha=1.-math.exp(-dt/max(.05,response*.5))
    return math.remainder(old+alpha*math.remainder(proposed-old,math.tau),math.tau)
