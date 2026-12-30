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
        self._reset_response()

    def _reset_response(self):
        self._track=None
        self._last_fix=None
        self._residual=0.
        self._settled=0.
        self.speed_bias=0.
        self.distance_bias=0.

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
            self._reset_response()
            if fix is not None:
                self._track=(fix.key,fix.encounter)
                self._last_fix=fix.t
            return .22*gap+.65*rate
        dt=fix.t-self._last_fix
        self._last_fix=fix.t
        self._settled=min(1.,self._settled+dt/.6)
        # A persistent offset is different from a noisy fix during a turn.
        # Only correct the part outside the range interval, on a stable,
        # uninterrupted track. Clear the correction at either speed limit.
        if (gap<=error or rate<-.35 or not self.trust or
                not limits.min_eas<previous.eas<limits.max_eas):
            self.distance_bias=0.
        elif dt>0:
            target=min(.5*limits.response_s*limits.slew, .12*(gap-error))
            self.distance_bias+=(target-self.distance_bias)*(-math.expm1(-dt/1.5))
        ceiling=min(.12*p.eas,.25*(limits.max_eas-limits.min_eas))
        lag=bounded(previous.eas-p.eas,-ceiling,ceiling)
        closing=-math.copysign(1.,gap)*rate
        if (abs(gap)<=error or gap*lag<=0 or closing>=.3 or
                not limits.min_eas<previous.eas<limits.max_eas or not self.trust):
            self._residual=0.
        elif dt>0:
            self._residual+=(lag-self._residual)*(1.-math.exp(-dt/1.5))
        self.speed_bias=.55*self._residual*bounded(1.-closing/.3,0.,1.)
        # The opening rate already includes wind and actual ground speed.
        # Approach rate matching gradually as fresh observations accumulate.
        # Increase gain only for the portion outside stereo uncertainty.
        beyond=math.copysign(max(0.,abs(gap)-error),gap)
        return (.22*gap+.65*rate+self._settled*(.15*beyond+.33*rate)
                +self.speed_bias+self.distance_bias)

    def airspeed(self,p,relative,velocity,gap,error,desired,course,*,
                 previous=None,fix=None,limits=None):
        """Use measured closing rate even with headwind. No wind double counting."""
        rate=range_rate(p,relative,velocity)
        correction=self._feedback(p,gap,error,rate,previous,fix,limits)
        # The measured rate includes ground drift now. Account only for a
        # potential increase in tailwind after changing course. Never raise
        # the request based solely on an estimated wind.
        turn=math.remainder(course-math.atan2(p.east_mps,p.north_mps),math.tau)
        if correction>0:
            e,n=self.drift
            along=lambda a:e*math.sin(a)+n*math.cos(a)
            if self.trust:
                correction=max(0.,correction-max(0.,along(course)-along(course-turn)))
            # Dampen acceleration in gusts, rapid turns and uncertain range.
            correction/=1.+self.variation/max(p.eas,1.)+min(1.,abs(turn)) + error/desired
        return p.eas+correction,rate

    def report(self):
        return dict(drift_east_north_mps=self.drift,drift_spread_mps=self.variation,
                    stable_drift=self.trust,speed_bias_mps=self.speed_bias,
                    distance_bias_mps=self.distance_bias)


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
