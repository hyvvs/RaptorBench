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

    def observe(self,p):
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

    def airspeed(self,p,relative,velocity,gap,error,desired,course):
        """Use measured closing rate even with headwind. No wind double counting."""
        rate=range_rate(p,relative,velocity)
        correction=.22*gap+.65*rate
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
                    stable_drift=self.trust)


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
