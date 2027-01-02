"""Conservative extra path exclusions from repeated Livox returns.

The independent static occupancy and visibility checks are always required.
No contact classifier or object ID is inferred. A series of nearest echoes
can come from different surfaces, so any projection may be spurious.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np
from shapely import intersects, prepare
from shapely.geometry import Point


@dataclass(frozen=True)
class Echo:
    east: float
    north: float
    error: float


@dataclass(frozen=True)
class Shadow:
    start: float
    end: float
    velocity: tuple[float, float]
    outline: object
    origin: tuple[float, float]
    growth: float
    error: float


def _circle(x, y, r):
    # The sides of GEOS's polygon must include the complete uncertainty disc.
    return Point(x, y).buffer(r / math.cos(math.pi / 48), quad_segs=12)


def _project(history, until):
    """Cover a constant-velocity hypothesis plus endpoint measurement error.

    For a position error e0 and e1 at either end of the observation baseline,
    the extrapolated error is bounded by e1 + t * (e0 + e1) / baseline.
    The convex hull of these end discs includes each intermediate disc.
    """
    t0, first = history[0]
    t1, last = history[-1]
    span = t1 - t0
    if len(history) < 4 or span < .25:
        return None
    dx, dy = last.east - first.east, last.north - first.north
    if math.hypot(dx, dy) <= first.error + last.error:
        return None  # Displacement is compatible with a fixed return.
    vx, vy = dx / span, dy / span
    for t, obs in history[1:-1]:
        fraction = (t-t0) / span
        if math.hypot(obs.east - first.east - fraction * dx,
                      obs.north - first.north - fraction * dy) > (
                (1-fraction)*first.error + fraction*last.error + obs.error):
            return None
    dt = until - t1
    error = last.error + dt * (first.error + last.error) / span
    a = _circle(last.east, last.north, last.error)
    b = _circle(last.east + vx*dt, last.north + vy*dt, error)
    outline = a.union(b).convex_hull
    prepare(outline)
    return Shadow(t1, until, (vx, vy), outline, (last.east,last.north),
                  (first.error+last.error)/span, last.error)


def _pairs(old, new):
    """Mutual nearest returns only. An ambiguity within either error disc
    restarts the motion history. A previous shadow remains until expiry.
    """
    if not old or not new:
        return {}
    a = np.array([(h[-1][1].east, h[-1][1].north) for h in old])
    b = np.array([(v.east, v.north) for v in new])
    errs_a = np.array([h[-1][1].error for h in old])
    errs_b = np.array([v.error for v in new])
    d = np.linalg.norm(a[:, None] - b, axis=2)
    lo = d - errs_a[:, None] - errs_b
    hi = d + errs_a[:, None] + errs_b
    i_best = d.argmin(axis=0)
    j_best = d.argmin(axis=1)
    pairs = {}
    for j, i in enumerate(i_best):
        if j != j_best[i]:
            continue
        if (np.count_nonzero(lo[:, j] <= hi[i, j]) == 1
                and np.count_nonzero(lo[i] <= hi[i, j]) == 1):
            pairs[j] = int(i)
    return pairs


def _possible(history, stamp, echoes):
    """Which measured echoes could continue the same constant-velocity line?

    The extrapolation is only a gate for matching. Never insert an inferred
    observation into a history or use a prediction to establish clearance.
    """
    t0, first = history[0]
    t1, last = history[-1]
    fraction = (stamp-t1)/(t1-t0)
    east = last.east + fraction*(last.east-first.east)
    north = last.north + fraction*(last.north-first.north)
    tolerance = last.error + fraction*(first.error+last.error)
    return [j for j, v in enumerate(echoes)
            if math.hypot(v.east-east,v.north-north) <= tolerance+v.error]


def _bridge(lost, echoes, links, stamp, until):
    """Additional vetoes after exactly one missing echo, never a lost scan.

    Require a unique match in both directions. A normal uninterrupted track
    always keeps its observation. A candidate still needs four actual samples
    passing the original displacement and line consistency tests.
    """
    eligible = [h for h in lost if stamp-h[-1][0] <= .25]
    choices = [_possible(h, stamp, echoes) for h in eligible]
    claimed = [0]*len(echoes)
    for matches in choices:
        for j in matches:
            claimed[j] += 1
    for history, matches in zip(eligible, choices):
        if len(matches) != 1:
            continue
        j = matches[0]
        if j in links or claimed[j] != 1:
            continue
        shadow = _project([*history, (stamp,echoes[j])], until)
        if shadow is not None:
            yield shadow


class MotionMap:
    """Track up to 72 unsmeared returns, one per native horizontal bin.

    Only negative evidence leaves this object. Old static contacts never
    disappear because a later return is moving or no longer detected.
    """
    def __init__(self):
        self.alert = None
        self.stamp = None
        self._now = None
        self._series = []
        self._lost = []
        self._active = {}
        self._orphaned = []
        self.shadows = ()
        self._outlines = np.empty(0, dtype=object)

    def update(self, stamp, echoes, now, seconds):
        if (not all(math.isfinite(x) for x in (stamp, now, seconds))
                or not 0 <= now-stamp <= .35 or seconds <= 0
                or not math.isfinite(now+seconds)
                or self._now is not None and now < self._now
                or self.stamp is not None and stamp <= self.stamp):
            raise ValueError("Invalid moving-contact clock.")
        if len(echoes) > 72 or any(
                not all(math.isfinite(x) for x in (v.east, v.north, v.error))
                or v.error <= 0 for v in echoes):
            raise ValueError("Invalid moving-contact measurements.")
        continuous = self.stamp is not None and stamp-self.stamp <= .25
        links = _pairs(self._series, echoes) if continuous else {}
        # A foreground return can disappear on one revolution even while
        # other sectors and the entire stream stay healthy. Keep one
        # opportunity to corroborate it independently of the ordinary fit.
        if continuous:
            self._orphaned.extend(_bridge(self._lost, echoes, links, stamp, now+seconds))
            matched = set(links.values())
            self._lost = [h[-3:] for i,h in enumerate(self._series)
                          if i not in matched and len(h)>=3 and
                          not _possible(h[-3:],stamp,echoes)]
        else:
            self._lost = []
        next_series, active = [], {}
        replaced = set()
        for j, obs in enumerate(echoes):
            i = links.get(j)
            hist = [] if i is None else self._series[i]
            hist = [v for v in hist[-9:] if stamp-v[0] <= .85]
            hist.append((stamp, obs))
            shadow = _project(hist, now + seconds)
            # A formerly stationary contact can start crossing, or a moving
            # one can change course. When the *whole* series no longer fits,
            # test successively shorter, uninterrupted tails. A tail still
            # needs the full displacement, time and consistency checks.
            # Keep the older forecast as well when the heading changes.
            if shadow is None:
                for start in range(1,len(hist)-3):
                    tail = hist[start:]
                    shadow = _project(tail, now + seconds)
                    if shadow is not None:
                        break
            else:
                replaced.add(i)
            next_series.append(hist)
            if shadow is not None:
                active[j] = shadow
        # Keep a forecast for the rest of its screened time if it was lost,
        # became ambiguous, or the new sample contradicted linear motion.
        self._orphaned.extend(v for i, v in self._active.items() if i not in replaced)
        self._orphaned = [s for s in self._orphaned if now <= s.end]
        self.alert = None
        self.stamp, self._now, self._series, self._active = stamp, now, next_series, active
        self.shadows = (*active.values(), *self._orphaned)
        if len(self.shadows) > 256:
            raise ValueError("Moving-contact capacity reached. Pilot take over.")
        self._outlines = np.array([s.outline for s in self.shadows], dtype=object)

    def blocks(self, corridor):
        return bool(self.shadows and intersects(self._outlines, corridor).any())

    def anticipate(self, p, limits, now):
        """A low-confidence crossing hint can rank turns, never certify them.

        A single pair well off the nose may be moving into the flight path.
        A full forecast still requires displacement beyond both error discs.
        Only use this hint if that test is likely to take longer than the
        minimum fit interval. Ambiguous associations do not supply a side.
        """
        self.alert=None
        if self.shadows or len(self._series)!=1 or len(self._series[0])<2:
            return
        history=self._series[0]
        t0,a=history[0]
        t1,b=history[-1]
        dt=t1-t0
        speed=math.hypot(p.east_mps,p.north_mps)
        if dt<.075 or not speed>0:
            return
        si,co=p.east_mps/speed,p.north_mps/speed
        x,y=b.east-p.east,b.north-p.north
        along,side=x*si+y*co,x*co-y*si
        cross=((b.east-a.east)*co-(b.north-a.north)*si)/dt
        width=limits.margin_m+2*limits.cell_m
        if (.85*limits.horizon_m<along<=limits.scan_range_m and abs(side)>width
                and side*cross<0 and .55*limits.uncertainty_m/limits.response_s<abs(cross)
                and abs(cross)*.25<a.error+b.error
                and abs(side+cross*(along/speed+now-t1))<width):
            self.alert=math.copysign(1.,-side)

    def continuing(self, course, side):
        """Only extend the turn preference for the same crossing direction."""
        if self._orphaned or len(self.shadows)!=1 or not self._active:
            return False
        ve,vn=self.shadows[0].velocity
        return (ve*math.cos(course)-vn*math.sin(course))*side>0.

    def conflict(self,corridor,p,limits,delta,now,*,braking=False):
        """Refine a broad overlap only for an uninterrupted fresh track."""
        if not self.blocks(corridor):
            return False
        if (len(self.shadows)!=1 or self._orphaned or not self._active
                or self._now!=now or self.stamp!=self.shadows[0].start):
            return True
        return not timed_clearance(self.shadows[0],p,limits,delta,now,braking=braking)


# Experimental ground-speed model, independent of the airspeed request
# slew rate. These constants require validation on any different aircraft.
LOSS_MPS2=1.5
SPEED_ALLOWANCE_MPS=.2


def steady_approach(poses,now):
    """Reject the braking model on sparse, stale or already decelerating data."""
    if not poses or not 0<=now-poses[-1].stamp<=.1:
        return False
    latest=poses[-1]
    speed=math.hypot(latest.east_mps,latest.north_mps)
    last=latest.stamp
    for p in reversed(poses):
        dt=latest.stamp-p.stamp
        if (not 0<=last-p.stamp<=.25 or not math.isfinite(speed)
                or not math.hypot(p.east_mps,p.north_mps)<=speed+SPEED_ALLOWANCE_MPS+LOSS_MPS2*dt):
            return False
        if dt>=.5:
            return True
        last=p.stamp
    return False


def continuing_response(commands, pose, side, now, limits):
    """Remaining delay for *holding* a measured roll-in on the same course.

    Three preceding, nearly identical avoidance requests must span at least
    two scans. Confirm that bank is actually building in the requested
    direction and that the measured ground track is turning that way. Never
    take credit for more than 100 ms or leave less than a command timeout.
    This is an empirical model of a continuing turn, not an acknowledgement.
    """
    if len(commands)<3 or side not in (-1,1) or not 0<=now-pose.stamp<=.05:
        return None
    history=list(commands)[-3:]
    last=history[-1][1]
    turn=side*math.remainder(last.course-math.atan2(pose.east_mps,pose.north_mps),math.tau)
    if not math.radians(30)<turn<math.pi/2:
        return None
    for t,cmd,p in history:
        if (cmd.state!='AVOID' or not 0<=t-p.stamp<=.05 or
                not abs(math.remainder(cmd.course-last.course,math.tau))<=math.radians(1)):
            return None
    times=[t for t,_,_ in history]+[now]
    points=[p for _,_,p in history]+[pose]
    if not all(.05<=b-a<=.15 for a,b in zip(times,times[1:])):
        return None
    if not all(.04<=b.stamp-a.stamp<=.16 and side*(b.roll-a.roll)>0
               for a,b in zip(points,points[1:])):
        return None
    prev=points[-2]
    if (side*prev.roll<=0 or side*pose.roll<math.radians(5) or
            side*(pose.roll-prev.roll)<math.radians(1) or
            not side*(prev.north_mps*pose.east_mps-prev.east_mps*pose.north_mps)>0):
        return None
    remaining=max(.25,limits.response_s-min(.1, (now-times[0])/3))
    return remaining if remaining<limits.response_s else None


def latest_arrival(station,initial,floor):
    """Time to a station when speed drops linearly, then stays at its floor."""
    a=LOSS_MPS2
    initial=np.maximum(initial,floor)
    braking_distance=(initial**2-floor**2)/(2*a)
    # Rationalised positive root avoids loss of precision near zero.
    while_slowing=2*station/(initial+np.sqrt(np.maximum(0.,initial**2-2*a*station)))
    at_floor=(initial-floor)/a+(station-braking_distance)/floor
    return np.where(station<=braking_distance,while_slowing,at_floor)


def timed_clearance(shadow,p,limits,delta,now,*,braking=False):
    """Bound the *whole* arc and rollout against a moving uncertainty disc.

    Default to the full constant-speed range. The optional braking model
    bounds travel time from measured speed, including a speed allowance,
    while retaining the same minimum EAS under current drift. Both models
    include every response delay up to response_s.
    """
    speed=math.hypot(p.east_mps,p.north_mps)
    slow=max(.1,speed+limits.min_eas-p.eas)
    age=now-shadow.start
    if (not 0<speed<=limits.max_ground or not 0<slow<=limits.max_ground
            or not 0<=age<=.35 or not abs(delta)<math.pi/2
            or now+limits.horizon_m/slow>shadow.end):
        return False
    si,co=p.east_mps/speed,p.north_mps/speed
    side=math.copysign(1.,delta)

    def frame(e,n):
        return side*(e*co-n*si),e*si+n*co

    x,y=frame(shadow.origin[0]-p.east,shadow.origin[1]-p.north)
    vx,vy=frame(*shadow.velocity)
    # Bin delay *distance*, with a boundary at the slowest full response.
    # A speed v can coast at most v * response_s before it has to turn.
    d=limits.response_s*np.r_[np.linspace(0,slow,6,endpoint=False),
                              np.linspace(slow,limits.max_ground,24)][None,:]
    s=np.linspace(0,limits.horizon_m,98)[:,None]
    s0,s1=s[:-1],s[1:]
    d0,d1=d[:,:-1],d[:,1:]

    def position(station,delay):
        z=np.maximum(station-delay,0.)
        angle=np.minimum(z/limits.radius_m,abs(delta))
        roll=z-limits.radius_m*angle
        return (limits.radius_m*(1.-np.cos(angle))+roll*np.sin(angle),
                station-z+limits.radius_m*np.sin(angle)+roll*np.cos(angle))

    # Both coordinates grow with distance. Delaying a turn reduces its
    # lateral travel and increases its forward travel for turns below 90°.
    xmin=position(s0,d1)[0]
    xmax=position(s1,d0)[0]
    ymin=position(s0,d0)[1]
    ymax=position(s1,d1)[1]
    t0=age+s0/limits.max_ground
    if braking and speed>slow:
        # If the delay distance has already been covered, the mean speed
        # up to that point must have reached at least d0 / response_s.
        # Under bounded deceleration this also bounds the subsequent
        # speed below by that mean minus LOSS_MPS2 * elapsed time.
        # Do not use a future delay distance before its station.
        initial=np.maximum(speed-SPEED_ALLOWANCE_MPS,
                           np.where(s0>=d0,d0/limits.response_s,0.))
        # Retain all earlier arrivals over the first second, including
        # transients faster than the assumed longer-term loss rate.
        t1=age+np.maximum(np.minimum(1.,s1/slow),latest_arrival(s1,initial,slow))
    else:
        t1=age+s1/np.maximum(slow,d0/limits.response_s)
    clear=np.zeros_like(xmin,dtype=bool)
    # Try separating directions from the box to the forecast. One direction
    # must separate BOTH endpoint discs from the box. Convexity then covers
    # the entire time interval, including between all the samples.
    for t in (t1,(t1+t0)*.5,t0):
        dx=x+vx*t
        dy=y+vy*t
        nx=dx-np.clip(dx,xmin,xmax)
        ny=dy-np.clip(dy,ymin,ymax)
        norm=np.hypot(nx,ny)
        dot=vx*nx+vy*ny

        def outside(z):
            radius=shadow.error+shadow.growth*z+limits.margin_m+.012
            return norm*norm+dot*(z-t)>radius*norm

        clear |= outside(t1)&outside(t0)
        if clear.all():
            return True
    return False
