"""Finite-horizon wildlife survey guidance. No hardware writes.

Positions use the fence tangent plane (east, north, AMSL). Course and
yaw are radians clockwise from true north. The envelope is an engineering
model and must be checked against the actual aircraft and local conditions.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, replace
import math

import numpy as np
from shapely import contains_properly, distance, points, prepare
from shapely.geometry import MultiPoint, Polygon

if __package__:
    from .vertical_guidance import VerticalMap
    from .flight_dynamics import AirMotion, Lost, smoothed_course
    from .diversion import _allowed
    from .avoidance_motion import Echo, MotionMap, steady_approach, continuing_response
    from .steady61 import bank_compensation, counter_roll
else:
    from vertical_guidance import VerticalMap
    from flight_dynamics import AirMotion, Lost, smoothed_course
    from diversion import _allowed
    from avoidance_motion import Echo, MotionMap, steady_approach, continuing_response
    from steady61 import bank_compensation, counter_roll

FIELDS = (
    ("min_eas","Lower airspeed (m/s EAS)"), ("cruise_eas","Survey airspeed (m/s EAS)"),
    ("max_eas","Upper airspeed (m/s EAS)"), ("max_ground","Max ground speed (m/s)"),
    ("slew","Airspeed change limit (m/s²)"), ("max_bank_deg","Max tested bank (°)"),
    ("max_climb","Vertical rate limit (m/s)"), ("low_amsl","Lowest altitude (m AMSL)"),
    ("survey_amsl","Search altitude (m AMSL)"), ("high_amsl","Highest altitude (m AMSL)"),
    ("radius_m","Tested ground turn radius (m)"), ("response_s","Worst response to turn (s)"),
    ("margin_m","Horizontal clearance (m)"), ("half_height_m","Half-height of flight band (m)"),
    ("horizon_m","Local path length (m)"), ("scan_range_m","Tested Livox range (m)"),
    ("mapped_m","Surveyed inner radius (m)"), ("cell_m","Scan sample spacing (m)"),
    ("uncertainty_m","Scan and mounting error (m)"), ("duration_s","Survey time limit (s)"),
    ("min_battery_pct","Battery reserve (%)"),
)

def finite(x):
    return type(x) in (float,int) and math.isfinite(x)

def wrap(x):
    return math.remainder(x, math.tau)

def clip(x,low,high):
    return max(low,min(x,high))

def reference_floor(previous,limits):
    """Bound a further reduction, without ever raising the last request.

    Unlike clipping to instantaneous speed, the floor does not ratchet down
    with pitot dips while altitude and speed are exchanging energy.
    """
    reserve=min(2.*limits.response_s*limits.slew,.35*(limits.cruise_eas-limits.min_eas))
    return min(previous,limits.min_eas+reserve)


def manoeuvre_floor(previous,pose,limits):
    """Reduce further slowdown as bank or climb consumes the speed margin."""
    normal=reference_floor(previous,limits)
    demand=max(abs(pose.roll)/math.radians(limits.max_bank_deg),
               max(0.,pose.climb)/limits.max_climb)
    extra=limits.response_s*limits.slew*clip(2*demand,0.,.6)
    return min(previous,limits.cruise_eas,normal+extra)


def closing_floor(floor,measured,gap,error,desired,limits):
    """Give back at most half a response interval on a sustained close track.

    Only reduce a request while measured speed has extra headroom. There
    is still an absolute lower bound independent of any previous pitot dip.
    """
    reserve=min(2.*limits.response_s*limits.slew,.35*(limits.cruise_eas-limits.min_eas))
    strength=clip((-gap-error)/(.10*desired),0.,1.)
    room=clip((measured-limits.min_eas-reserve)/(.5*reserve),0.,1.)
    return min(floor,limits.min_eas+reserve*(1.-.25*strength*room))


def center_visible_course(preferred,line,course,yaw,trusted):
    """Reduce camera offset when crosswind turns the nose away from a fix.

    Only compensate the measured part of the offset due to crab. Leave
    small offsets alone and keep the normal sightline cone. This is a
    preference before path validation, never a post-validation change.
    """
    crab=wrap(course-yaw)
    bearing=wrap(line-yaw)
    if trusted and crab*bearing>0 and abs(crab)>math.radians(7):
        correction=min(abs(crab),math.radians(8),
                       .8*max(0.,abs(bearing)-math.radians(9)))
        preferred+=math.copysign(correction,bearing)
    return wrap(line+clip(wrap(preferred-line),-.35,.35))


def recovery_course(preferred,line,course,yaw,previous_course,near,far,desired,minimum,limits):
    """Leave a turn available if a close track disappears during roll-in.

    At the speed floor a noisy turn estimate can switch sides and steer
    straight through the last bearing. Use a side only when the aircraft
    and the last request agree. Fade out at the edge of the risk region.
    This is a soft preference, before smoothing and collision checks.
    """
    inside=desired-far
    reserve=limits.horizon_m+minimum+limits.margin_m-near
    if min(inside,reserve)<=0:
        return preferred
    ground=wrap(course-line)
    last=wrap(previous_course-line)
    if ground*last<=0 or max(abs(last),abs(ground))>math.pi/2:
        return preferred
    side=math.copysign(1.,ground)
    room=clip(.35+side*wrap(course-yaw),0.,.35)
    strength=clip(min(inside,reserve)/limits.margin_m,0.,1.)
    strength*=clip(min(abs(last),abs(ground))/.10,0.,1.)
    offset=side*wrap(preferred-line)
    return wrap(preferred+side*strength*max(0.,room-offset))


def rollout_view(line,p,speed,limits):
    """Weight for retaining the view as the bank carries the nose away.

    The level-turn estimate is a ranking hint, never a clearance test.
    Compare to the existing sightline cone, not a particular camera FOV.
    """
    bearing=wrap(line-p.yaw)
    roll=9.80665*math.tan(p.roll)*limits.response_s/speed
    widening=clip(-math.copysign(1.,bearing)*roll,0.,.14)
    return clip((abs(bearing)+widening-.35)/.14,0.,1.)


def framing_reserve(preferred,line,course,p,speed,limits):
    """Keep some camera travel available for a subsequent diversion.

    The nose need not point along the ground track. Estimate the residual
    bearing after the requested turn under the *current* crab angle. Only
    correct a residual on the same side as the measured bearing. Credit
    bank that is already bringing the view back toward the centre.
    """
    bearing=wrap(line-p.yaw)
    if not .14<abs(bearing)<math.pi/2:
        return preferred
    side=math.copysign(1.,bearing)
    closing=max(0.,side*9.80665*math.tan(p.roll)*limits.response_s/speed)
    offset=side*wrap(line+wrap(course-p.yaw)-preferred)
    extra=min(.14,abs(bearing)-.14-closing,offset-.10)
    if extra<=0.:
        return preferred
    return wrap(line+clip(wrap(preferred-line)+side*extra,-.35,.35))


def steady_diversion(series,p,course,limits):
    """Extra roll-in room for a single persistent return off one side.

    A shallow safe turn can still leave the aircraft banking toward the
    contact. Estimate the course change needed to regain two cells of
    lateral room beyond the margin, after the full turn response. This
    only ranks screened options. Motion forecasts remain independent.
    """
    if len(series)!=1 or len(series[0])<4:
        return 0.
    samples=series[0][-4:]
    first=samples[0][1]
    if (not .25<=samples[-1][0]-samples[0][0]<=.5 or
            any(math.hypot(obs.east-first.east,obs.north-first.north)>limits.uncertainty_m
                for _,obs in samples)):
        return 0.
    hit=samples[-1][1]
    dx,dy=hit.east-p.east,hit.north-p.north
    s,c=math.sin(course),math.cos(course)
    along,across=dx*s+dy*c,dx*c-dy*s
    if (not .65*limits.horizon_m<=along<=limits.horizon_m+limits.margin_m
            or along<=limits.lead or abs(across)<=hit.error):
        return 0.
    width=limits.margin_m+limits.uncertainty_m+2*limits.cell_m
    need=math.atan2(max(0.,width-abs(across)),along-limits.lead)
    return -math.copysign(min(.24,need),across)


def limit_slowdown(requested,measured,last,limits,intervals):
    """Reserve up to four response intervals between a tracking request and the
    measured-speed trip. Never request acceleration to obtain this margin.
    The ordinary slew limit and all trajectory tests run after this step.
    """
    room=min(intervals*limits.slew*limits.response_s,(limits.cruise_eas-limits.min_eas)/2)
    floor=min(last,measured,limits.min_eas+room)
    return max(requested,floor)

@dataclass(frozen=True)
class Limits:
    min_eas: float
    cruise_eas: float
    max_eas: float
    max_ground: float
    slew: float
    max_bank_deg: float
    max_climb: float
    low_amsl: float
    survey_amsl: float
    high_amsl: float
    radius_m: float
    response_s: float
    margin_m: float
    half_height_m: float
    horizon_m: float
    scan_range_m: float
    mapped_m: float
    cell_m: float
    uncertainty_m: float
    duration_s: float
    min_battery_pct: float

    def __post_init__(self):
        for key,label in FIELDS:
            v=getattr(self,key)
            if not finite(v) or abs(v)>10000 or (not key.endswith('_amsl') and v<=0):
                raise ValueError("Check "+label+".")
        if self.low_amsl < -1000 or self.max_eas > 200:
            raise ValueError("Flight limits exceed PX4 bridge bounds.")
        if not self.min_eas < self.cruise_eas < self.max_eas or self.max_ground < self.max_eas:
            raise ValueError("Require lower < survey < upper airspeed and a bounding ground speed.")
        if not self.low_amsl+self.half_height_m < self.survey_amsl < self.high_amsl-self.half_height_m:
            raise ValueError("Survey altitude must leave room for the vertical flight band.")
        if (self.max_bank_deg>=80 or self.radius_m < self.max_eas**2 /
                (9.80665*math.tan(math.radians(self.max_bank_deg)))):
            raise ValueError("Turn radius below the ideal level-turn estimate at maximum airspeed. Check measured limits.")
        if not .25 <= self.response_s < self.horizon_m/self.max_ground:
            raise ValueError("Response must cover the command timeout and fit the horizon.")
        if self.horizon_m <= self.max_ground*self.response_s + self.radius_m:
            raise ValueError("Path must exceed delay travel plus a tested turn radius.")
        if not self.horizon_m+self.margin_m+self.uncertainty_m < self.scan_range_m <= 45:
            raise ValueError("Local path, clearance and uncertainty must fit measured Mid-360L range (up to 45 m).")
        if not self.margin_m < self.mapped_m < self.horizon_m-self.margin_m:
            raise ValueError("Surveyed inner radius must exceed clearance and leave a live scan region.")
        if not .05 <= self.cell_m <= min(self.margin_m,2*self.half_height_m):
            raise ValueError("Check scan sample spacing against the margin and band height.")
        if not 0<self.min_battery_pct<100:
            raise ValueError("Check battery reserve percentage.")
        if self.duration_s <= self.response_s:
            raise ValueError("Survey time limit too short.")

    @property
    def lead(self):
        return self.response_s*self.max_ground

@dataclass(frozen=True)
class Command:
    course: float
    altitude: float
    eas: float
    state: str
    distance: float | None
    track: tuple | None
    detail: str

@dataclass(frozen=True)
class Fix:
    t: float
    position: tuple
    distance: float
    error: float
    key: tuple
    encounter: int | None = None

def world_fix(p, sample):
    """Rotate a synchronized stereo measurement from FRD to local ENU."""
    f,r,d=sample.xyz_frd
    cr,sr=math.cos(p.roll),math.sin(p.roll)
    cp,sp=math.cos(p.pitch),math.sin(p.pitch)
    cy,sy=math.cos(p.yaw),math.sin(p.yaw)
    right=r*cr-d*sr
    down=r*sr+d*cr
    forward=f*cp+down*sp
    return (p.east+forward*sy+right*cy,p.north+forward*cy-right*sy,
            p.alt+f*sp-down*cp)

def _adaptive_velocity(times, coords, errors, baseline, residual):
    """Estimate instantaneous motion, while retaining the old separation test.

    Downweight noisier positions and large residuals. Use a turn/dive tangent
    only if the previous observations predict the last two held-out fixes
    better than straight travel by an amount beyond measurement jitter.
    No unbounded acceleration term is extrapolated.
    """
    if np.max(np.abs(residual)) < 1e-8:
        return baseline
    quality = np.maximum(.1, errors)
    robust = np.maximum(1., np.linalg.norm(residual, axis=1)/quality)
    weights = 1. / (quality * np.sqrt(robust))
    centred = coords - coords[-1]
    matrix = np.column_stack((np.ones_like(times), times, times**2))

    def fit(cols, count):
        w = weights[:count, None]
        solution, _, rank, _ = np.linalg.lstsq(
            matrix[:count, :cols]*w, centred[:count]*w, rcond=None)
        return solution if rank == cols and np.isfinite(solution).all() else None

    linear = fit(2, len(times))
    if linear is None:
        return baseline
    if len(times) < 7 or times[-3]-times[0] < .4:
        return linear[1]
    straight, curve = fit(2, -2), fit(3, -2)
    if straight is None or curve is None:
        return linear[1]
    test = matrix[-2:]
    err_s = np.linalg.norm(test[:, :2] @ straight - centred[-2:], axis=1)
    err_c = np.linalg.norm(test @ curve - centred[-2:], axis=1)
    if (np.any(err_c >= err_s) or np.any(err_c > quality[-2:])
            or np.mean(err_s-err_c) < np.mean(quality[-2:])*.25):
        return linear[1]
    full = fit(3, len(times))
    if full is None:
        return linear[1]
    # Damp the derivative. The independent linear course is also screened.
    return .75 * full[1] + .25 * linear[1]


class Track:
    """One coherent sighting. Lost samples immediately remove steering input."""
    def __init__(self,cfg):
        s=cfg.selection
        self.selection=s.digest,s.class_id,s.label
        self.minimum,self.desired=cfg.minimum,cfg.desired
        if not (finite(cfg.minimum) and finite(cfg.desired) and 0<cfg.minimum<cfg.desired):
            raise ValueError("Set minimum and desired observation distances.")
        self.history=deque(maxlen=32)
        self.previous=None
        self.velocity=self.linear_velocity=None

    def update(self,p,s,now):
        if (s.digest,s.class_id,s.label)!=self.selection:
            raise ValueError("Camera model or selected bird changed.")
        if not 0<=now-s.capture_s<=.35:
            raise ValueError("Stale camera frame.")
        old=self.previous
        if old is s:
            return
        if old and (s.frame<=old.frame or s.capture_s<=old.capture_s):
            raise ValueError("Camera clock or frame index reversed.")
        self.previous=s
        if s.state not in ("searching","tracking","lost","uncertain","ambiguous"):
            raise ValueError("Unrecognised visual state.")
        if s.state!="tracking":
            self.history.clear()
            self.velocity=self.linear_velocity=None
            return
        if abs(p.stamp-s.capture_s)>.16:
            raise ValueError("Cannot align aircraft pose with the bird observation.")
        if (not s.identity or not s.xyz_frd or len(s.xyz_frd)!=3 or not all(finite(v) for v in
            (*s.xyz_frd,s.range_m,s.near_m,s.far_m,s.confidence)) or
            not 0<s.near_m<=s.range_m<=s.far_m or not .8<=s.confidence<=1
            or s.xyz_frd[0]<=0 or abs(math.hypot(*s.xyz_frd)-s.range_m)>.02):
            raise ValueError("Invalid bird geometry.")
        if s.near_m<=self.minimum:
            raise ValueError("Bird at or inside the configured minimum separation.")
        key=s.generation,*s.identity
        point=world_fix(p,s)
        fix=Fix(s.capture_s,point,s.range_m,max(s.range_m-s.near_m,s.far_m-s.range_m),key,s.encounter)
        if self.history and (key!=self.history[-1].key or fix.t-self.history[-1].t>.35
                             or self.history[-1].encounter!=fix.encounter):
            self.history.clear()
        self.history.append(fix)
        while fix.t-self.history[0].t>1.2:
            self.history.popleft()
        self.velocity=self.linear_velocity=None
        if len(self.history)<4 or fix.t-self.history[0].t<.35:
            return
        # Least-squares velocity across time-aligned world observations.
        times=np.array([v.t-fix.t for v in self.history])
        coords=np.array([v.position for v in self.history])
        centred=times-times.mean()
        slope=(centred@coords)/(centred@centred)
        residual=coords-(coords.mean(axis=0)+centred[:,None]*slope)
        if np.max(np.linalg.norm(residual,axis=1))>max(1.,2*max(h.error for h in self.history)):
            self.history.clear()
            self.history.append(fix)
            return
        self.linear_velocity=tuple(map(float,slope))
        estimate=_adaptive_velocity(times,coords,np.array([v.error for v in self.history]),
                                    slope,residual)
        self.velocity=tuple(map(float,estimate))

def _arc(course, delta, radius, length, delay):
    """Sample a straight delay, tangent turn and rollout by travelled distance."""
    # Also include the join points, limiting sagitta error to < 1 cm.
    turn=min(radius*abs(delta),length-delay)
    n=max(2,math.ceil(turn/max(.001,min(1.,math.sqrt(.06*radius)))))
    base=math.sin(course)*delay,math.cos(course)*delay
    sign=1 if delta>=0 else -1
    samples=[(0.,0.,0.),(base[0],base[1],delay)]
    for i in range(1,n+1):
        a=course+sign*turn*i/(n*radius)
        samples.append((base[0]+sign*radius*(math.cos(course)-math.cos(a)),
                        base[1]+sign*radius*(math.sin(a)-math.sin(course)),delay+turn*i/n))
    x,y,s=samples[-1]
    samples.append((x+(length-s)*math.sin(a),y+(length-s)*math.cos(a),length))
    return samples

def _envelope(p,scan,l):
    """A clipped visibility polygon. The inner site survey is a separate prior.

    Unknown directions end at the reviewed inner radius or the first return,
    whichever is closer. No missing sector authorizes the outer path.
    """
    if len(scan.ranges)!=72 or len(scan.hits)!=72 or not scan.known:
        raise ValueError("No current scan coverage across the flight band.")
    rays=[]
    for bound,hit in zip(scan.ranges,scan.hits):
        if not finite(bound) or not 0<=bound<=l.scan_range_m or (
            hit is not None and (not finite(hit) or hit<0)):
            raise ValueError("Invalid Livox sector.")
        rays.append(min(max(l.mapped_m,bound),math.inf if hit is None else hit))
    if min(rays)<=l.margin_m:
        raise ValueError("Return inside the clearance margin.")
    polygon=[]
    for i,r in enumerate(rays):
        angle=p.yaw+math.radians(5*i-2.5)
        dist=min(r,rays[i-1])
        polygon.append((p.east+dist*math.sin(angle),p.north+dist*math.cos(angle)))
    return Polygon(polygon)

class NoLocalRoute(ValueError):
    """No screened candidate survived. Only a separate return review can act."""


def crossing_angles(contacts,p,course,limits):
    """Closest definite obstacle bearing on each side of the current path.

    At the edge of the horizon a turn across a post's bearing can fit on
    either side in the model. Prefer the side the aircraft is already on.
    A centreline measurement within its error radius gives no side cue.
    """
    left,right=-math.inf,math.inf
    if contacts is None:
        return left,right
    s,c=math.sin(course),math.cos(course)
    for point,radius in zip(*contacts):
        x,y=point.x-p.east,point.y-p.north
        along,across=x*s+y*c,x*c-y*s
        if (limits.lead<along<=limits.horizon_m+limits.margin_m+radius
                and radius<abs(across)<radius+limits.margin_m+limits.cell_m+limits.uncertainty_m):
            angle=math.atan2(across,along)
            if angle>0:
                right=min(right,angle)
            else:
                left=max(left,angle)
    return left,right


@dataclass(frozen=True)
class _Diversion:
    course: float
    until: float
    moving: bool = False


@dataclass(frozen=True)
class _Crossing:
    """Short roll-in preference and its incoming survey line, in ground coordinates."""
    at: float
    until: float
    side: float
    course: float
    east: float
    north: float
    confirmed: bool=False

    def intercept(self,p,limits):
        error=((p.east-self.east)*math.cos(self.course)
               -(p.north-self.north)*math.sin(self.course))
        return wrap(self.course-clip(math.atan2(error,limits.radius_m),-.65,.65))


class Planner:
    """Replan at each sweep. No future waypoints or bird identity inferred."""
    # Only the disposable SIH runner compares nonzero values. The flight
    # station keeps the original distance controller and all its limits.
    slowdown_intervals=0

    def __init__(self,area,limits,cfg,*,return_margin=None):
        self.l=limits
        self.area=area
        self.zone=_allowed(area)
        self.edge=limits.margin_m
        if return_margin is not None:
            if not finite(return_margin) or return_margin < self.edge:
                raise ValueError("Invalid return manoeuvre margin.")
            self.zone=self.zone.buffer(-(return_margin-self.edge))
            self.edge=return_margin
        if self.zone.is_empty or not self.zone.is_valid:
            raise ValueError("Check the study boundary.")
        prepare(self.zone)
        self.track=Track(cfg)
        self.visits={}
        self.last=self.last_t=None
        self._avoid_history=deque(maxlen=3)
        self.contacts={}
        self.vertical=VerticalMap(limits)
        self.motion=MotionMap()
        self._crossing=None
        self._diversion=None
        self.pose_history=deque(maxlen=80)
        self.air=AirMotion()
        self.pending=[]
        self.feedback={}

    def _continuity(self,old,velocities,now,p):
        # A discontinuity includes a generation change between two sweeps
        # even when the planner never received the intervening lost frame.
        track=self.track
        if old is not None and (not track.history or track.history[-1].key!=old.key
                                or track.history[-1].t-old.t>.35
                                or (len(track.history)==1 and track.history[0] is not old)):
            self.pending.append(Lost(old,tuple(v for v in velocities if v is not None)))
        if len(self.pending)>12:
            raise ValueError("Too many unresolved bird positions. Pilot take over.")
        # Expiry must not open a corridor through the last observation.
        # Release only on consistent reacquisition, or when the entire
        # horizon is clear of the stationary and moving possibilities.
        keep=[]
        for item in self.pending:
            age=now-item.fix.t
            if age<1.:
                keep.append(item)
                continue
            e,n,_=item.fix.position
            uncertainty=item.expanded(now,self.l)
            if (track.velocity is not None and item.fix.encounter is not None
                    and track.history[-1].encounter==item.fix.encounter):
                current=track.history[-1]
                gap=current.t-item.fix.t
                if any(math.hypot(current.position[0]-e-ve*gap,current.position[1]-n-vn*gap)
                       <=uncertainty+current.error for ve,vn,_ in item.velocities):
                    continue
            # Bound how long the slowest screened path can take. Reject
            # the release if the projected segment could enter that disk.
            base=self.last.eas if self.last else p.eas
            speed=math.hypot(p.east_mps,p.north_mps)
            slow=max(.1,min(speed,speed+base-self.l.slew*.25-p.eas))
            transit=self.l.horizon_m/slow
            gate=track.minimum+uncertainty+self.l.margin_m
            hold=False
            for ve,vn,_ in ((0.,0.,0.),*item.velocities):
                x,y=p.east-e-ve*age,p.north-n-vn*age
                if math.hypot(x,y)<=gate+self.l.lead:
                    raise ValueError("Bird separation unresolved after visual loss. Pilot take over.")
                t=clip((x*ve+y*vn)/max(1e-12,ve*ve+vn*vn),0.,transit)
                if math.hypot(x-t*ve,y-t*vn)<=gate+self.l.horizon_m:
                    hold=True
            if hold:
                keep.append(item)
        self.pending=keep

    def _cell(self,x,y):
        step=self.l.horizon_m/2
        return math.floor(x/step),math.floor(y/step)

    def _fix_pose(self,p,t):
        """Interpolate recent receipt-time poses, with wrapped yaw."""
        prev=self.pose_history[0]
        for cur in self.pose_history:
            if prev.stamp<=t<=cur.stamp and cur.stamp>prev.stamp:
                frac=(t-prev.stamp)/(cur.stamp-prev.stamp)
                fields={key:getattr(prev,key)+frac*(getattr(cur,key)-getattr(prev,key))
                        for key in ("east","north","alt","roll","pitch")}
                return replace(p,stamp=t,yaw=wrap(prev.yaw+frac*wrap(cur.yaw-prev.yaw)),**fields)
            prev=cur
        return min(self.pose_history,key=lambda a:abs(t-a.stamp))

    def _motion(self,p,scan,now,speed):
        """Add projected occupancy in the same world frame as each corridor."""
        l=self.l
        stamp=scan.midpoint if scan.midpoint is not None else now
        if not finite(stamp) or not 0 <= now-stamp <= .35:
            raise ValueError("Invalid contact timestamp.")
        at=self._fix_pose(p,stamp)
        error=l.uncertainty_m + abs(stamp-at.stamp)*l.max_ground
        c,s=math.cos(at.yaw),math.sin(at.yaw)
        if scan.echoes is not None:
            echoes=[Echo(at.east+f*s+r*c,at.north+f*c-r*s,error) for f,r in scan.echoes]
        else:
            # Synthetic and older observations have only sector centres.
            echoes=[]
            for i,d in enumerate(scan.hits):
                if d is None or d>l.scan_range_m:
                    continue
                a=at.yaw+math.radians(5*i)
                echoes.append(Echo(at.east+d*math.sin(a),at.north+d*math.cos(a),
                                   error+2*d*math.sin(math.radians(1.25))))
        # Include the potential reduction to the configured low airspeed.
        # This is a conservative screening hypothesis, not a wind estimate.
        gs=max(.1,speed+l.min_eas-p.eas)
        self.motion.update(stamp,echoes,now,l.response_s+l.horizon_m/gs)

    def _remember(self,p,scan):
        # Static occupancy persists for this run. A later blind sector cannot
        # erase a contact. The extra angular allowance covers a half bin.
        l=self.l
        size=l.cell_m
        for i,d in enumerate(scan.hits):
            if d is None or d>l.scan_range_m:
                continue
            angle=p.yaw+math.radians(i*5)
            key=(round((p.east+d*math.sin(angle))/size),round((p.north+d*math.cos(angle))/size))
            self.contacts[key]=max(self.contacts.get(key,0.),2*d*math.sin(math.radians(1.25))
                                   +size/math.sqrt(2)+l.uncertainty_m)
        if len(self.contacts)>20000:
            raise ValueError("Local obstacle map capacity reached.")
        if not self.contacts:
            return None
        a=np.array([(x*size,y*size,r) for (x,y),r in self.contacts.items()])
        near=a[np.hypot(a[:,0]-p.east,a[:,1]-p.north)<l.horizon_m+l.margin_m+a[:,2]+1]
        return (points(near[:,:2]),near[:,2]) if len(near) else None

    def step(self,p,scan,sample,now):
        l=self.l
        if (not all(finite(v) for v in (p.stamp,p.east,p.north,p.alt,p.yaw,p.roll,p.pitch,
                   p.north_mps,p.east_mps,p.eas,p.climb,now)) or not 0<=now-p.stamp<=.35):
            raise ValueError("Aircraft pose is missing or stale.")
        speed=math.hypot(p.east_mps,p.north_mps)
        if (not 0<speed<=l.max_ground or not l.min_eas<=p.eas<=l.max_eas
                or abs(p.roll)>math.radians(l.max_bank_deg) or abs(p.pitch)>=math.pi/2
                or abs(p.climb)>l.max_climb or
                not l.low_amsl+l.half_height_m<=p.alt<=l.high_amsl-l.half_height_m):
            raise ValueError("Aircraft outside the tested flight envelope.")
        dt=.05 if self.last_t is None else now-self.last_t
        if not 0<dt<=.25:
            raise ValueError("Planner update gap.")
        if self.pose_history and p.stamp<self.pose_history[-1].stamp:
            raise ValueError("Aircraft clock went backwards.")
        if not self.pose_history or p.stamp>self.pose_history[-1].stamp:
            self.pose_history.append(p)
        self.air.observe(p)
        old=self.track.history[-1] if self.track.history else None
        estimates=(self.track.velocity,self.track.linear_velocity)
        self.track.update(self._fix_pose(p,sample.capture_s),sample,now)
        self._continuity(old,estimates,now,p)
        # Only the full 3D scan can distinguish a return above or below
        # the aircraft. Flat scans must pass their original clearance veto.
        if scan.vertical is None:
            _envelope(p,scan,l)
        contacts=self._remember(p,scan)
        self._motion(p,scan,now,speed)
        self.motion.anticipate(p,l,now)
        course=math.atan2(p.east_mps,p.north_mps)
        loc=self._cell(p.east,p.north)
        self.visits[loc]=self.visits.get(loc,0)+dt
        fix=self.track.history[-1] if self.track.history else None
        # A new velocity fit alone cannot transfer control to a different
        # individual. Until all previous positions clear, use fresh fixes
        # for separation only. No turn, speed or altitude follows a guess.
        active=bool(fix and self.track.velocity is not None and not self.pending)
        if not active:
            self.air.clear_track()
        desired=self.track.desired
        target_alt=l.survey_amsl
        target_eas=l.cruise_eas
        preferred=course
        previous=self.last
        base_eas=previous.eas if previous else p.eas
        base_alt=previous.altitude if previous else p.alt
        pause=not active and (bool(self.pending) or
                              sample.state in ("ambiguous","uncertain","lost"))
        rate=None
        view_adjustment=recovery_adjustment=framing_adjustment=0.
        if pause:
            # Stay with measured ground course. No extrapolated steering.
            target_eas=min(base_eas,p.eas)
            target_alt=base_alt
        if active:
            e,n,z=fix.position
            ve,vn,vz=self.track.velocity
            # Keep a trailing offset along the observed bird's motion.
            age=now-fix.t
            lead=min(l.response_s+.5,l.horizon_m/speed)
            e+=ve*age-p.east
            n+=vn*age-p.north
            forward=math.hypot(ve,vn)
            line=math.atan2(e,n)
            gap=fix.distance-desired
            if abs(gap)<=fix.error:
                gap=0.
            if forward>.5:
                # Match parallel travel while retaining the bird in front.
                offset=min(desired*.7,math.hypot(e,n)*.7)
                preferred=math.atan2(e+ve*(lead-offset/forward),n+vn*(lead-offset/forward))
            else:
                preferred=line
            unadjusted=wrap(line+clip(wrap(preferred-line),-.35,.35))
            preferred=center_visible_course(preferred,line,course,p.yaw,
                                            self.air.trust and not self.pending)
            view_adjustment=wrap(preferred-unadjusted)
            # Filter bird elevation only. The vertical collision planner
            # below still sees the unfiltered aircraft and scan geometry.
            altitude_goal=z+vz*(age+lead)
            tau=max(.8,3*l.response_s)
            target_alt=base_alt+(altitude_goal-base_alt)*(-math.expm1(-dt/tau))
            target_eas,rate=self.air.airspeed(p,(e,n,z+vz*age-p.alt),(ve,vn,vz),
                                              gap,fix.error,desired,preferred,
                                              previous=previous if not self.pending else None,
                                              fix=fix,limits=l)
            if not self.pending and self.vertical.goal is None:
                preferred=self.air.efficient_course(preferred,line,gap,desired)
            # For turn persistence use the whole-window fit. Instantaneous
            # tangents are useful for aiming but can reverse rapidly on a
            # noisy track. Both estimates still constrain separation.
            preferred=self.air.pace(preferred,line,course,p,self.track.linear_velocity,
                                    previous if not self.pending and self.vertical.goal is None else None,
                                    fix,gap,desired,l,reference_floor(base_eas,l))
            if (previous and previous.state=="FOLLOW" and previous.track==fix.key
                    and self.air.trust and self.vertical.goal is None
                    and base_eas<=reference_floor(base_eas,l)+l.slew*l.response_s):
                held=recovery_course(preferred,line,course,p.yaw,previous.course,
                                     fix.distance-fix.error,fix.distance+fix.error,
                                     desired,self.track.minimum,l)
                recovery_adjustment=wrap(held-preferred)
                preferred=held
            # Only bias a continuing, supported observation with room
            # beyond the local horizon. Leave the reserve turn, obstacle
            # ranking and reacquisition procedures in charge otherwise.
            if (previous and previous.state=="FOLLOW" and previous.track==fix.key
                    and self.air.trust and self.vertical.goal is None
                    and not contacts and not self.motion.shadows and not self.motion.alert
                    and self._crossing is None and not recovery_adjustment
                    and fix.distance-fix.error>l.horizon_m+self.track.minimum):
                framed=framing_reserve(preferred,line,course,p,speed,l)
                framing_adjustment=wrap(framed-preferred)
                preferred=framed
            target_eas=clip(target_eas,l.min_eas,l.max_eas)
            if fix.distance-fix.error<=desired or self.pending:
                target_eas=min(target_eas,p.eas,base_eas)
            # Apply smoothing before path tests. There is deliberately no
            # interpolation of a course after testing it against obstacles.
            if previous and previous.state=="FOLLOW":
                proposed=smoothed_course(previous.course,preferred,dt,l.response_s)
                preferred=wrap(line+clip(wrap(proposed-line),-.35,.35))
                if target_eas>base_eas:
                    target_eas=base_eas+(target_eas-base_eas)*(1.-math.exp(-dt/.16))
        elif fix:
            target_eas=min(p.eas,base_eas)
        before_reserve=target_eas
        if active and not pause and self.slowdown_intervals:
            target_eas=limit_slowdown(target_eas,p.eas,base_eas,l,self.slowdown_intervals)
        elif active or pause or fix:
            floor=reference_floor(base_eas,l)
            if (active and previous and previous.state=="FOLLOW" and previous.track==fix.key
                    and not self.pending and self.vertical.goal is None):
                floor=closing_floor(floor,p.eas,gap,fix.error,desired,l)
            if p.climb>.3 or abs(p.roll)>math.radians(12):
                floor=max(floor,manoeuvre_floor(base_eas,p,l))
            target_eas=max(target_eas,floor)
        self.feedback=dict(**self.air.report(),range_rate_mps=rate,
                           view_adjustment_rad=view_adjustment,
                           framing_reserve_rad=framing_adjustment,
                           recovery_adjustment_rad=recovery_adjustment,
                           slowdown_limited=target_eas>before_reserve,
                           last_positions_held=len(self.pending),
                           range_error_m=fix.distance-desired if fix else None,
                           range_uncertainty_m=fix.error if fix else None)
        eas=clip(target_eas,base_eas-dt*l.slew,base_eas+dt*l.slew)
        altitude=clip(target_alt,base_alt-dt*l.max_climb,base_alt+dt*l.max_climb)
        altitude=clip(altitude,max(l.low_amsl+l.half_height_m,p.alt-l.half_height_m/2),
                      min(l.high_amsl-l.half_height_m,p.alt+l.half_height_m/2))
        if abs(altitude-base_alt)>dt*l.max_climb+.001:
            raise ValueError("Altitude tracking outside the screened band.")
        at=self._fix_pose(p,scan.midpoint) if scan.midpoint is not None else p
        altitude,band,contacts,action,goal=self.vertical.plan(
            p,at,course,scan,self.contacts,contacts,base_alt,altitude,dt)
        self.feedback.update(vertical_action=action,vertical_goal_amsl_m=goal,
                             screened_sectors=band.known,refined_columns=self.vertical.refined)
        visible=_envelope(p,band,l)
        if not visible.is_valid:
            raise ValueError("Invalid scanner footprint.")
        prepare(visible)
        # Recover the incoming survey direction after a moving obstruction.
        # This is an aircraft ground course, independent of any previous bird
        # position. It is only a preference before the full corridor review.
        if self._diversion and now>self._diversion.until:
            self._diversion=None
        resume=bool(self._diversion and self._diversion.moving and
                    not pause and not fix and not self.vertical.refined)
        if resume:
            preferred=self._diversion.course
        # A confirmed obstacle diversion can finish with an intercept of
        # the aircraft's own incoming line. Do not extrapolate a lost fix
        # or use it for speed. All held positions still constrain every arc.
        if self._crossing and now>self._crossing.until:
            self._crossing=None
        intercept=bool(self._crossing and self._crossing.confirmed and not active
                       and not self.vertical.refined and not action)
        if intercept:
            preferred=self._crossing.intercept(p,l)
        self.feedback['crossing_intercept']=intercept
        self.feedback['resume_survey_course']=resume
        if self.vertical.refined:
            # Keep the measured track while clearing a close column.
            # The normal visibility, path and separation tests still apply.
            preferred=course
        if action or self.vertical.refined:
            eas=min(eas,base_eas)
        # Follow commands never bypass the local geometry or bird exclusion.
        turn_cap=min(math.radians(80),(l.horizon_m-l.lead)/l.radius_m)
        want=clip(wrap(preferred-course),-turn_cap,turn_cap)
        options={0.,want,*(i*turn_cap/10 for i in range(-10,11))}
        if previous:
            options.add(clip(wrap(previous.course-course),-turn_cap,turn_cap))
        if self.motion.alert and not self._crossing and not action and not self.vertical.refined:
            self._crossing=_Crossing(now,now+2*l.horizon_m/max(speed,l.min_eas),
                                     self.motion.alert,course,p.east,p.north)
        hint=0.
        continuing=bool(self._crossing and self._crossing.confirmed and
                        self.motion.continuing(self._crossing.course,self._crossing.side))
        lead_time=(4.5 if continuing else 1.7)*l.response_s
        # A nose offset into the turn can put the camera behind the
        # reversal. Continue the lead only while the confirmed diversion
        # still lacks lateral room for the intercept. Keep a fixed deadline
        # from the first hint even if the heading changes.
        if continuing and self._crossing.side*wrap(p.yaw-course)>.10:
            displacement=((p.east-self._crossing.east)*math.cos(self._crossing.course)
                          -(p.north-self._crossing.north)*math.sin(self._crossing.course))
            if (self._crossing.side*displacement<l.margin_m+2*l.uncertainty_m and
                    self._crossing.side*wrap(course-self._crossing.course)<.70):
                lead_time=6.*l.response_s
        if self._crossing and now-self._crossing.at<lead_time and not action and not self.vertical.refined:
            hint=clip(wrap(self._crossing.course+self._crossing.side*turn_cap-course),
                      -turn_cap,turn_cap)
            options.add(hint)
        self.feedback['crossing_lead_rad']=hint
        braking=bool(self._crossing and self.motion.shadows and
                     self.motion.continuing(self._crossing.course,self._crossing.side)
                     and steady_approach(self.pose_history,now))
        self.feedback['crossing_braking_model']=braking
        remaining=None
        if braking and hint and previous and not self.pending and active:
            remaining=continuing_response(self._avoid_history,p,self._crossing.side,now,l)
        self.feedback['continued_response_s']=None
        best=None
        direct_ok=False
        direct_penalty=0.
        blocked_by_motion=False
        # A previous observation is an exclusion, never a steering target.
        # Rank already admissible corridors by the room they leave if the
        # observation is still unresolved one response interval from now.
        # A distant loss already leaves a full horizon plus clearance.
        # Extra lateral steering there can induce a needless course reversal
        # when visual contact returns. All losses still get the hard checks.
        pending_points = []
        for item in self.pending:
            if item.fix.distance-item.fix.error>=l.horizon_m+self.track.minimum+l.margin_m:
                continue
            # Reserve enough room for a second response interval during
            # the hold. A fixed wing may still be rolling out of the prior
            # manoeuvre. Rank only paths that pass all the hard checks.
            delay=min(2*l.response_s,max(l.response_s,1.-(now-item.fix.t)))
            pending_points.append((points(*item.fix.position[:2]),
                                   self.track.minimum+item.expanded(now+delay,l)+speed*delay))
        left,right=crossing_angles(contacts,p,course,l)
        steady=view_weight=0.
        if (active and not action and not self.vertical.refined
                and not self.motion.shadows and getattr(self.motion,'alert',None) is None):
            view_weight=rollout_view(line,p,speed,l)
            if contacts is not None:
                steady=steady_diversion(self.motion._series,p,course,l)
                if steady and self._crossing is None:
                    steady=bank_compensation(steady,self.motion._series,self.pose_history,course,l)
                elif not steady and self._crossing is None:
                    steady=counter_roll(self.motion._series,p,course,l)
                if previous and previous.state=='AVOID':
                    # Do not reward reversing an established diversion.
                    prior_turn=wrap(previous.course-course)
                    if abs(prior_turn)>.35 and prior_turn*steady<0:
                        steady=0.
        self.feedback.update(steady_diversion_rad=steady,rollout_view_weight=view_weight)
        rejected=[]
        self.feedback.update(column_retry=False,reserve_turn=False,turn_vetoes={})

        def veto(delta, reason):
            # One entry per tested course, with the first failed condition.
            # Only a complete rejection needs a list of individual angles.
            rejected.append((depth,delta,reason))
            counts=self.feedback['turn_vetoes']
            counts[reason]=counts.get(reason,0)+1
            return None

        def evaluate(delta, motion_limits=l):
            nonlocal blocked_by_motion
            # The hull covers the intermediate response points. Also test
            # a half-delay trajectory against time-varying bird separation.
            tracks=[_arc(course,delta,l.radius_m,l.horizon_m,delay)
                    for delay in (0.,l.lead/2,l.lead)]
            hull=MultiPoint([(p.east+x,p.north+y) for path in tracks for x,y,_ in path]).convex_hull
            corridor=hull.buffer((l.margin_m+.012)/math.cos(math.pi/96),quad_segs=24)
            if not contains_properly(self.zone,corridor):
                return veto(delta,'boundary')
            if not contains_properly(visible,corridor):
                return veto(delta,'coverage')
            room=math.inf
            if contacts is not None:
                room=float((distance(contacts[0],corridor)-contacts[1]).min())
                if not math.isfinite(room) or room<=0:
                    return veto(delta,'static_contact')
            if self.motion.conflict(corridor,p,motion_limits,delta,now,braking=braking):
                if abs(delta-want)<1e-8:
                    blocked_by_motion=True
                return veto(delta,'moving_contact')
            if fix and not self._separation(p,fix,tracks,now,speed,eas,base_eas):
                return veto(delta,'current_sighting')
            for lost in self.pending:
                prior=replace(lost.fix,error=lost.expanded(now,l))
                if not self._separation(p,prior,tracks,now,speed,eas,base_eas,
                                        ((0.,0.,0.),*lost.velocities)):
                    return veto(delta,'previous_sighting')
            x,y,_=tracks[-1][-1]
            end=p.east+x,p.north+y
            # Require mapped room for a continuation turn near the boundary.
            if not self._exit(end,course+delta):
                return veto(delta,'turn_space')
            penalty=0.
            if contacts is not None:
                # Score the direct path too. A barely legal straight route
                # can consume the room needed to turn on the next sweep.
                shortfall=max(0.,l.cell_m+l.uncertainty_m-room)
                penalty+=2*math.atan2(shortfall,l.radius_m)
                if delta<=left or delta>=right:
                    penalty+=2*math.atan2(l.cell_m+l.uncertainty_m+l.margin_m,l.radius_m)
                if steady:
                    side=math.copysign(1.,steady)
                    penalty+=1.6*(1.-view_weight)*max(0.,abs(steady)-side*delta)
            for position,reserve in pending_points:
                deficit=max(0.,reserve-hull.distance(position))
                penalty+=4*math.atan2(deficit,l.radius_m)
                if deficit and previous and previous.state=='AVOID':
                    # Discourage changing diversion sides during roll-in.
                    prior_turn=wrap(previous.course-course)
                    if delta*prior_turn<0:
                        penalty+=min(.4,abs(prior_turn))
            if hint:
                penalty+=2.*abs(delta-hint)
            score=abs(wrap(course+delta-preferred))+penalty
            if view_weight:
                # Rank already admissible turns by projected nose offset.
                # A lost or ambiguous frame never contributes a bearing.
                offset=abs(wrap(p.yaw+delta-line))
                score+=1.5*view_weight*max(0.,offset-.24)
            if not active and not pause:
                score+=min(4.,self.visits.get(self._cell(*end),0))
                score+=max(0.,2*l.radius_m+self.edge-self.area._clearance(end))/l.radius_m
            if previous:
                score+=.15*abs(wrap(course+delta-previous.course))
            return score,wrap(course+delta),penalty

        # The coarse grid can miss an entire narrow turn window. Only if it
        # finds no path, try the intervening angles with identical checks.
        ordered=sorted(options)
        midpoints=[(a+b)/2 for a,b in zip(ordered,ordered[1:]) if b-a>1e-6]
        # A final, finer pass is reserved for potential dead ends. Keep
        # the same geometry, response and transmission deadlines.
        quarters=[a+f*(b-a) for a,b in zip(ordered,ordered[1:]) if b-a>1e-6
                  for f in (.25,.75)]
        self.feedback["candidates_checked"]=0
        # One extra coarse pass is permitted on a genuine map dead end.
        # Reuse the very same scan, view, time, height and motion bounds.
        # No second read or command, and no retry of a denied Return.
        for depth,candidates in enumerate((ordered,midpoints,quarters,ordered)):
            if depth==3:
                if contacts is None:
                    break
                tighter=self.vertical.retry_columns(p)
                if tighter is None:
                    break
                contacts=tighter
                left,right=crossing_angles(contacts,p,course,l)
                eas=min(eas,base_eas)
                self.feedback.update(column_retry=True,refined_columns=self.vertical.refined)
            self.feedback["refinement"]=depth
            for delta in sorted(candidates,key=lambda d:(abs(d-want),abs(d),d)):
                # Course error is a lower bound. All additional score terms
                # are nonnegative, ties keep the earlier candidate, and the
                # direct turn is always examined first. Skip work only for a
                # turn that cannot displace an already fully checked path.
                if (best is not None and abs(delta-want)>=1e-8 and
                        abs(wrap(course+delta-preferred))>=best[0]):
                    continue
                self.feedback["candidates_checked"]+=1
                result=evaluate(delta)
                if result is None:
                    continue
                if abs(delta-want)<1e-8:
                    direct_ok=True
                    direct_penalty=result[2]
                if best is None or best[0]>result[0]:
                    best=result
            if best is not None:
                break
        # A new command requires the full response interval. Only consider
        # holding the exact previous course when its roll-in is measurable.
        # Recheck the entire corridor, including the original static,
        # coverage, fence, turn-space and bird separation envelopes.
        if (best is None and remaining is not None and not self.vertical.refined
                and 'moving_contact' in self.feedback['turn_vetoes']):
            hold=wrap(previous.course-course)
            if abs(hold)<=turn_cap:
                self.feedback['candidates_checked']+=1
                best=evaluate(hold,replace(l,response_s=remaining))
                if best is not None:
                    self.feedback['continued_response_s']=remaining
        # A coarse grid can keep adding bank when a smaller turn already
        # clears a confirmed crossing. Approach the preferred heading from
        # the admissible side. Only accept a fully screened improvement.
        if (best and self._crossing and self._crossing.confirmed
                and not (self.vertical.refined or action or direct_ok or hint)):
            chosen=wrap(best[1]-course)
            lo=chosen
            hi=chosen+clip(want-chosen,-turn_cap/10.,turn_cap/10.)
            for _ in range(4):
                angle=(lo+hi)*.5
                self.feedback['candidates_checked']+=1
                trial=evaluate(angle)
                if trial is None:
                    hi=angle
                else:
                    lo=angle
                    if trial[0]<best[0]:
                        best=trial
        if best is None:
            self.feedback['rejected_turns']=rejected
            raise NoLocalRoute("No local path meets coverage, separation and turn checks. Pilot take over.")
        if self._crossing and 'moving_contact' in self.feedback['turn_vetoes']:
            self._crossing=replace(self._crossing,confirmed=True)
        state="FOLLOW" if active else ("ACQUIRE" if fix else "SEARCH")
        if pause and not fix:
            state="LOST"
        detail=("Visual contact interrupted. Screening prior positions." if pause else "Local path checked")
        reserve_turn=direct_ok and best[2]+1.e-8<direct_penalty
        if not direct_ok or reserve_turn:
            state="AVOID"
            if reserve_turn:
                self.feedback["reserve_turn"]=True
                detail="Checked a turn with more clearance for the next sweep."
            else:
                detail=("Projected moving contact. Checked a local alternative." if blocked_by_motion
                        else "Preferred course blocked. Checked a local alternative.")
            # Do not accelerate while the preferred path is obstructed.
            eas=min(eas,base_eas)
        if self.vertical.refined:
            state="AVOID"
            detail="Checked stored obstacle extents. "+detail
            eas=min(eas,base_eas)
        if action:
            state="AVOID"
            detail="Checked vertical clearance ("+action.lower()+"). "+detail
        # A separation veto or boundary turn alone must never initiate
        # resumption. Only a sweep where a motion forecast actually ruled
        # out a route arms the preference. Never extend the original expiry.
        obstruction=any(abs(delta-want)<1e-8 and
                        reason in ('coverage','moving_contact','static_contact')
                        for _,delta,reason in rejected)
        if state=='AVOID' and obstruction:
            if self._diversion is None:
                self._diversion=_Diversion(course,now+2*l.horizon_m/max(speed,l.min_eas))
            if 'moving_contact' in self.feedback['turn_vetoes']:
                self._diversion=replace(self._diversion,moving=True)
        elif state=='FOLLOW' or resume and abs(wrap(preferred-course))<.04:
            self._diversion=None
        self.last_t=now
        self.last=Command(best[1],altitude,eas,state,fix.distance if fix else None,
                          fix.key if fix else None,detail)
        self._avoid_history.append((now,self.last,p))
        return self.last

    def _exit(self,end,course):
        # Tangent circles screen map space only. Never count beyond-scan
        # portions of these circles as verified escape paths.
        l=self.l
        for side in (-1,1):
            centre=(end[0]+side*l.radius_m*math.cos(course),
                    end[1]-side*l.radius_m*math.sin(course))
            if self.area._clearance(centre)>l.radius_m+self.edge:
                return True
        return False

    def _separation(self,p,fix,paths,now,speed,eas,base_eas=None,prior=None):
        """Continuous closest approach between linear segments of the model."""
        if base_eas is None:
            base_eas=p.eas
        velocities=prior or {self.track.velocity or (0.,0.,0.),
                    self.track.linear_velocity or (0.,0.,0.)}
        speeds={speed,clip(speed+eas-p.eas,.1,self.l.max_ground),self.l.max_ground,
                clip(speed+min(eas,base_eas)-p.eas,.1,self.l.max_ground)}
        return all(self._clear_of_bird(p,fix,paths,now,speeds,v) for v in velocities)

    def _clear_of_bird(self,p,fix,paths,now,speeds,velocity):
        gate=self.track.minimum+fix.error+.012
        # Ignore vertical separation, so climbing never earns a shortcut.
        for path in paths:
            for gs in speeds:
                last=None
                for x,y,s in path:
                    t=now-fix.t+s/gs
                    rel=(p.east+x-fix.position[0]-velocity[0]*t,
                         p.north+y-fix.position[1]-velocity[1]*t)
                    if last is not None:
                        dx,dy=rel[0]-last[0],rel[1]-last[1]
                        f=clip(-(dx*last[0]+dy*last[1])/max(1e-12,dx*dx+dy*dy),0.,1.)
                        if math.hypot(last[0]+dx*f,last[1]+dy*f)<=gate:
                            return False
                    last=rel
        return True
