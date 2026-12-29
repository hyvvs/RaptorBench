"""Experimental fixed-wing survey shortcut screening, independent of bird detections.

Work in the study tangent plane and use a body-aligned, 360 degree closest-
return *volume* scan collapsed over the operational altitude band. A single
laser line or point-depth camera does not meet that contract. A route or sweep
can be wrong. The geometric envelope is a model, not an aircraft controller.
"""
from dataclasses import dataclass
import math
from shapely.geometry import LineString, MultiPoint, Point, Polygon

def _positive(x):
    return type(x) in (float,int) and math.isfinite(x) and 0 < x < 10000

@dataclass(frozen=True)
class Envelope:
    radius_m: float
    margin_m: float
    speed_limit_mps: float  # ground speed
    latency_s: float       # worst case from measurement to turn onset
    trigger_m: float
    altitude_tolerance_m: float

    def __post_init__(self):
        if not all(_positive(x) for x in vars(self).values()):
            raise ValueError("Check all six positive airframe and scanner limits.")
        if self.trigger_m <= self.lead_m + self.margin_m:
            raise ValueError("The trigger is inside the delay, turn and clearance allowance.")

    @property
    def lead_m(self):
        # Budget one radius before turning, including delayed response.
        return self.speed_limit_mps*self.latency_s + self.radius_m

@dataclass(frozen=True)
class Motion:
    seq: int
    position: tuple  # latitude, longitude
    height: float    # relative to home, m
    east: float      # ground velocities, m/s
    north: float
    yaw: float       # radians clockwise from north
    level: bool
    skew_m: float = 0.  # Additional displacement from pose / scan time skew.

@dataclass(frozen=True)
class Decision:
    state: str
    reason: str
    destination: int | None = None

def _unit(a,b):
    dx,dy=b[0]-a[0],b[1]-a[1]
    d=math.hypot(dx,dy)
    if d < .1:
        raise ValueError("Insufficient turn space.")
    return dx/d,dy/d

def _point(a,uv,d):
    return a[0]+d*uv[0],a[1]+d*uv[1]

def _angle(u,v):
    return math.acos(max(-1,min(1,u[0]*v[0]+u[1]*v[1])))

def _allowed(area):
    def as_shape(r, hole):
        if r.radius is None:
            return Polygon(r.points)
        # Approximate circles conservatively on both sides.
        scale=1/math.cos(math.pi/256) if hole else 1
        return Point(r.points[0]).buffer(r.radius*scale,quad_segs=64)
    poly=as_shape(area._include,False)
    for hole in area._holes:
        poly=poly.difference(as_shape(hole,True))
    return poly

def _check(scan, env):
    if (len(scan.ranges)!=72 or not math.isfinite(scan.offset_deg)
            or not 0 <= scan.min_m < env.margin_m
            or not env.trigger_m+env.margin_m < scan.max_m <= 655.34):
        raise ValueError("Scanner blind zone or range does not fit the survey limits.")
    if any(v is None or not math.isfinite(v) or not 0 <= v <= scan.max_m for v in scan.ranges):
        raise ValueError("Survey needs complete 360° volume measurements. Check unknown sectors.")
    if min(scan.ranges) <= env.margin_m:
        raise ValueError("Obstacle already inside the clearance margin.")

def _spokes(scan, yaw):
    # Adjacent minimum shrinks every boundary to the nearer of its two
    # sectors. Chords between boundaries lie inside both limiting radii.
    rays=[]
    for i,d in enumerate(scan.ranges):
        heading=yaw+math.radians(scan.offset_deg+i*5-2.5)
        r=min(d,scan.ranges[i-1])
        rays.append((math.sin(heading)*r,math.cos(heading)*r))
    return Polygon(rays)

def _threat(scan, motion, angle, env):
    # Include sector width plus 5 degrees of angular slack. No extrapolation
    # into unobserved space, no identity, no information from YOLO.
    for i,d in enumerate(scan.ranges):
        if d > env.trigger_m:
            continue
        a=math.remainder(motion.yaw+math.radians(scan.offset_deg+i*5)-angle,math.tau)
        delta=max(0.,abs(a)-math.radians(7.5))
        if delta < math.pi/2 and d*math.sin(delta) <= env.margin_m+motion.skew_m:
            return True
    return False

class Screen:
    """Offer only a forward skip to an already reviewed interior survey item."""
    def __init__(self,area,legs,limits):
        self.area=area
        self.limits=limits
        self.zone=_allowed(area)
        self.legs=tuple(legs)
        if not 4 <= len(legs) <= 61:
            raise ValueError("Too few or too many survey points for an alternate.")
        self.xy=tuple(area._project(p[:2],"Survey item") for p in legs)
        area.check_route([p[:2] for p in legs],limits.margin_m)
        if any(not _positive(p[2]) or abs(p[2]-legs[0][2])>.1 for p in legs):
            raise ValueError("Only constant-height search plans support shortcuts.")

    def critical(self,motion,scan):
        """Continue alarming throughout an unconfirmed request or turn."""
        env=self.limits
        _check(scan,env)
        if (min(scan.ranges) <= env.lead_m+env.margin_m+motion.skew_m or
                abs(motion.height-self.legs[motion.seq][2])>env.altitude_tolerance_m):
            return True
        return False

    def evaluate(self, motion, scan):
        env=self.limits
        _check(scan,env)
        s=motion.seq
        if not 1<=s<len(self.xy):
            raise ValueError("Outside the survey items. No diversion authority.")
        pos=self.area._project(motion.position,"Aircraft")
        if not math.isfinite(motion.skew_m) or motion.skew_m<0:
            raise ValueError("Check scanner timing uncertainty.")
        clearance=env.margin_m+motion.skew_m
        if min(scan.ranges)<=clearance:
            raise ValueError("Obstacle inside time-adjusted margin.")
        if self.area._clearance(pos)<=clearance:
            raise ValueError("Position is outside the monitored area or inside its margin.")
        if (not all(math.isfinite(x) for x in (motion.height,motion.yaw,motion.north,motion.east))
                or abs(motion.height-self.legs[s][2])>env.altitude_tolerance_m):
            raise ValueError("Unknown motion or outside the tested height band.")
        speed=math.hypot(motion.east,motion.north)
        if not 0 < speed <= env.speed_limit_mps:
            raise ValueError("Ground speed outside approved limits.")
        heading=motion.east/speed,motion.north/speed
        course=math.atan2(motion.east,motion.north)
        if not _threat(scan,motion,course,env):
            return Decision("monitor","No forward trigger in the current sweep.")
        if self.critical(motion,scan):
            return Decision("pilot","Obstacle inside the response allowance. No alternate requested.")
        if not motion.level or s<2 or abs(math.remainder(course-motion.yaw,math.tau))>math.radians(8):
            return Decision("pilot","Obstacle during a turn, climb or excessive drift.")
        if (math.dist(pos,self.xy[s]) <= env.lead_m+env.margin_m
                or _angle(heading,_unit(pos,self.xy[s]))>math.radians(7)):
            return Decision("pilot","Obstacle near a waypoint or off course.")
        origin=(0.,0.)
        points=tuple((x-pos[0],y-pos[1]) for x,y in self.xy)
        visible=_spokes(scan,motion.yaw)
        # Lose one more bin of pointing precision, including yaw alignment
        # and residual motion during a sweep. Require clearance in both.
        from shapely.affinity import translate
        mapped=translate(self.zone,xoff=-pos[0],yoff=-pos[1])
        for angle in (-math.radians(5), math.radians(5)):
            visible=visible.intersection(_spokes(scan,motion.yaw+angle))
        lead=_point(origin,heading,env.lead_m)
        # Retain two downstream waypoints so the rejoin can be checked.
        for j in range(s+1,len(points)-2):
            end,nxt,after=points[j:j+3]
            try:
                depart=_unit(lead,end)
                direct=_unit(origin,end)
                outgoing=_unit(end,nxt)
                turn=max(_angle(direct,outgoing),_angle(depart,outgoing))
                following=_angle(outgoing,_unit(nxt,after))
            except ValueError:
                continue
            if (max(_angle(heading,depart),_angle(heading,direct)) > math.radians(60)
                    or turn>math.radians(110) or following>math.radians(135)):
                continue
            radius=env.radius_m
            trim=radius*math.tan(turn/2)
            if (math.dist(lead,end)<=radius+trim+env.margin_m or
                math.dist(end,nxt)<=trim+radius*math.tan(following/2)+env.margin_m):
                continue
            exit_point=_point(end,outgoing,trim+env.margin_m)
            # Convex hull covers the delayed approach, intermediate straight
            # chords and modeled tangent cuts through the rejoin turn.
            outline=MultiPoint([origin,lead,end,exit_point]).convex_hull
            corridor=outline.buffer((clearance+.05)/math.cos(math.pi/128),quad_segs=32)
            if not mapped.contains_properly(corridor) or not visible.contains_properly(corridor):
                continue
            # Never send the aircraft back through a known return on the next leg.
            exit_leg=LineString([end,nxt])
            exit_buffer=exit_leg.buffer((clearance+.05)/math.cos(math.pi/128),quad_segs=32)
            if not mapped.contains_properly(exit_buffer) or not visible.contains_properly(exit_buffer):
                continue
            blocked=False
            for i,d in enumerate(scan.ranges):
                if d>=scan.max_m:
                    continue
                a=motion.yaw+math.radians(scan.offset_deg+i*5)
                hit=Point(d*math.sin(a),d*math.cos(a))
                if exit_leg.distance(hit)<=clearance+d*math.radians(7.5):
                    blocked=True
                    break
            if not blocked:
                return Decision("divert",f"Forward obstruction. Skip survey item {s} and rejoin at {j}.",j)
        return Decision("pilot","Forward obstruction. No alternate passed the map, turn and sweep checks.")
