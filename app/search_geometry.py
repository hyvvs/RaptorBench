"""Generate one connected sweep in a local horizontal fence with fixed holes.

Only geometric tests are performed here. The checked paths are the entire
waypoint polyline and a second model with tangent circular fillets. A real
aircraft need not follow either. Home is used as a nominal endpoint when
screening egress. This module has no flight interface or observation inputs.
"""
from dataclasses import dataclass
from functools import lru_cache
import math

if __package__:
    from .field_area import Area
    from .survey_map import _positive
    from .transects import _inverse
else:
    from field_area import Area
    from survey_map import _positive
    from transects import _inverse


@dataclass(frozen=True)
class Turn:
    index: int  # Index in (home, takeoff, *points, home).
    angle_deg: float  # Positive to the left on the east/north map.
    trim_m: float  # Length consumed on each incident leg.
    entry: tuple  # Latitude and longitude of each tangent contact.
    exit: tuple


@dataclass(frozen=True)
class Sweep:
    points: tuple
    length_m: float  # Waypoint chords including launch and excluding recovery.
    axis: str
    passes: int
    skipped: int
    turns: tuple
    passes_m: float  # Total nominal pass length before tangent trimming.
    home_chord_m: float


@dataclass(frozen=True)
class _Node:
    ll: tuple
    xy: tuple


@dataclass(frozen=True)
class _Path:
    nodes: tuple
    length: float
    turns: tuple = ()
    trim: float = 0.


def _delta(a, b):
    return b[0] - a[0], b[1] - a[1]


def _unit(a, b):
    x, y = _delta(a, b)
    length = math.hypot(x, y)
    return x / length, y / length


def _move(a, unit, length):
    return (a[0] + unit[0]*length, a[1] + unit[1]*length)


def _inset(area, margin):
    """Conservative offset. Compensate for chords that approximate round joins."""
    from shapely import prepare
    from shapely.geometry import Point, Polygon
    from shapely.ops import unary_union

    q = 48
    sec = 1. / math.cos(math.pi/(4*q))

    def region(shape, outside):
        # The extra 5 cm is a numerical guard for projection and rounding.
        d = margin + .05
        if shape.radius is not None:
            r = (shape.radius + d)*sec if outside else shape.radius - d
            return Point(*shape.points[0]).buffer(r, quad_segs=q)
        return Polygon(shape.points).buffer((d if outside else -d)*sec, quad_segs=q)

    footprint = region(area._include, False)
    if area._holes:
        footprint = footprint.difference(unary_union([region(h, True) for h in area._holes]))
    if footprint.is_empty or not footprint.is_valid or footprint.area <= 0:
        raise ValueError("No searchable area remains inside the requested map margin.")
    prepare(footprint)
    return footprint


class _Map:
    def __init__(self, area, margin, radius):
        from shapely.geometry import LineString, MultiPoint
        self.area, self.margin, self.r = area, margin, radius
        self.space = _inset(area, margin)
        self.inverse = _inverse(next(s.points[0] for s in area.shapes if s.inclusion))
        self.padding = .1  # Numerical separation between neighbour fillets.

        @lru_cache(maxsize=16384)
        def chord(a, b):
            return self.space.covers(LineString((a,b)))

        @lru_cache(maxsize=16384)
        def corner(a,b,c):
            incoming, outgoing = _unit(a,b), _unit(b,c)
            cos = incoming[0]*outgoing[0] + incoming[1]*outgoing[1]
            sin = incoming[0]*outgoing[1] - incoming[1]*outgoing[0]
            angle = math.atan2(sin,cos)
            if abs(angle) > math.radians(135):
                return None
            trim = self.r * math.tan(.5*abs(angle))
            p, q = _move(b,incoming,-trim), _move(b,outgoing,trim)
            # Every point of the ideal arc lies inside the tangent triangle.
            # Test the whole hull so an enclosed exclusion also fails.
            if not self.space.covers(MultiPoint((p,b,q)).convex_hull):
                return None
            return (math.degrees(angle), trim, p, q)

        self.chord, self.corner = chord, corner

    def node(self,ll):
        point = tuple(round(v,7) for v in ll)
        return _Node(point,self.area._project(point,"Survey coordinate"))

    def local(self,xy):
        return self.node(self.inverse(*xy))

    def extend(self,state,dest):
        """Finalize the pending corner and reserve its trim on the next leg."""
        a,b = (n.xy for n in state.nodes[-2:])
        c = dest.xy
        length = math.dist(b,c)
        if length < self.padding or not self.chord(b,c):
            return None
        values = self.corner(a,b,c)
        if values is None:
            return None
        angle,trim,p,q = values
        if (state.trim + trim + self.padding > math.dist(a,b)
                or trim + self.padding > length):
            return None
        item = Turn(len(state.nodes)-1,angle,trim,self.inverse(*p),self.inverse(*q))
        return _Path(state.nodes+(dest,),state.length+length,state.turns+(item,),trim)

    def lanes(self, axis, spacing):
        from shapely.geometry import LineString
        left,bottom,right,top = self.space.bounds
        horizontal = axis == "E–W"
        lo,hi = (bottom,top) if horizontal else (left,right)
        if spacing < (hi-lo)/128.:
            raise ValueError("More than 128 search rows. Increase spacing or split the area.")
        rows = math.ceil((hi-lo)/spacing)
        start = (lo+hi - spacing*(rows-1))*.5
        # Interlace rows when the pitch is narrower than a U-shaped connection.
        stride = min(rows,math.ceil((2*self.r+self.padding)/spacing))
        order = [i for offset in range(stride) for i in range(offset,rows,stride)]

        def parts(g):
            if g.geom_type == "LineString" and g.length > 1e-4:
                yield g
            for child in getattr(g,"geoms",()):
                yield from parts(child)

        lines,total = [],0
        for row in order:
            value = start + spacing*row
            ends = ((left-1,value),(right+1,value)) if horizontal else ((value,bottom-1),(value,top+1))
            sections = self.space.intersection(LineString(ends))
            for part in sorted(parts(sections),key=lambda p:p.bounds):
                total += 1
                if total > 192:
                    raise ValueError("Too many split survey lines. Increase spacing or split the area.")
                # Leave room to connect lanes beside curved boundaries. The
                # actual turns and all joins are independently checked later.
                inset = .32*self.r + .1
                if part.length <= 2*inset + 2*self.r + self.padding:
                    continue
                a,b = part.coords[0],part.coords[-1]
                heading = _unit(a,b)
                pair = (self.local(_move(a,heading,inset)), self.local(_move(b,heading,-inset)))
                if self.chord(pair[0].xy,pair[1].xy):
                    lines.append(pair)
        return lines,total

    def start(self,home,takeoff):
        length = math.dist(home.xy,takeoff.xy)
        if length < self.padding or not self.chord(home.xy,takeoff.xy):
            raise ValueError("The launch leg needs distinct positions clear of the boundary and exclusions.")
        return _Path((home,takeoff),length)

    def connect(self,state,leg,allow_bend):
        """Try a direct join, then one candidate bend for an obstructed join."""
        def try_from(prefix):
            for point in leg:
                prefix = self.extend(prefix,point)
                if prefix is None:
                    return None
            return prefix

        result = try_from(state)
        if result is not None or not allow_bend:
            return result
        a,b = (node.xy for node in state.nodes[-2:])
        c = leg[0].xy
        dx,dy = _unit(a,b)
        bends = [(b[0],c[1]),(c[0],b[1])]
        for sign in (-1.,1.):
            side = (-sign*dy,sign*dx)
            for multiple in (2.4,3.8):
                bends.append(_move(b,side,self.r*multiple))
            # Biased inward bend for rounded outer boundaries.
            bends.append(_move(b,(side[0]*.8-dx*.6,side[1]*.8-dy*.6),self.r*3.8))
        for bend in sorted(bends,key=lambda e:math.dist(b,e)+math.dist(e,c)):
            if not self.chord(b,bend):
                continue
            prefix = self.extend(state,self.local(bend))
            if prefix:
                path = try_from(prefix)
                if path:
                    return path
        return None


def _sweeps(world, home, initial, axis, lines, total, cap):
    """Compare two sweep directions and several entry orders with limited bends."""
    if len(lines)<2:
        return
    # Prefer ordered passes but allow a deferred interval (for instance the
    # opposite side of a hole) in a second traversal when possible.
    orders = [lines, list(reversed(lines))]
    closest = min(range(len(lines)),key=lambda i:
                  min(math.dist(n.xy,initial.nodes[-1].xy) for n in lines[i]))
    if 0 < closest < len(lines)-1:
        orders.append(lines[closest:]+list(reversed(lines[:closest])))
    seen = set()
    for order in orders:
        for first_reverse in (False,True):
            state = initial
            count = 0
            nominal = 0.
            direction = first_reverse
            pending = list(order)
            for _ in range(2):
                deferred = []
                for item in pending:
                    if len(state.nodes)-2 + 2 > cap:
                        break
                    options = (item[::-1],item) if direction else (item,item[::-1])
                    added = None
                    for bend in (False,True):
                        # Bounded effort for unreachable regions or a small cap.
                        if bend and len(state.nodes)-2 + 3 > cap:
                            break
                        for candidate in options:
                            added = world.connect(state,candidate,bend)
                            if added is not None:
                                direction = candidate==item
                                break
                        if added is not None:
                            break
                    if added is None:
                        deferred.append(item)
                        continue
                    state = added
                    nominal += math.dist(item[0].xy,item[1].xy)
                    count += 1
                    if count < 2 or state.nodes in seen:
                        continue
                    seen.add(state.nodes)
                    closed = world.connect(state,(home,),len(state.nodes)-2 < cap)
                    if closed is None:
                        continue
                    points = tuple(n.ll for n in closed.nodes[2:-1])
                    final = math.dist(closed.nodes[-2].xy,home.xy)
                    yield Sweep(points,closed.length-final,axis,count,total-count,closed.turns,nominal,final)
                pending = list(reversed(deferred))
                if not pending or count == 0:
                    break


def verify_turns(area, points, margin_m, radius_m):
    """Check a specified polyline including all internal tangent fillets.

    For a changed recovery direction, pass the whole layout with the chosen
    exit coordinate last, so the final corner cannot overlap the one before.
    The terminal coordinate itself is not a turn, orbit or landing model.
    """
    if not isinstance(area,Area):
        raise ValueError("Choose a supported study area.")
    margin = _positive(margin_m,"Map margin")
    radius = _positive(radius_m,"Turn radius")
    if margin >= 10_000 or radius >= 10_000:
        raise ValueError("Use settings within the local 10 km map.")
    area.check_route(points,margin)
    world = _Map(area,margin,radius)
    nodes = tuple(world.node(point) for point in points)
    area.check_route(tuple(p.ll for p in nodes),margin)
    state = world.start(*nodes[:2])
    for i,dest in enumerate(nodes[2:],1):
        state = world.extend(state,dest)
        if state is None:
            raise ValueError(f"Insufficient turn space or map clearance at corner {i}.")
    return state.turns


def build(area, home, takeoff, spacing_m, margin_m, radius_m, *, max_points=60, budget_m=None):
    """Find a screened horizontal sweep, or raise ValueError when no route fits.

    All returned points are after takeoff. Counts are individual split grid
    segments on the selected axis. No assumptions about target positions,
    camera coverage, altitude, landing or endurance enter the search. An
    optional length limit includes launch, chords and a nominal direct
    leg home. A separate recovery check is needed for other endpoints.
    """
    if not isinstance(area, Area):
        raise ValueError("Choose a supported study area.")
    spacing = _positive(spacing_m,"Survey line spacing")
    margin = _positive(margin_m,"Map margin")
    radius = _positive(radius_m,"Turn radius")
    if spacing > 20_000 or margin >= 10_000 or radius >= 10_000:
        raise ValueError("Use settings within the local 10 km map.")
    if type(max_points) is not int or not 4 <= max_points <= 62:
        raise ValueError("Allow 4 to 62 survey waypoints after takeoff.")
    if budget_m is not None:
        budget_m = _positive(budget_m,"Route budget")
    area.check_route([home,takeoff],margin)
    world = _Map(area,margin,radius)
    launch,end = world.node(home),world.node(takeoff)
    initial = world.start(launch,end)
    candidates, errors = [],[]
    for axis in ("E–W","N–S"):
        try:
            lines,total = world.lanes(axis,spacing)
        except ValueError as exc:
            errors.append(str(exc))
            continue
        candidates.extend(_sweeps(world,launch,initial,axis,lines,total,max_points))
    if not candidates:
        if len(errors)==2:
            raise ValueError(errors[0])
        raise ValueError("No connected sweep with at least two passes and a nominal path home fits. "
                         "Check the launch direction, area, spacing and aircraft turn space.")
    if budget_m is not None:
        candidates = [s for s in candidates if s.length_m + s.home_chord_m <= budget_m]
        if not candidates:
            raise ValueError("No screened two-pass survey and nominal return fit the route budget.")
    # Maximize nominal scan line length, then minimize connector effort.
    winner = max(candidates,key=lambda s:(s.passes_m,-(s.length_m+s.home_chord_m)))
    area.check_route((launch.ll,end.ll,*winner.points,launch.ll),margin)
    area.check_route((home,takeoff,*winner.points,home),margin)
    return winner
