"""Offline horizontal containment for a local QGroundControl geofence.

Coordinates are (latitude, longitude) in degrees. Projected edges and test
segments are straight chords in the WGS84 tangent plane of the inclusion's
first coordinate. A circle's radius is in that same plane. This approximation
does not represent terrain, altitude, positioning uncertainty or actual turns.
"""
from dataclasses import dataclass, field
import json
import math
from pathlib import Path

if __package__:
    from .survey_map import _angles, _distance, _number, _plane, _positive
else:
    from survey_map import _angles, _distance, _number, _plane, _positive


_MAX_POINTS = 256
_MAX_BYTES = 1024 * 1024
_EPS = 1e-6  # metres, for floating point comparisons only


@dataclass(frozen=True)
class Shape:
    inclusion: bool
    points: tuple[tuple[float, float], ...]
    radius: float | None = None

    def __post_init__(self):
        if type(self.inclusion) is not bool:
            raise ValueError("A fence needs a true or false inclusion flag.")
        if not isinstance(self.points, (list, tuple)) or not 1 <= len(self.points) <= _MAX_POINTS:
            raise ValueError("Check the fence points. At most 256 coordinates are supported.")
        if self.radius is None:
            if len(self.points) < 3:
                raise ValueError("A polygon needs at least three vertices.")
        else:
            if len(self.points) != 1:
                raise ValueError("A fixed circle needs exactly one centre.")
            radius = _positive(self.radius, "Circle radius")
            if not _EPS < radius <= 10000:
                raise ValueError("Choose a measurable circle with a radius up to 10 km.")
            object.__setattr__(self, "radius", radius)
        normalized = []
        for point in self.points:
            _angles(point, "Fence point")
            normalized.append((float(point[0]), float(point[1])))
        object.__setattr__(self, "points", tuple(normalized))


def _side(a, b, p):
    return (b[0]-a[0])*(p[1]-a[1]) - (b[1]-a[1])*(p[0]-a[0])


def _gap(a, b, c, d):
    """Minimum distance between closed line segments, including point segments."""
    if _side(a, b, c)*_side(a, b, d) < 0 and _side(c, d, a)*_side(c, d, b) < 0:
        return 0.
    # Includes collinear overlap, endpoint contact and zero-length segments.
    return min(_distance(a, b, c), _distance(a, b, d),
               _distance(c, d, a), _distance(c, d, b))


def _check_polygon(points, edges):
    n = len(points)
    for i, (a, b) in enumerate(edges):
        if math.dist(a, b) <= _EPS:
            raise ValueError("Repeated vertex. Omit a duplicate closing point.")
        c = points[(i+2) % n]
        if min(_distance(a, b, c), _distance(b, c, a)) <= _EPS:
            raise ValueError("Polygon turns back on itself or has repeated points.")
        for j in range(i+2, n):
            if i == 0 and j == n-1:
                continue
            if _gap(a, b, *edges[j]) <= _EPS:
                raise ValueError("A polygon edge touches or crosses another edge.")
    twice_area = math.fsum(_side(points[0], a, b) for a, b in edges)
    if abs(twice_area) <= _EPS * math.fsum(math.dist(a, b) for a, b in edges):
        raise ValueError("A polygon must enclose a measurable area.")


@dataclass(frozen=True)
class _Region:
    points: tuple
    edges: tuple
    radius: float | None

    @classmethod
    def projected(cls, shape, project):
        pts = tuple(project(p, "Fence point") for p in shape.points)
        edges = ()
        if shape.radius is None:
            edges = tuple(zip(pts, pts[1:] + pts[:1]))
            _check_polygon(pts, edges)
        elif math.hypot(*pts[0]) + shape.radius > 10_000 + _EPS:
            raise ValueError("The entire circle must be within the local 10 km area.")
        return cls(pts, edges, shape.radius)

    def signed(self, p):
        """Positive inside this single region, regardless of polygon winding."""
        if self.radius is not None:
            return self.radius - math.dist(p, self.points[0])
        x, y = p
        inside = False
        nearest = math.inf
        for a, b in self.edges:
            nearest = min(nearest, _distance(a, b, p))
            if (a[1] > y) != (b[1] > y):
                hit = a[0] + (b[0]-a[0])*(y-a[1])/(b[1]-a[1])
                if x < hit:
                    inside = not inside
        return nearest if inside else -nearest

    def crosses(self, a, b, margin):
        return any(_gap(a, b, c, d) <= margin + _EPS for c, d in self.edges)

    def contains(self, other):
        if other.radius is not None:
            return self.signed(other.points[0]) > other.radius + _EPS
        # A circle is convex. A concave polygon also needs edge tests.
        return all(self.signed(p) > _EPS for p in other.points) and not any(
            self.crosses(a, b, 0) for a, b in other.edges)

    def overlaps(self, other):
        if other.radius is not None:
            return self.signed(other.points[0]) >= -other.radius - _EPS
        if self.radius is not None:
            return other.overlaps(self)
        return (self.signed(other.points[0]) >= -_EPS or
                other.signed(self.points[0]) >= -_EPS or
                any(self.crosses(a, b, 0) for a, b in other.edges))


@dataclass(frozen=True)
class Area:
    """One simple inclusion boundary with disjoint, strictly interior holes."""
    shapes: tuple[Shape, ...]
    _project: object = field(init=False, repr=False, compare=False)
    _include: _Region = field(init=False, repr=False, compare=False)
    _holes: tuple = field(init=False, repr=False, compare=False)

    def __post_init__(self):
        if (not isinstance(self.shapes, (tuple, list)) or len(self.shapes) > _MAX_POINTS
                or not all(isinstance(s, Shape) for s in self.shapes)
                or sum(len(s.points) for s in self.shapes) > _MAX_POINTS):
            raise ValueError("Use fence shapes containing at most 256 coordinates in total.")
        shapes = tuple(self.shapes)
        include = [s for s in shapes if s.inclusion]
        if len(include) != 1:
            raise ValueError("Choose exactly one inclusion circle or polygon.")
        project = _plane(include[0].points[0])
        outer = _Region.projected(include[0], project)
        holes = []
        for shape in shapes:
            if shape.inclusion:
                continue
            region = _Region.projected(shape, project)
            if not outer.contains(region):
                raise ValueError("Keep each exclusion strictly inside the inclusion boundary.")
            if any(region.overlaps(hole) for hole in holes):
                raise ValueError("Exclusions must be separate, without contact or overlap.")
            holes.append(region)
        object.__setattr__(self, "shapes", shapes)
        object.__setattr__(self, "_project", project)
        object.__setattr__(self, "_include", outer)
        object.__setattr__(self, "_holes", tuple(holes))

    def _clearance(self, p):
        gap = self._include.signed(p)
        for hole in self._holes:
            gap = min(gap, -hole.signed(p))
        return 0. if abs(gap) <= _EPS else gap

    def clearance(self, point):
        """Signed metres. Positive permitted, negative forbidden, zero on a boundary."""
        return self._clearance(self._project(point, "Position"))

    def check_route(self, points, margin_m):
        """Require all straight segments to remain strictly beyond the supplied margin."""
        margin = _number(margin_m, "Boundary margin")
        if margin < 0:
            raise ValueError("The boundary margin cannot be negative.")
        if not isinstance(points, (tuple, list)) or not 2 <= len(points) <= 1000:
            raise ValueError("Check between two and 1000 positions.")
        route = []
        for i, item in enumerate(points, 1):
            p = self._project(item, f"Point {i}")
            if self._clearance(p) <= margin + _EPS:
                raise ValueError(f"Point {i} is outside the permitted area or inside its margin.")
            route.append(p)
        for i, (a, b) in enumerate(zip(route, route[1:]), 1):
            # For a circular inclusion both endpoints suffice by convexity.
            if self._include.crosses(a, b, margin):
                raise ValueError(f"Leg {i} crosses or approaches the outer boundary.")
            for hole in self._holes:
                if hole.radius is None:
                    conflict = hole.crosses(a, b, margin)
                else:
                    conflict = _distance(a, b, hole.points[0]) <= hole.radius + margin + _EPS
                if conflict:
                    raise ValueError(f"Leg {i} reaches an exclusion or its margin.")

    def describe(self):
        count = len(self._holes)
        outer = (f"circle of radius {self._include.radius:g} m" if self._include.radius is not None
                 else f"polygon with {len(self._include.points)} vertices")
        return f"One inclusion {outer} and {count} exclusion{'s' if count != 1 else ''}. Horizontal only."


def _unique(items):
    result = dict(items)
    if len(result) != len(items):
        raise ValueError("Duplicate JSON field in the QGroundControl plan.")
    return result


def _version(data, value):
    return isinstance(data, dict) and type(data.get("version")) is int and data["version"] == value


def _bad_constant(_):
    raise ValueError("Invalid numeric constant in the QGroundControl plan.")


def parse_area(data: bytes) -> Area:
    """Read only fixed QGC plan fence geometry. Mission and rally data are not interpreted."""
    if not isinstance(data, bytes) or len(data) > _MAX_BYTES:
        raise ValueError("Use a UTF-8 QGroundControl plan no larger than 1 MiB.")
    try:
        plan = json.loads(data.decode("utf-8-sig"), object_pairs_hook=_unique, parse_constant=_bad_constant)
    except (RecursionError, UnicodeError, json.JSONDecodeError) as exc:
        raise ValueError("Cannot parse the UTF-8 QGroundControl plan.") from exc
    if not _version(plan, 1) or plan.get("fileType") != "Plan":
        raise ValueError("Choose a QGroundControl Plan version 1.")
    fence = plan.get("geoFence")
    if (not _version(fence, 2) or set(fence) != {"version", "circles", "polygons"}
            or not isinstance(fence["circles"], list) or not isinstance(fence["polygons"], list)):
        raise ValueError("Use a version 2 geoFence with circles and polygons only.")
    shapes = []
    for key in ("circle", "polygon"):
        for item in fence[key + "s"]:
            if not _version(item, 1) or set(item) != {"version", "inclusion", key}:
                raise ValueError("Use fixed circles or polygons version 1. Home-centred fences are unsupported.")
            if key == "circle":
                circle = item[key]
                if not isinstance(circle, dict) or set(circle) != {"center", "radius"}:
                    raise ValueError("A fixed circle requires a centre and radius.")
                radius = _positive(circle["radius"], "Circle radius")
                shape = Shape(item["inclusion"], (circle["center"],), radius)
            else:
                shape = Shape(item["inclusion"], item[key])
            shapes.append(shape)
            if len(shapes) > _MAX_POINTS:
                raise ValueError("Use at most 256 fence coordinates.")
    return Area(tuple(shapes))


def load_area(path) -> Area:
    try:
        source = Path(path)
        if not source.is_file():
            raise ValueError("Select a local QGroundControl plan.")
        with source.open("rb") as stream:
            data = stream.read(_MAX_BYTES + 1)
    except (OSError, TypeError) as exc:
        raise ValueError("Cannot read the QGroundControl plan.") from exc
    return parse_area(data)
