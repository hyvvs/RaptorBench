"""Instantaneous, sampled Livox evidence for a level horizontal corridor.

No mission, control or ROS state lives here. Inputs come from one ROSFeed
with raw forward / left / up points at the sensor origin. The returned
bins are centred at 0, 5, ... 355 degrees clockwise from levelled forward.

A positive range is a sampled bound, never a proof of empty volume. Only
rays with a clean positive return can support a radial station. At each
station we require angular and vertical coverage, including rays above and
below the protected band. The original scan treats every return as a
potential horizontal obstruction. An explicitly requested layer can omit a
hit only when its measured height clears the entire candidate altitude band.
Tagged points can veto, but cannot supply positive evidence. Aligned near
returns on both sides of a short gap can veto apparent background clearance.
That hypothesis never creates a hit, a tracked echo or a map point.

start_m excludes the inner region from sampling. With zero start the first
station is one radial increment out. The near field always requires separate
coverage. Rays cannot rule out wires, holes between samples, missed echoes
or moving obstacles. Attitude is one pose for the whole sweep. The caller
must reject unsynchronised poses, account for motion and installation error
and supply a tested conservative usable range and sampling resolution.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math
import numpy as np

if __package__:
    from .livox_input import Cloud, MAX_AGE, MAX_POINTS
else:
    from livox_input import Cloud, MAX_AGE, MAX_POINTS

_BINS = 72
_WIDTH = math.tau / _BINS
_ZERO = (0.,) * _BINS
# Never extend the claimed horizon beyond the Mid-360L comparison range.
_MAX_RANGE = 45.


@dataclass(frozen=True)
class Review:
    """Bounded samples for offline review, never a source of clear space."""
    total: int
    nulls: int
    tagged: int
    limit_m: float
    points: tuple  # forward cm, right cm, up cm, tag


@dataclass(frozen=True, eq=False)
class _Geometry:
    """Full precision, one sweep only. Arrays exclude exact nulls."""
    radius: np.ndarray
    height: np.ndarray
    bearing: np.ndarray             # in sector units, 0.5 is forward
    native: np.ndarray              # sin(elevation) in the sensor frame
    lengths: np.ndarray
    tags: np.ndarray
    max_m: float
    half_height_m: float
    cell_m: float
    uncertainty_m: float
    start_m: float

    def untrusted(self):
        # A long return may support a shorter ray, but its endpoint height
        # must not be used to authorise travel above or below the contact.
        return (self.tags!=0) | (self.lengths>self.max_m-self.uncertainty_m)


@dataclass(frozen=True)
class Evidence:
    ranges: tuple[float, ...]        # 0 = unknown or blocked
    nearest_m: float | None           # conservative horizontal distance
    known: int                        # number with a positive sampled bound
    hits: tuple[float | None, ...]    # None = no evidence of a hit, never clear
    # Keep one unsmeared horizontal position per occupied bin for the extra
    # motion veto. Adjacent copies in hits are not separate physical objects.
    echoes: tuple[tuple[float, float], ...] | None = None  # forward, right
    midpoint: float | None = None  # estimated host monotonic seconds
    review: Review | None = None
    vertical: _Geometry | None = field(default=None,repr=False,compare=False)
    span_veto: tuple[int, ...] = ()  # sampled sectors clipped by a possible thin span


def _review(radius, height, bearing, lengths, tags, total, max_m, half_height):
    """Keep the closest slant hit in three height bands per 5 degree sector.

    The static and motion checks still consume all their original inputs.
    Never extrapolate a ground plane from a below-band return.
    """
    inside = np.flatnonzero(lengths <= max_m)
    samples = ()
    if len(inside):
        bands = np.where(height < -half_height, 0, np.where(height > half_height, 2, 1))
        ids = bands * _BINS + bearing.astype(int)
        closest = np.full(_BINS*3, np.inf)
        np.minimum.at(closest, ids[inside], lengths[inside])
        choices = inside[lengths[inside] == closest[ids[inside]]]
        rows = choices[np.unique(ids[choices], return_index=True)[1]]
        a = (bearing[rows]-.5)*_WIDTH
        xyz = np.column_stack((radius[rows]*np.cos(a), radius[rows]*np.sin(a), height[rows]))
        cm = np.rint(100.*xyz).astype(int)
        samples = tuple(map(tuple, np.column_stack((cm,tags[rows])).tolist()))
    return Review(total, total-len(radius), int(np.count_nonzero(tags)), max_m, samples)


def log_fields(scan, horizon_m, half_height_m):
    """Diagnostic payload for one guidance log row. Distances rounded down."""
    if scan.review is None:
        return None  # Older, manually constructed Evidence has no raw returns.
    review = scan.review
    return dict(schema=1, total=review.total, nulls=review.nulls, tagged=review.tagged,
                limit_m=review.limit_m, half_height_m=half_height_m, horizon_m=horizon_m,
                ranges_cm=tuple(math.floor(d*100) for d in scan.ranges),
                samples_fru_cm_tag=review.points, span_veto=scan.span_veto)


def _finite(*values):
    return all(type(x) in (float, int) and math.isfinite(x) for x in values)


def _clock(c):
    if (not isinstance(c, Cloud)
            or not _finite(c.span_s, c.received, c.delivery_s)
            or not .075 <= c.span_s <= .125 or c.received < 0
            or not 0 <= c.delivery_s <= MAX_AGE - c.span_s
            or type(c.stamp_ns) is not int or c.stamp_ns <= 0
            or type(c.ordinal) is not int or c.ordinal <= 0
            or type(c.generation) is not int or c.generation < 0
            or (c.sequence is not None and
                (type(c.sequence) is not int or c.sequence <= 0))):
        raise ValueError("Invalid 10 Hz Livox timing or identity metadata.")


def continuity(previous: Cloud | None, current: Cloud) -> None:
    """Reject missing delivered frames and discontinuous device timing.

    A reread of the same immutable object is allowed. Call evidence with
    a fresh now even on rereads. Do not mix publishers or feed instances.
    """
    _clock(current)
    if previous is None or current is previous:
        return
    _clock(previous)
    gap_ns = current.stamp_ns - previous.stamp_ns - round(previous.span_s * 1e9)
    # A queue can deliver frames in order while transport delay causes the
    # estimated midpoints to overlap or reverse. Never fuse this timing.
    dt = (current.received-current.delivery_s-current.span_s/2 -
          (previous.received-previous.delivery_s-previous.span_s/2))
    if (current.generation != previous.generation
            or current.ordinal != previous.ordinal + 1
            or not 0 < dt <= MAX_AGE
            or not 0 < current.received - previous.received <= MAX_AGE
            or not 0 < gap_ns <= 25_000_000
            or (previous.sequence is not None and current.sequence != previous.sequence + 1)):
        raise ValueError("Interrupted Livox stream. Recheck the sensor and timing.")


def _level(points, roll, pitch):
    # Convert the sensor's FLU frame to aircraft FRD, then apply PX4 roll
    # (right wing down positive) and pitch (nose up positive). Omit yaw.
    x, left, up = points.T
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    right = -cr * left + sr * up
    down = -sr * left - cr * up
    forward = cp * x + sp * down
    height = sp * x - cp * down
    radius = np.hypot(forward, right)
    bearing = (np.arctan2(right, forward) / _WIDTH + .5) % _BINS
    bearing[bearing == _BINS] = 0.  # floating point wrap at the seam
    return radius, height, bearing


def _nearest_rows(radius, bearing, max_m):
    """Nearest physical echo in each bin, ties resolved by acquisition order."""
    bins = bearing.astype(int)
    nearest = np.full(_BINS, np.inf)
    np.minimum.at(nearest, bins, radius)
    chosen = np.flatnonzero((radius <= max_m) & (radius == nearest[bins]))
    return chosen[np.unique(bins[chosen], return_index=True)[1]] if len(chosen) else chosen


def _echoes(radius, bearing, use):
    """Unsmeared XY measurements, including tagged veto points."""
    if not len(use):
        return ()
    angle = (bearing[use]-.5)*_WIDTH
    return tuple((float(x), float(y)) for x, y in
                 zip(radius[use]*np.cos(angle), radius[use]*np.sin(angle)))


def _span_caps(radius, bearing, height, use, uncertainty):
    """Veto-only check for a possible line crossing a background gap.

    Two adjacent sectors at each end must support the same 3D line.
    No single pair, inferred sky ray or smooth background can supply the
    four end measurements and the intervening depth discontinuity. Two
    separate but aligned edges may still cause a conservative false veto.
    Thresholds describe a bounded geometric hypothesis, not wire detection
    specifications. No more than 72 nearest measurements are tested.
    """
    caps = np.full(_BINS, np.inf)
    if len(use) < 4:
        return caps
    ids = bearing[use].astype(int)
    depth = np.full(_BINS, np.inf)
    np.minimum.at(depth, bearing.astype(int), radius)
    anchor = np.zeros(_BINS, dtype=bool)
    anchor[ids] = True
    theta = (bearing[use]-.5)*_WIDTH
    xyz = np.empty((_BINS, 3))
    xyz[ids] = np.column_stack((radius[use]*np.cos(theta),
                                radius[use]*np.sin(theta), height[use]))
    tolerance = min(.25, .08+uncertainty)
    # At most five intervening 5-degree sectors and a twelve-metre chord.
    # Require at least one metre of extra depth inside the opening.
    for left in ids:
        before = (left-1) % _BINS
        if not anchor[before]:
            continue
        through = math.inf
        for gap in range(2, 7):
            right = (left+gap) % _BINS
            after = (right+1) % _BINS
            through = min(through, depth[right-1])
            if through <= depth[left]+1.:
                break
            if (not anchor[after] or not anchor[right]
                    or through <= depth[right]+1.):
                continue
            a, b = xyz[left], xyz[right]
            vec = b-a
            length = math.hypot(*vec)
            if not .5 <= length <= 12.:
                continue
            axis = vec/length
            # Both flanking measurements must extend the line, with a
            # resolvable baseline and small cross-track and height residuals.
            outside = (a-xyz[before], xyz[after]-b)
            if any(not .25 <= (along := float(d@axis)) <= 4.5 or
                   math.hypot(*(d-along*axis)) > tolerance for d in outside):
                continue
            delta = vec[:2]
            denom = float(delta@delta)
            if denom < .25:
                continue
            f = max(0., min(1., -float(a[:2]@delta)/denom))
            bound = max(0., math.hypot(*(a[:2]+f*delta))-uncertainty-tolerance)
            for i in range(1, gap):
                k = (left+i) % _BINS
                caps[k] = min(caps[k], bound)
    return caps


def _contacts(radius, bearing, uncertainty):
    """Cover every azimuth bin possibly occupied by an uncertain hit."""
    near = np.full(_BINS, np.inf)
    np.minimum.at(near, bearing.astype(int), radius)
    if near.min() <= uncertainty:
        # Even the horizontal bearing is unknown at zero separation.
        return np.zeros(_BINS)
    if uncertainty > 0:
        # For a nonempty bin, the nearest return gives the largest possible
        # angular error. Add one bin for the unknown in-bin hit location.
        spread = np.floor(np.arcsin(uncertainty / near) / _WIDTH) + 1
        i = np.arange(_BINS)
        apart = np.abs(i[:, None] - i)
        overlap = np.minimum(apart, _BINS - apart) <= spread
        near = np.where(overlap, near, np.inf).min(axis=1)
    return near - uncertainty


def _spacing(heights, azimuths, col, row, subdivisions, layers, distance, cell_m):
    """Screen gaps between neighbouring cells using actual witness positions.

    Two occupied cells can still have a gap nearly twice their nominal size.
    Empty cells have infinite low and negative infinite high, so either
    missing neighbour also fails the test. Each inner cell's own extent is
    already at most cell_m. Samples at different heights cannot fill a
    missing azimuth within one layer.
    """
    index = col * layers + row
    count = _BINS * subdivisions * layers

    def edges(values):
        low, high = np.full(count, np.inf), np.full(count, -np.inf)
        np.minimum.at(low, index, values)
        np.maximum.at(high, index, values)
        return (a.reshape(_BINS, subdivisions, layers) for a in (low, high))

    low, high = edges(heights)
    covered = ((low[:,:,1:]-high[:,:,:-1]) <= cell_m).all(axis=(1,2))
    if subdivisions > 1 and covered.any():
        left, right = edges(azimuths)
        gaps = (left[:,1:,:]-right[:,:-1,:])*_WIDTH*distance
        covered &= (gaps <= cell_m).all(axis=(1,2))
    return covered


def evidence(cloud: Cloud, *, roll, pitch, now, max_m, half_height_m,
             cell_m, uncertainty_m, start_m=0.) -> Evidence:
    """Compute one frame's ray-sampled bounds in metres. Angles in radians.

    max_m is the validated slant limit. uncertainty_m is a conservative
    spatial allowance. cell_m controls maximum radial step, angular arc
    length and vertical cell height. A return must be strictly beyond the
    station. A missed cell ends the supported run for that whole sector.
    No interpolation, frame accumulation or inferred sky returns.
    """
    _clock(cloud)
    if not _finite(now) or not 0 <= now - cloud.received <= MAX_AGE - cloud.delivery_s - cloud.span_s:
        raise ValueError("Stale Livox sweep or invalid clock.")
    if (not _finite(roll, pitch, max_m, half_height_m, cell_m, uncertainty_m, start_m)
            or abs(roll) > math.pi or abs(pitch) >= math.pi / 2
            or not 0 < max_m <= _MAX_RANGE or not 0 <= uncertainty_m < max_m
            or not 0 < half_height_m <= max_m or not 0 < cell_m <= max_m
            or not 0 <= start_m < max_m - uncertainty_m):
        raise ValueError("Check Livox pose, range, height band, resolution and uncertainty.")
    points = np.asarray(cloud.points)
    tags = np.asarray(cloud.tags)
    if (points.ndim != 2 or points.shape[1] != 3 or len(points) > MAX_POINTS
            or points.dtype.kind not in "iuf" or tags.shape != (len(points),)
            or tags.dtype != np.uint8 or not np.isfinite(points).all()):
        raise ValueError("Invalid Livox points or tags.")
    points = points.astype(float, copy=False)
    if np.any(np.abs(points) > 100.1):
        raise ValueError("Invalid Livox coordinate units or origin.")
    length = np.linalg.norm(points, axis=1)
    if np.any(length > 100.1):
        raise ValueError("Livox returns exceed the sensor cutoff.")
    valid = length > 0  # exact nulls in the driver have neither range nor direction
    points = points[valid]
    radius, height, bearing = _level(points, roll, pitch)
    lengths, marks = length[valid],tags[valid]
    native = points[:,2]/lengths
    for values in (radius,height,bearing,native,lengths,marks):
        values.setflags(write=False)
    geometry = _Geometry(radius,height,bearing,native,lengths,marks,max_m,half_height_m,
                         cell_m,uncertainty_m,start_m)
    midpoint = cloud.received - cloud.delivery_s - cloud.span_s / 2
    review = _review(radius,height,bearing,lengths,marks,len(tags),max_m,half_height_m)
    return _bounds(geometry,midpoint,review)


def occupied(scan: Evidence) -> np.ndarray:
    """All near endpoints in level forward/right/up metres plus height veto.

    A fourth column of 1 means every altitude is blocked at that return.
    A horizontal radius test deliberately retains even steep out-of-range
    slant returns in the vicinity of the aircraft. No histogram decimation.
    """
    g=scan.vertical
    if g is None:
        raise ValueError("Full Livox geometry is unavailable.")
    near=g.radius<=g.max_m+g.uncertainty_m
    angle=(g.bearing[near]-.5)*_WIDTH
    radius=g.radius[near]
    return np.column_stack((radius*np.cos(angle),radius*np.sin(angle),
                            g.height[near],g.untrusted()[near]))


def layer(scan: Evidence, offset_m: float, other_offset_m: float | None = None) -> Evidence:
    """Rescreen one altitude or the entire interval between two offsets.

    Offsets are always relative to the original levelled sensor origin and
    positive upwards, even when called on an already shifted scan. A layer
    supplies only sampled bounds. The caller must enforce age, dynamics,
    geofence, persistent occupancy, moving contacts and near-field clearance.
    """
    g=scan.vertical
    if g is None:
        raise ValueError("Full Livox geometry is unavailable.")
    end = offset_m if other_offset_m is None else other_offset_m
    if not _finite(offset_m,end) or max(abs(offset_m),abs(end))>g.max_m:
        raise ValueError("Invalid Livox altitude interval.")
    return _bounds(g,scan.midpoint,scan.review,min(offset_m,end),max(offset_m,end))


def _bounds(g,midpoint,review,lower=None,upper=None):
    radius,height,bearing = g.radius,g.height,g.bearing
    max_m,cell_m,uncertainty_m,start_m = g.max_m,g.cell_m,g.uncertainty_m,g.start_m
    pad = g.half_height_m + uncertainty_m
    if lower is None:
        floor,ceiling = -pad,pad
        hr,ha,hz = radius,bearing,height
    else:
        floor,ceiling = lower-pad,upper+pad
        # Count touching returns on both boundaries. Radial occlusion is
        # handled below on the actual ray, including out-of-band endpoints.
        relevant = g.untrusted() | ((height>=floor-1e-8) & (height<=ceiling+1e-8))
        hr,ha,hz = radius[relevant],bearing[relevant],height[relevant]
    cap = _contacts(hr,ha,uncertainty_m)
    hits = tuple(float(d) if math.isfinite(d) else None for d in cap)
    nearest = float(cap.min()) if len(hr) else None
    use = _nearest_rows(hr,ha,max_m)
    echoes = _echoes(hr,ha,use)
    blocked = Evidence(_ZERO, nearest, 0, hits, echoes, midpoint, review, g)

    # A positive echo beyond the usable range may support a shorter ray,
    # but no station outside the tested slant limit may use it.
    good = (g.tags == 0) & (radius > start_m + uncertainty_m)
    if not good.any() or nearest == 0:
        return blocked
    reach = max_m - uncertainty_m
    extent = ceiling-floor
    if (reach<=max(abs(floor),abs(ceiling)) or (reach-start_m)/cell_m>1024
            or extent<=0 or extent/cell_m>MAX_POINTS):
        return blocked
    interior = math.ceil(extent/cell_m)
    layers = interior+2
    # Two additional witnesses bracket the upper and lower boundaries.
    dz = extent/interior
    r, a = radius[good], bearing[good]
    slope = height[good] / r
    native = g.native[good]
    slant_factor = np.hypot(1., slope)
    steps = math.ceil((reach - start_m) / cell_m)
    stations = np.linspace(start_m, reach, steps + 1)
    active = np.ones(_BINS, dtype=bool)
    supported = np.zeros(_BINS)
    for distance in stations[0 if start_m > 0 else 1:]:
        active &= cap > distance
        subdivisions = math.ceil(distance * _WIDTH / cell_m)
        columns = subdivisions * _BINS
        if not active.any() or subdivisions * layers > len(r):
            break
        # A first-return ray contributes only at the height where it
        # crosses this station. Height at the endpoint can be very different.
        z = slope * distance
        usable = ((r > distance + uncertainty_m)
                  & (distance * slant_factor <= reach)
                  & (z>=floor-dz) & (z<=ceiling+dz))
        if usable.sum() < subdivisions * layers:
            break
        azimuths = a[usable]
        col = (azimuths * subdivisions).astype(int) % columns
        heights = z[usable]
        row = np.clip(np.floor((heights - floor) / dz).astype(int) + 1, 1, interior)
        row[heights <= floor] = 0
        row[heights >= ceiling] = layers - 1
        active &= _spacing(heights,azimuths,col,row,subdivisions,layers,distance,cell_m)
        if not active.any():
            break
        # Roll or pitch can make a single native laser plane span several
        # levelled heights. Reject such a plane even when the cells are full.
        low, top = np.full(columns, np.inf), np.full(columns, -np.inf)
        np.minimum.at(low, col, native[usable])
        np.maximum.at(top, col, native[usable])
        active &= ((top - low) > 1e-6).reshape(_BINS, subdivisions).all(axis=1)
        if distance > start_m:
            supported[active] = distance
    veto = ()
    if len(use) >= 4 and supported.any():
        caps = _span_caps(hr, ha, hz, use, uncertainty_m)
        # Retain only the originally witnessed station strictly before the
        # bound. An unknown sector stays unknown, even between solid edges.
        clipped = (supported > 0) & (supported >= caps)
        if clipped.any():
            idx = np.searchsorted(stations, caps[clipped], side="left")-1
            supported[clipped] = np.where(idx > 0, stations[np.maximum(idx,0)], 0.)
            veto = tuple(np.flatnonzero(clipped).tolist())
    return Evidence(tuple(map(float, supported)), nearest,
                    int(np.count_nonzero(supported)), hits, echoes, midpoint, review, g, veto)
