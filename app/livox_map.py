"""Draft one horizontal exclusion from one surveyed, stationary ground scan.

The scanner must be level and report native forward, left, up coordinates.
Only measured hits are enclosed. Neither the sensor pose nor the hidden
extent of an obstacle can be inferred from this cloud.
"""
from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import struct

import numpy as np

if __package__:
    from . import livox_guard as guard, search_plan
    from .field_area import parse_area
    from .survey_map import _number, _positive
    from .transects import _inverse
else:
    import livox_guard as guard, search_plan
    from field_area import parse_area
    from survey_map import _number, _positive
    from transects import _inverse


@dataclass(frozen=True)
class Proposal:
    count: int
    center: tuple
    radius_m: float
    message: str
    _path: Path = field(repr=False)
    _source: bytes = field(repr=False)
    _output: bytes = field(repr=False)

    def save(self, new_plan_path):
        path = Path(new_plan_path).expanduser()
        if path.suffix.lower() != ".plan":
            raise ValueError("Save the fence template as a new .plan file.")
        if search_plan._read(self._path) != self._source:
            raise ValueError("The template changed. Review a new proposal.")
        with path.open("xb") as stream:
            stream.write(self._output)
        return path


def _template(data):
    doc, area, home, landing = search_plan._source(data, 0)
    allowed = {"fileType", "version", "groundStation", "geoFence", "mission", "rallyPoints"}
    fields = {"version", "firmwareType", "vehicleType", "plannedHomePosition",
              "items", "cruiseSpeed", "hoverSpeed", "globalPlanAltitudeMode"}
    if (landing or doc["mission"]["items"] != [] or set(doc) - allowed
            or set(doc["mission"]) - fields
            or doc.get("groundStation", "QGroundControl") != "QGroundControl"):
        raise ValueError("Choose a QGroundControl fence template with planned home and no mission items.")
    return doc, area, home[:2]


def propose(cloud, template_path, *, lat, lon, heading_deg, min_z_m, padding_m):
    """Include every non-null return at or above the local z threshold."""
    origin = (_number(lat, "Scanner latitude"), _number(lon, "Scanner longitude"))
    search_plan._coordinate(origin, "Scanner")
    to_latlon = _inverse(origin)
    heading = _number(heading_deg, "True heading")
    if not 0 <= heading < 360:
        raise ValueError("Enter a heading clockwise from true north in [0, 360) degrees.")
    gate = _number(min_z_m, "Minimum local height")
    pad = _positive(padding_m, "Uncertainty and hidden extent buffer")
    if pad >= 10_000:
        raise ValueError("The buffer exceeds local map limits.")
    path = Path(template_path).expanduser().absolute()
    data = search_plan._read(path)
    doc, area, home = _template(data)
    area._project(origin, "Scanner")

    guard.summary(cloud)
    points = np.asarray(cloud.points, dtype=np.float64)
    mask = np.any(points != 0, axis=1) & (points[:, 2] >= gate)
    count = int(mask.sum())
    if not count:
        raise ValueError("No nonzero returns reach the local height threshold.")
    tagged = int(np.count_nonzero(np.asarray(cloud.tags)[mask]))
    x, y, _ = points[mask].T
    angle = math.radians(heading)
    c, s = math.cos(angle), math.sin(angle)
    east, north = x*s - y*c, x*c + y*s

    # A bounding box gives a deterministic centre even for a single point.
    # Measure all ranges again about the actual saved E7 centre in the
    # same projection that the search generator uses to screen chords.
    midpoint = to_latlon(float(east.max()+east.min())/2, float(north.max()+north.min())/2)
    center = search_plan._coordinate(midpoint, "Exclusion centre")
    xy = area._project(center, "Exclusion centre")
    hits = (area._project(to_latlon(float(e), float(n)), "Return") for e,n in zip(east,north))
    extent = max(math.dist(hit, xy) for hit in hits) + pad
    # Round outwards. Allow a further E7 step per axis (< 16 mm
    # combined) and check the radius even at float32 precision.
    radius = math.ceil((extent + .05)*100) / 100
    wire_radius, = struct.unpack("<f", struct.pack("<f", radius))
    if min(wire_radius, radius) < extent + .016:
        raise ValueError("Exclusion lost its buffer after coordinate rounding.")
    doc["geoFence"]["circles"].append(dict(version=1, inclusion=False,
                                         circle=dict(center=center, radius=radius)))
    output = json.dumps(doc, allow_nan=False, indent=2).encode("utf-8")
    checked = parse_area(output)  # Requires disjoint holes strictly inside the outer boundary.
    raw_home = doc["mission"]["plannedHomePosition"][:2]
    if min(checked.clearance(home), checked.clearance(raw_home)) <= .05:
        raise ValueError("Planned home must stay clear of all exclusions and the fence edge.")
    message = (f"One exclusion encloses {count} returns at local z ≥ {gate:g} m, "
               f"including {tagged} tagged returns.\n"
               f"Centre {center[0]:.7f}°, {center[1]:.7f}° · Radius {radius:.2f} m "
               f"including {pad:g} m of padding.\n"
               "Review the surveyed pose, coverage and hidden extent on site. "
               "A single scan cannot establish clear airspace. This template has no flight route.")
    return Proposal(count, center, radius, message, path, data, output)
