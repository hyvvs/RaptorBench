"""Read-only validation of one runway mission for PX4 v1.17 fixed wings.

The supported QGroundControl plan has a level strip, departure and touchdown
in the same direction and one convex, exclusion-free surveyed area. Planned
home is the surveyed start position. The whole approach, go-around, climb
and return volume must have independent obstacle and terrain clearance.
Geometry alone cannot establish that, or prove wind, energy, braking,
terrain-sensor or actual PX4 tracking performance.

The caller verifies the uploaded fence, no onboard rally points, mission
validity, current sequence and vehicle identity. It rechecks position and
heading at launch and keeps the aircraft within the returned reserve_m.
See PX4 v1.17 MissionFeasibility/FeasibilityChecker.cpp, rtl.cpp and
mavlink_mission.cpp, and QGC v5 LandingComplexItem.cc.
"""
from __future__ import annotations

from dataclasses import dataclass
from hashlib import sha256
import json
import math
from pathlib import Path
import struct

from pymavlink.dialects.v20 import common as c

if __package__:
    from . import field_area
    from .survey_map import _angles, _number, _plane
else:
    import field_area
    from survey_map import _angles, _number, _plane


FIELDS = (
    ("heading_deg", "Runway bearing (° true, 0 to <360)"),
    ("length_m", "Usable runway ahead of start (m)"),
    ("width_m", "Clear runway width (m)"),
    ("ground_roll_m", "Worst takeoff roll (m)"),
    ("landing_roll_m", "Worst touchdown to stop (m)"),
    ("climb_deg", "Tested sustained climb gradient (°)"),
    ("glide_deg", "Max tested landing slope (°)"),
    ("heading_error_deg", "Allowed alignment error (°)"),
    ("start_error_m", "Start position tolerance (m)"),
    ("height_error_m", "AMSL tolerance (m)"),
    ("return_pct", "Start return at battery (%)"),
    ("launch_timeout_s", "Launch timeout (s)"),
    ("recovery_timeout_s", "Recovery timeout (s)"),
)

PARAMS = {
    "RWTO_TKOFF": int, "FW_W_EN": int, "RTL_TYPE": int,
    "FW_LND_USETER": int, "FW_LND_ABORT": int,
    "COM_DISARM_LAND": float, "FW_LND_ANG": float, "NAV_LOITER_RAD": float,
    "NAV_FW_ALT_RAD": float, "NAV_FW_ALTL_RAD": float, "RTL_RETURN_ALT": float,
    "GF_MAX_HOR_DIST": float, "GF_MAX_VER_DIST": float, "FW_LND_TD_OFF": float,
}

_COMMANDS = (c.MAV_CMD_NAV_TAKEOFF, c.MAV_CMD_NAV_LOITER_UNLIM, c.MAV_CMD_DO_LAND_START,
             c.MAV_CMD_NAV_LOITER_TO_ALT, c.MAV_CMD_NAV_LAND)
_RELATIVE = (c.MAV_FRAME_GLOBAL_RELATIVE_ALT, c.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT)


@dataclass(frozen=True)
class Site:
    heading_deg: float
    length_m: float
    width_m: float
    ground_roll_m: float
    landing_roll_m: float
    climb_deg: float
    glide_deg: float
    heading_error_deg: float
    start_error_m: float
    height_error_m: float
    return_pct: float
    launch_timeout_s: float
    recovery_timeout_s: float

    def __post_init__(self):
        for key, label in FIELDS:
            value = _number(getattr(self, key), label)
            if key != "heading_deg" and value <= 0:
                raise ValueError(f"{label} must be positive.")
        if not (0 <= self.heading_deg < 360 and self.heading_error_deg < 90
                and self.climb_deg < 90 and self.glide_deg <= 45 and self.return_pct < 100):
            raise ValueError("Check runway heading, angular limits and return charge.")
        if not (self.width_m < self.length_m <= 10000 and
                self.start_error_m + max(self.ground_roll_m, self.landing_roll_m) < self.length_m):
            raise ValueError("Measured rolls and position tolerance must fit the runway.")

    def check(self, limits):
        if self.return_pct <= limits.min_battery_pct:
            raise ValueError("Start return above the battery reserve.")
        margin = limits.margin_m + self.start_error_m
        if (max(self.ground_roll_m, self.landing_roll_m) + margin >= self.length_m or
                margin + self.ground_roll_m * math.tan(math.radians(self.heading_error_deg))
                >= self.width_m / 2):
            raise ValueError("Runway cannot contain the specified rolls, margins and heading error.")


@dataclass(frozen=True)
class Plan:
    signature: str
    start: tuple[float, float, float]       # lat, lon, AMSL metres
    takeoff: tuple[float, float, float]
    anchor: tuple[float, float, float]
    radius_m: float                         # unsigned anchor radius
    approach: tuple[float, float, float]    # loiter centre
    approach_radius_m: float
    land: tuple[float, float, float]
    reserve_m: float                        # total required survey-to-edge distance
    return_amsl: float | None               # minimum when RTL engages, from PX4
    report: str


@dataclass(frozen=True)
class _Item:
    command: int
    params: tuple  # Canonical p1..4, latitude and longitude E7, relative height.


def _coordinate(point, name):
    if not isinstance(point, (list, tuple)) or len(point) != 3:
        raise ValueError(f"Check {name} latitude, longitude and altitude.")
    _angles(point[:2], name)
    if point[0] == 0 and point[1] == 0:
        raise ValueError(f"Missing {name} position.")
    return (*map(float, point[:2]), _number(point[2], name))


def _float32(v):
    try:
        return struct.unpack("<f", struct.pack("<f", _number(v, "Mission value")))[0]
    except (OverflowError, struct.error) as exc:
        raise ValueError("Mission value outside float32 range.") from exc


def _landing(item):
    # QGroundControl v5 emits exactly the three items below for this subset.
    if (item.get("complexItemType") != "fwLandingPattern" or item.get("version") != 2 or
            item.get("altitudesAreRelative") is not True or item.get("useLoiterToAlt") is not True or
            type(item.get("loiterClockwise")) is not bool or
            any(item.get(key, False) is not False for key in
                ("useDoChangeSpeed", "stopTakingPhotos", "stopVideoPhotos", "stopTakingVideo"))):
        raise ValueError("Use a relative fixed-wing landing pattern with loiter and no extra actions.")
    radius = _number(item.get("loiterRadius"), "Landing orbit radius")
    if radius <= 0:
        raise ValueError("Set a positive landing orbit radius.")
    approach = _coordinate(item.get("landingApproachCoordinate"), "Approach")
    land = _coordinate(item.get("landCoordinate"), "Touchdown")
    values = ([0]*7, [1, radius if item["loiterClockwise"] else -radius, 0, 1, *approach],
              [0, 0, 0, 0, *land])
    return [dict(type="SimpleItem", command=cmd, frame=c.MAV_FRAME_MISSION if i == 0 else _RELATIVE[0],
                 autoContinue=True, params=v) for i, (cmd, v) in enumerate(zip(_COMMANDS[2:], values))]


def _simple(i, item):
    if (not isinstance(item, dict) or item.get("type") != "SimpleItem" or
            type(item.get("command")) is not int or item["command"] != _COMMANDS[i] or
            item.get("autoContinue") is not True or type(item.get("frame")) is not int or
            not isinstance(item.get("params"), list) or len(item["params"]) != 7):
        raise ValueError(f"Check mission item {i+1}, command order, frame and auto-continue.")
    p = item["params"]
    if i == 2:
        if item["frame"] != c.MAV_FRAME_MISSION or any(_number(x, "Land Start") != 0 for x in p):
            raise ValueError("Use a zero-parameter DO_LAND_START mission marker.")
        return _Item(_COMMANDS[i], (0,)*7)
    if item["frame"] not in _RELATIVE:
        raise ValueError("Use altitude relative to home throughout the mission.")
    lat, lon, height = _coordinate(p[4:], "Mission item")
    if (type(item.get("AltitudeMode", 1)) is not int or item.get("AltitudeMode", 1) != 1
            or "Altitude" in item and _number(item["Altitude"], "QGC altitude") != height):
        raise ValueError("QGC altitude fields disagree.")
    # PX4 readback clears unsupported takeoff pitch and LAND abort altitude.
    # Require zero up front so the file cannot imply either is enforced.
    a, b, d = (_float32(x) for x in p[:3])
    yaw = None if p[3] is None else _float32(p[3])
    if i == 3:
        if (a, d, yaw) != (1., 0., 1.) or b == 0:
            raise ValueError("Use a signed landing orbit, heading required and tangent exit.")
    elif (a != 0 or b != 0 or yaw not in (None, 0.) or (i != 1 and d != 0) or (i == 1 and d == 0)):
        raise ValueError("Use plain takeoff, explicit unlimited loiter radius and normal landing.")
    return _Item(_COMMANDS[i], (a, b, d, yaw, round(lat*1e7), round(lon*1e7), _float32(height)))


def _local(path, area):
    source = Path(path)
    if source.suffix.lower() != ".plan" or not source.is_file():
        raise ValueError("Choose a local QGroundControl .plan file.")
    with source.open("rb") as stream:
        raw = stream.read(1048577)
    if field_area.parse_area(raw) != area:
        raise ValueError("The mission plan and the reviewed study boundary differ.")
    doc = json.loads(raw.decode("utf-8-sig"))
    rally = doc.get("rallyPoints", {"version":1, "points":[]})
    if rally != {"version":1, "points":[]}:
        raise ValueError("Remove competing rally points from the reviewed mission.")
    m = doc.get("mission")
    if (not isinstance(m, dict) or type(m.get("version")) is not int or m["version"] != 2 or
            type(m.get("firmwareType")) is not int or m["firmwareType"] != c.MAV_AUTOPILOT_PX4 or
            type(m.get("vehicleType")) is not int or m["vehicleType"] != c.MAV_TYPE_FIXED_WING or
            not isinstance(m.get("items"), list)):
        raise ValueError("Choose a QGroundControl v2 mission for a PX4 fixed wing.")
    home = _coordinate(m.get("plannedHomePosition"), "Surveyed launch position")
    items = m["items"]
    if len(items) == 3 and isinstance(items[2],dict) and items[2].get("type") == "ComplexItem":
        items = items[:2] + _landing(items[2])
    if len(items) != len(_COMMANDS):
        raise ValueError("Require Takeoff, Loiter Unlimited, Land Start, Loiter to Altitude, Land.")
    return raw, home, tuple(_simple(i, item) for i, item in enumerate(items))


def _match(items, expected):
    if len(items) != len(expected):
        raise ValueError("Uploaded mission length differs from the selected plan.")
    compared = []
    for i, (m, local) in enumerate(zip(items, expected)):
        if (not isinstance(m, c.MAVLink_mission_item_int_message) or m.get_msgbuf()[:1] != b"\xfd"
                or m.mission_type != c.MAV_MISSION_TYPE_MISSION
                or m.seq != i or m.command != local.command or m.autocontinue != 1 or
                m.frame not in ((c.MAV_FRAME_MISSION,) if i == 2 else _RELATIVE)):
            raise ValueError(f"Incorrect PX4 item {i+1}, sequence, type, frame or auto-continue.")
        yaw = None if math.isnan(m.param4) else m.param4
        p = m.param1, m.param2, m.param3, yaw, m.x, m.y, m.z
        # QGC versions use E7 truncation or rounding. Admit one E7 step and
        # recompute all geometry on the actual coordinates, never the originals.
        tolerance = 0 if i == 2 else 1
        if (p[:4] != local.params[:4] or p[6] != local.params[6] or
                any(abs(p[j]-local.params[j]) > tolerance for j in (4,5))):
            raise ValueError(f"PX4 item {i+1} differs from the selected mission plan.")
        compared.append(_Item(m.command, p))
    return tuple(compared)


def _check_px4(params, area, home, limits, site, *, wheels=True, terrain_glide=False):
    for name, kind in PARAMS.items():
        v = params.get(name)
        if type(v) is not kind or not math.isfinite(v):
            raise ValueError(f"Missing, invalid or incorrectly typed PX4 parameter {name}.")
    for name, expected in (("RWTO_TKOFF", int(wheels)), ("FW_W_EN", int(wheels)), ("RTL_TYPE", 1),
                           ("FW_LND_USETER", 2 if not wheels and terrain_glide else 1), ("FW_LND_ABORT", 3)):
        if params[name] != expected:
            raise ValueError(f"The selected launch profile requires {name} = {expected}.")
    if not 0 < params["COM_DISARM_LAND"] < site.recovery_timeout_s:
        raise ValueError("Check automatic post-landing disarm and recovery timeout.")
    if not (1 <= params["FW_LND_ANG"] <= 45 and 0 <= params["FW_LND_TD_OFF"] <= 10
            and all(.05 <= params[k] <= 200 for k in ("NAV_FW_ALT_RAD","NAV_FW_ALTL_RAD"))):
        raise ValueError("Check PX4 landing angle, touchdown offset and altitude acceptance.")
    if not limits.radius_m <= abs(params["NAV_LOITER_RAD"]) <= 10000:
        raise ValueError("PX4 return orbit fails the tested turn radius or parameter range.")
    outer = area._include
    start = area._project(home[:2], "Launch position")
    far = max(math.dist(start,p) for p in outer.points) + (outer.radius or 0.)
    h, v = params["GF_MAX_HOR_DIST"], params["GF_MAX_VER_DIST"]
    if ((h != 0 and h <= far + site.start_error_m)
            or (v != 0 and v <= limits.high_amsl - home[2] + site.height_error_m)):
        raise ValueError("PX4 distance or height fence conflicts with the surveyed area.")


def _convex(area):
    if len(area.shapes) != 1:
        raise ValueError("Direct return requires one inclusion fence without exclusions.")
    vertices = area._include.points
    directions = set()
    for a,b in area._include.edges:
        for p in vertices:
            side = field_area._side(a, b, p)
            if side:
                directions.add(side > 0)
    if len(directions) > 1:
        raise ValueError("Direct return requires a convex boundary.")


def _geometry(raw, home, items, area, limits, site, params):
    site.check(limits)
    _convex(area)
    if params is not None:
        _check_px4(params, area, home, limits, site)
    # A local-only preview screens the file. Only review() includes actual
    # vehicle tolerances and provides a minimum return altitude.
    values = {} if params is None else params
    alt_tol = values.get("NAV_FW_ALT_RAD", 0.)
    land_tol = values.get("NAV_FW_ALTL_RAD", 0.)
    nudge = values.get("FW_LND_TD_OFF", 0.)
    radius = abs(items[1].params[2])
    signed = items[3].params[1]
    if min(radius, abs(signed)) < limits.radius_m:
        raise ValueError("Explicit anchor and landing radii must meet the tested turn radius.")
    vertical = limits.half_height_m + site.height_error_m
    horizontal = limits.margin_m + site.start_error_m
    outer_radius = max(limits.radius_m, abs(values.get("NAV_LOITER_RAD", 0.)))
    reserve = horizontal + limits.max_ground * limits.response_s + 2 * outer_radius
    ground = home[2]

    def position(i):
        p = items[i].params
        return _coordinate((p[4]/1e7, p[5]/1e7, ground+p[6]), "Runway item")
    takeoff, anchor, approach, land = map(position, (0,1,3,4))
    if not (land[2] == ground and ground + site.height_error_m < limits.low_amsl
            and limits.low_amsl + vertical + land_tol < approach[2] < limits.high_amsl - vertical - land_tol
            and approach[2] + land_tol < takeoff[2] - alt_tol
            and takeoff[2] == anchor[2]
            and limits.low_amsl + vertical + alt_tol < anchor[2] < limits.high_amsl - vertical - alt_tol
            and abs(anchor[2]-limits.survey_amsl) <= site.height_error_m):
        raise ValueError("Check level runway, approach and matching climb/anchor survey altitudes, including tolerances.")
    rtl = None
    if params is not None:
        rtl = ground + params["RTL_RETURN_ALT"]
        if not (approach[2] + land_tol < rtl - alt_tol and rtl + vertical + alt_tol < limits.high_amsl):
            raise ValueError("Return altitude must clear the approach and remain below the ceiling with tolerances.")

    # Convexity ensures that every chord joining points in an eroded region
    # stays there. Reserve one response interval and a complete turn diameter
    # at every survey point. Check full orbits, not just their centres.
    for position_, extra in ((home,site.width_m/2), (takeoff,0.), (anchor,radius),
                             (approach,abs(signed)+nudge), (land,site.width_m/2)):
        if area.clearance(position_[:2]) <= reserve + extra:
            raise ValueError("Runway or orbit too close to the fence for the return reserve.")
    project = _plane(home[:2])
    axis = math.radians(site.heading_deg)
    sine, cosine = math.sin(axis), math.cos(axis)

    def coordinates(point):
        east,north = project(point[:2], "Runway geometry")
        return east*sine + north*cosine, east*cosine - north*sine  # along, right

    # End of the runway lies between start and takeoff. The full strip
    # and continuation of its centreline are within the convex corridor.
    distance, side = coordinates(takeoff)
    anchor_distance, _ = coordinates(anchor)
    available = distance - site.ground_roll_m - site.start_error_m
    height = takeoff[2] - ground + site.height_error_m
    if (distance <= site.length_m or
            abs(side) + horizontal >= site.width_m/2 or
            abs(math.atan2(side,distance)) > math.radians(site.heading_error_deg) or
            height / available > min(math.tan(math.radians(site.climb_deg)), limits.max_climb/limits.max_ground)
            or anchor_distance - radius <= distance + limits.max_ground * limits.response_s):
        raise ValueError("Check runway-aligned departure, climb distance and downrange anchor.")
    if area.clearance(takeoff[:2]) <= reserve + site.width_m/2 + abs(side):
        raise ValueError("The departure corridor is too close to the boundary.")
    if site.launch_timeout_s <= (anchor_distance-radius)/limits.max_ground:
        raise ValueError("Launch timeout cannot cover even the shortest flight to the anchor.")

    # Positive MAVLink radius means clockwise. In runway axes the orbit
    # centre is therefore to the right of the inbound tangent.
    end, offset = coordinates(land)
    ahead, right = coordinates(approach)
    along, cross = end-ahead, offset-right
    length2 = along*along + cross*cross - signed*signed
    if length2 <= 0:
        raise ValueError("Touchdown cannot be within the approach orbit.")
    tangent = math.sqrt(length2)
    error = math.remainder(math.atan2(cross,along) + math.atan2(signed,tangent), math.tau)
    entrance = end - tangent*math.cos(error)
    side_at_entry = offset - tangent*math.sin(error)
    roll_side = offset + site.landing_roll_m*math.sin(error)
    if (abs(error) > math.radians(site.heading_error_deg) or entrance >= 0
            or end <= horizontal or end + site.landing_roll_m + horizontal >= site.length_m
            or max(abs(side_at_entry), abs(offset), abs(roll_side)) + horizontal + nudge >= site.width_m/2):
        raise ValueError("Landing tangent, touchdown or stopping distance is outside the surveyed strip.")
    run = tangent - 2*site.start_error_m - nudge
    rise = approach[2] - ground + land_tol + site.height_error_m
    slope = math.degrees(math.atan2(rise, run))
    if slope > min(site.glide_deg, values.get("FW_LND_ANG", site.glide_deg)):
        raise ValueError("Landing tangent exceeds the tested or PX4 landing slope.")
    digest = sha256(raw)
    digest.update(repr((items, limits, site, tuple((k,values[k]) for k in PARAMS if k in values))).encode())
    report = ("Runway mission readback matched." if params is not None else "Local runway geometry only.")
    report += (f" Anchor radius {radius:g} m. Final tangent {tangent:.1f} m. "
               f"Screened slope {slope:.2f}°. Survey edge reserve {reserve:.1f} m.")
    return Plan(digest.hexdigest(), home, takeoff, anchor, radius, approach, abs(signed),
                land, reserve, rtl, report)


def load(path, area, limits, site):
    """Check the local plan only. This never grants a flight permission."""
    raw, home, expected = _local(path, area)
    return _geometry(raw, home, expected, area, limits, site, None)


def review(path, items, area, limits, site, params):
    """Match addressed MAVLink 2 mission items and typed parameter readback."""
    if not isinstance(params, dict):
        raise ValueError("Read the onboard runway settings first.")
    raw, home, expected = _local(path, area)
    compared = _match(items, expected)
    return _geometry(raw, home, compared, area, limits, site, params)


def verify_start(plan, site, position, yaw):
    """Verify fresh ground coordinates (lat, lon, AMSL) and true yaw radians."""
    lat, lon, alt = _coordinate(position, "Current launch position")
    yaw = _number(yaw, "True yaw")
    east,north = _plane(plan.start[:2])((lat,lon), "Current launch position")
    heading = math.radians(site.heading_deg)
    error = math.remainder(yaw-heading, math.tau)
    if (math.hypot(east,north) > site.start_error_m or abs(alt-plan.start[2]) > site.height_error_m
            or abs(yaw) > math.pi + 1e-5 or abs(error) > math.radians(site.heading_error_deg)):
        raise ValueError("Aircraft position, elevation or heading differs from the surveyed launch point.")
