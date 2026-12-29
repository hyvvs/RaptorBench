"""Generate a PX4 fixed-wing survey in QGroundControl Plan v1 format.

No serial port, onboard writes or detector inputs. Home, launch heading and
recovery are site-specific. PX4 controls the actual climb and Return path.
The geometric budget has no wind, loiter duration, climb or battery model.

Format and landing object:
https://docs.qgroundcontrol.com/master/en/qgc-dev-guide/file_formats/plan.html
https://api.qgroundcontrol.com/master/LandingComplexItem_8cc_source.html
https://api.qgroundcontrol.com/master/FixedWingLandingComplexItem_8cc_source.html
"""
from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import struct

if __package__:
    from .field_area import parse_area
    from .search_geometry import build, verify_turns
    from .survey_map import _angles, _number, _positive
    from .transects import _inverse
else:
    from field_area import parse_area
    from search_geometry import build, verify_turns
    from survey_map import _angles, _number, _positive
    from transects import _inverse

_MAX_BYTES = 1_048_576


def _read(path):
    if path.suffix.lower() != ".plan" or not path.is_file():
        raise ValueError("Choose a local QGroundControl .plan.")
    with path.open("rb") as f:
        data = f.read(_MAX_BYTES + 1)
    if len(data) > _MAX_BYTES:
        raise ValueError("Choose a plan of 1 MiB or less.")
    return data


def _value(value, name):
    """Reject numbers that overflow or collapse to zero at MAVLink float width."""
    value = _number(value, name)
    try:
        actual, = struct.unpack('<f', struct.pack('<f', value))
    except OverflowError:
        actual = math.inf
    if not math.isfinite(actual) or abs(actual - value) > 0.01 or (actual == 0 and value):
        raise ValueError(f"{name} cannot be represented precisely in this mission.")
    return value


def _coordinate(point, name):
    _angles(point, name)
    rounded = tuple(round(float(x), 7) for x in point)
    if rounded == (0., 0.):
        raise ValueError(f"{name} cannot use a placeholder location (0, 0).")
    return rounded


def _location(triple, label):
    if not isinstance(triple, list) or len(triple) != 3:
        raise ValueError(f"Set {label} latitude, longitude and altitude in the plan.")
    return (*_coordinate(triple[:2], label), _value(triple[2], f"{label} altitude"))


def _landing(items, radius):
    """Preserve exactly one QGC v2 fixed-wing landing pattern without extra commands."""
    if items == []:
        return ()
    if (not isinstance(items, list) or len(items) != 1 or not isinstance(items[0], dict)
            or items[0].get("type") != "ComplexItem"
            or items[0].get("complexItemType") != "fwLandingPattern"
            or items[0].get("version") != 2):
        raise ValueError("Use a fence and planned home with no route. The only optional item "
                         "is one reviewed QGroundControl fixed-wing landing pattern v2.")
    item = items[0]
    keys = {"type","complexItemType","version","valueSetIsDistance","landingApproachCoordinate",
            "loiterRadius","landCoordinate","loiterClockwise","altitudesAreRelative",
            "useLoiterToAlt","useDoChangeSpeed","finalApproachSpeed","stopTakingPhotos","stopVideoPhotos"}
    if (set(item) - keys or type(item.get("valueSetIsDistance")) is not bool
            or type(item.get("loiterClockwise")) is not bool
            or item.get("altitudesAreRelative") is not True or item.get("useLoiterToAlt") is not True
            or any(item.get(k,False) is not False for k in ("useDoChangeSpeed","stopTakingPhotos","stopVideoPhotos"))):
        raise ValueError("Use the standard relative-altitude loiter-to-alt landing pattern "
                         "without camera or speed commands.")
    if "finalApproachSpeed" in item:
        _value(item["finalApproachSpeed"], "Approach speed")
    loiter = _location(item.get("landingApproachCoordinate"), "Approach")
    land = _location(item.get("landCoordinate"), "Landing")
    r = _value(item.get("loiterRadius"), "Loiter radius")
    if not (0 <= land[2] < loiter[2] and r >= radius):
        raise ValueError("Check approach altitude, touchdown altitude and minimum turn radius.")
    return loiter, land, r if item["loiterClockwise"] else -r


def _source(data, radius):
    area = parse_area(data)  # Rejects duplicate keys, nonstandard constants and bad fences.
    doc = json.loads(data.decode("utf-8-sig"))
    mission = doc.get("mission")
    if (not isinstance(mission,dict) or mission.get("version") != 2
            or mission.get("firmwareType",12) != 12 or mission.get("vehicleType",1) != 1
            or type(mission.get("vehicleType",1)) is not int):
        raise ValueError("Choose a PX4 fixed-wing plan with mission version 2.")
    rally = doc.get("rallyPoints", {"version":2, "points":[]})
    if rally != {"version":2, "points":[]}:
        raise ValueError("Rally points and alternate recovery locations cannot be screened here.")
    home = _location(mission.get("plannedHomePosition"), "planned home")
    return doc, area, home, _landing(mission.get("items"), radius)


def _distance(area, a, b):
    return math.dist(area._project(a,"Start"), area._project(b,"End"))


def _check_path(area, path, margin):
    if any(abs(a[1]-b[1]) > 180 for a,b in zip(path,path[1:])):
        raise ValueError("Use a study area that does not cross the date line.")
    if any(a == b for a,b in zip(path,path[1:])):
        raise ValueError("Two successive points coincide after MAVLink coordinate rounding.")
    area.check_route(path, margin)


def _approach(area, last, landing, margin):
    loiter, land, signed = landing
    centre, touchdown = loiter[:2], land[:2]
    r = abs(signed)
    approach = _distance(area, last, centre)
    final = _distance(area, centre, touchdown)
    if min(approach, final) <= r:
        raise ValueError("The final waypoint and touchdown must lie outside the loiter circle.")
    # Screen every straight join from each endpoint to the entire disc with
    # a chain of capsules of increasing radius. Includes tangent joins without
    # claiming that the actual recovery follows the nominal landing geometry.
    _check_path(area, (last, centre, touchdown), margin)
    inverse = _inverse(next(s.points[0] for s in area.shapes if s.inclusion))
    cx,cy = area._project(centre,"Loiter")
    for end in (last,touchdown):
        x,y = area._project(end,"Approach")
        prev = end
        for i in range(1,33):
            t = i/32
            nxt = centre if i == 32 else inverse(x+(cx-x)*t, y+(cy-y)*t)
            area.check_route((prev,nxt),margin+t*r)
            prev = nxt
    return approach + final + 2 * math.pi * r


def _nav(i, point, altitude):
    # MAV_FRAME_GLOBAL_RELATIVE_ALT. QGC AltitudeFrameRelative equals 1.
    # No speed command. PX4 chooses trim, launch and normal waypoint acceptance.
    return dict(type="SimpleItem", autoContinue=True, doJumpId=i,
                command=22 if i == 1 else 16, frame=3, AltitudeMode=1, Altitude=altitude,
                AMSLAltAboveTerrain=None, params=[0,0,0,None,*point,altitude])


@dataclass(frozen=True)
class SearchPlan:
    area: object
    home: tuple
    takeoff: tuple
    route: object
    length_m: float
    landing: tuple
    altitude_m: float
    margin_m: float
    radius_m: float
    cruise_mps: float
    _path: Path = field(repr=False)
    _input: bytes = field(repr=False)
    _output: bytes = field(repr=False)

    @property
    def document(self):
        # A caller editing the preview cannot alter the verified export.
        return json.loads(self._output)

    def save(self, path):
        path = Path(path)
        if path.suffix.lower() != ".plan":
            raise ValueError("Save the survey as a new .plan file.")
        if _read(self._path) != self._input:
            raise ValueError("The template changed. Generate and review the survey again.")
        with path.open("xb") as file:
            file.write(self._output)
        return path


def make(path, *, bearing_deg, launch_m, altitude_m, spacing_m, margin_m, radius_m, cruise_mps, budget_m):
    """Build a search. All distances are metres. Bearing is clockwise from true north."""
    path = Path(path).expanduser().resolve()
    data = _read(path)
    bearing = _number(bearing_deg, "Launch bearing")
    if not 0 <= bearing < 360:
        raise ValueError("Use a launch bearing from 0 to less than 360 degrees.")
    for value, name in ((launch_m,"Launch distance"), (spacing_m,"Spacing"), (margin_m,"Margin"),
                        (radius_m,"Turn radius"), (budget_m,"Route budget"), (altitude_m,"Relative altitude")):
        _positive(value,name)
    _value(altitude_m, "Relative altitude")
    if _value(cruise_mps, "Planning cruise speed") <= 0:
        raise ValueError("Use a positive planning cruise speed in m/s.")
    if launch_m > 10000:
        raise ValueError("Launch point must be within 10 km of planned home.")
    source, area, position, landing = _source(data, radius_m)
    home = position[:2]
    angle = math.radians(bearing)
    takeoff = _coordinate(_inverse(home)(launch_m*math.sin(angle),launch_m*math.cos(angle)), "Takeoff")
    _check_path(area, (home,takeoff), margin_m)
    allowance = budget_m
    if landing:
        # The route builder reserves the direct home chord. By the triangle
        # inequality this extra allowance also covers the approach via home
        # and a single nominal orbit, regardless of the chosen terminal pass.
        centre, touchdown, signed = landing
        allowance -= (_distance(area,home,centre[:2]) + _distance(area,centre[:2],touchdown[:2])
                      + 2 * math.pi * abs(signed))
        if allowance <= 0:
            raise ValueError("The route budget cannot accommodate this landing pattern.")
    route = build(area,home,takeoff,spacing_m,margin_m,radius_m,max_points=60,budget_m=allowance)
    if not 2 <= len(route.points) <= 60:
        raise ValueError("Survey must produce between 2 and 60 waypoints.")
    points = tuple(_coordinate(p, "Waypoint") for p in route.points)
    if points != route.points:
        raise ValueError("Survey geometry must be verified at MAVLink coordinate precision.")
    path_points = (home,takeoff,*points)
    _check_path(area, (*path_points,home), margin_m)
    survey = math.fsum(_distance(area,a,b) for a,b in zip(path_points,path_points[1:]))
    recovery = _distance(area, points[-1], home)
    if landing:
        verify_turns(area, (*path_points,landing[0][:2]), margin_m, radius_m)
        recovery = max(recovery, _approach(area,points[-1],landing,margin_m))
    length = max(survey,_positive(route.length_m,"Survey length")) + recovery
    if length > budget_m:
        raise ValueError(f"Planned distance {length:,.1f} m exceeds the route budget. Use a smaller study area.")
    nav = [_nav(i,p,altitude_m) for i,p in enumerate((takeoff,*points),1)]
    nav.append(dict(type="SimpleItem", autoContinue=True, doJumpId=len(nav)+1,
                    command=20, frame=2, params=[0]*7))
    nav.extend(source["mission"]["items"])
    hover = _number(source["mission"].get("hoverSpeed",0), "Hover speed")
    mission = dict(version=2, firmwareType=12, vehicleType=1, cruiseSpeed=cruise_mps,
                   hoverSpeed=hover, globalPlanAltitudeMode=1, plannedHomePosition=list(position), items=nav)
    doc = dict(fileType="Plan",version=1,groundStation="QGroundControl",mission=mission,
               geoFence=source["geoFence"],rallyPoints={"version":2,"points":[]})
    output = (json.dumps(doc,ensure_ascii=False,allow_nan=False,indent=2)+"\n").encode()
    if len(output) > _MAX_BYTES:
        raise ValueError("The generated plan is too large for survey review.")
    return SearchPlan(area,home,takeoff,route,length,landing,altitude_m,margin_m,radius_m,cruise_mps,path,data,output)


def verify_mission(plan, generated):
    """Match survey_link.review's navigation points, launch position and recovery.

    The caller must separately verify controller settings and the onboard fence.
    The scanner session separately checks onboard waypoint acceptance settings.
    """
    def same(a,b):
        return (len(a)==len(b)==3 and abs(a[0]-b[0]) <= 1.00001e-7
                and abs(a[1]-b[1]) <= 1.00001e-7 and abs(a[2]-b[2]) <= .01)

    if plan.has_return is not True:
        raise ValueError("PX4 mission must include the planned Return.")
    if _distance(generated.area,plan.origin,generated.home) > min(generated.margin_m,10.):
        raise ValueError("The reported launch position differs from planned home.")
    expected = (generated.takeoff, *generated.route.points)
    if len(plan.legs) != len(expected) or not all(
            same(leg, (*point,generated.altitude_m)) for leg,point in zip(plan.legs,expected)):
        raise ValueError("PX4 navigation points or altitude differ from the generated survey.")
    if bool(plan.landing) != bool(generated.landing) or (generated.landing and not (
            len(plan.landing)==3 and same(plan.landing[0],generated.landing[0])
            and same(plan.landing[1],generated.landing[1]) and abs(plan.landing[2]-generated.landing[2])<=.01)):
        raise ValueError("PX4 recovery pattern differs from the generated survey.")
    path = (plan.origin,*(leg[:2] for leg in plan.legs))
    _check_path(generated.area,(*path,generated.home),generated.margin_m)
    verify_turns(generated.area,(*path,generated.home),generated.margin_m,generated.radius_m)
    if plan.landing:
        verify_turns(generated.area,(*path,plan.landing[0][:2]),generated.margin_m,generated.radius_m)
        _approach(generated.area,plan.legs[-1][:2],plan.landing,generated.margin_m)
    return True
