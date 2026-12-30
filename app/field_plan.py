"""Geometry and readback for a hand launch and a separate belly landing.

Inputs are a surveyed QGC launch position, a clear launch corridor and a
level recovery patch centred on NAV_LAND. The signed approach orbit defines
the recovery bearing. Landing and return heights use the surveyed patch
elevation, which can differ from launch. No launch, mode or motor commands.

Reuses PX4 v1.17 fixed-wing mission parsing and checks in runway_plan.
The caller independently verifies the throw detector and motor timing,
the active fence, no rally points, position and aircraft state. Geometry
does not establish surface suitability, wind, obstacle or propeller clearance.
"""
from __future__ import annotations

from dataclasses import dataclass
from hashlib import sha256
import math

if __package__:
    from . import runway_plan as base
    from .field_area import _gap
    from .survey_map import _number, _plane
else:
    import runway_plan as base
    from field_area import _gap
    from survey_map import _number, _plane


FIELDS = (
    ("heading_deg", "Throw bearing (° true, 0 to <360)"),
    ("heading_error_deg", "Allowed throw alignment error (°)"),
    ("launch_distance_m", "Distance before steady climb (m)"),
    ("launch_width_m", "Clear launch corridor width (m)"),
    ("climb_deg", "Tested sustained climb gradient (°)"),
    ("glide_deg", "Max tested landing slope (°)"),
    ("slide_m", "Worst slide after contact (m)"),
    ("scatter_m", "Touchdown scatter radius (m)"),
    ("approach_width_m", "Clear approach and patch width (m)"),
    ("patch_before_m", "Clear patch before touchdown (m)"),
    ("patch_after_m", "Clear patch after touchdown (m)"),
    ("landing_height_m", "Level patch elevation (m AMSL)"),
    ("start_error_m", "Launch position tolerance (m)"),
    ("height_error_m", "Elevation tolerance (m)"),
    ("return_pct", "Start return at battery (%)"),
    ("launch_timeout_s", "Launch timeout (s)"),
    ("recovery_timeout_s", "Recovery timeout (s)"),
    ("trigger_mps2", "Tested launch threshold (m/s²)"),
    ("trigger_s", "Tested trigger duration (s)"),
    ("motor_delay_s", "Tested motor delay (s)"),
    ("preflight_disarm_s", "Preflight auto-disarm time (s)"),
)

PARAMS = dict(base.PARAMS, FW_LND_TD_TIME=float, MIS_LND_ABRT_ALT=int)
# This is a readback, not a set of gains to apply to an aircraft.
GLIDE_RANGES = {
    "FW_T_HRATE_FF":(0.,1.), "FW_T_ALT_TC":(2.,math.inf), "FW_LND_THRTC_SC":(.2,1.),
    "FW_LND_FL_TIME":(.1,5.), "FW_LND_FLALT":(0.,math.inf), "FW_LND_FL_SINK":(0.,2.),
    "FW_T_SPDWEIGHT":(0.,2.),
}
GLIDE_PARAMS = dict.fromkeys(GLIDE_RANGES,float)


@dataclass(frozen=True)
class Site:
    heading_deg: float
    heading_error_deg: float
    launch_distance_m: float
    launch_width_m: float
    climb_deg: float
    glide_deg: float
    slide_m: float
    scatter_m: float
    approach_width_m: float
    patch_before_m: float
    patch_after_m: float
    landing_height_m: float
    start_error_m: float
    height_error_m: float
    return_pct: float
    launch_timeout_s: float
    recovery_timeout_s: float
    trigger_mps2: float
    trigger_s: float
    motor_delay_s: float
    preflight_disarm_s: float
    terrain_glide: bool = False  # reviewed level terrain along the whole final

    def __post_init__(self):
        if type(self.terrain_glide) is not bool:
            raise ValueError("Choose the reviewed terrain reference for the belly approach.")
        for key, label in FIELDS:
            value = _number(getattr(self,key), label)
            if key not in ("heading_deg","landing_height_m") and value <= 0:
                raise ValueError(f"{label} must be positive.")
        if not (0 <= self.heading_deg < 360 and self.heading_error_deg < 90
                and self.climb_deg < 90 and self.glide_deg <= 45 and self.return_pct < 100):
            raise ValueError("Check throw bearing, alignment, gradient and return threshold.")
        if self.trigger_s + self.motor_delay_s >= min(self.preflight_disarm_s,self.launch_timeout_s):
            raise ValueError("Measured throw and motor delays exceed the launch window.")

    def check(self, limits):
        if self.return_pct <= limits.min_battery_pct:
            raise ValueError("Plan the return above the battery reserve.")
        margin = limits.margin_m + self.start_error_m
        if margin + self.launch_distance_m * math.tan(math.radians(self.heading_error_deg)) >= self.launch_width_m/2:
            raise ValueError("Throw alignment and launch uncertainty exceed the clear corridor.")
        if self.landing_height_m + self.height_error_m >= limits.low_amsl:
            raise ValueError("Survey band must clear the recovery patch elevation.")
        self.check_patch(margin, 0.)

    def check_patch(self, margin, nudge):
        # The maximum live PX4 nudge applies even if no input is expected.
        spread = margin + self.scatter_m + nudge
        if (spread >= min(self.approach_width_m/2, self.patch_before_m)
                or spread + self.slide_m >= self.patch_after_m):
            raise ValueError("Recovery patch cannot contain scatter, slide and position allowances.")


@dataclass(frozen=True)
class Plan(base.Plan):
    approach_deg: float     # tangent heading, clockwise from true north
    approach_m: float       # distance from nominal orbit exit to contact
    abort_amsl: float | None
    margin_m: float


def _check_px4(params, area, start, limits, site):
    base._check_px4(params, area, start, limits, site, wheels=False, terrain_glide=site.terrain_glide)
    if site.terrain_glide:
        for name,(lo,hi) in GLIDE_RANGES.items():
            value = params.get(name)
            if type(value) is not float or not math.isfinite(value) or not lo<=value<=hi:
                raise ValueError(f"Check PX4 {name} for the terrain-relative glide.")
    if type(params.get("FW_LND_TD_TIME")) is not float or params["FW_LND_TD_TIME"] != -1.:
        raise ValueError("Belly landing requires FW_LND_TD_TIME = -1, with no wheel touchdown clamp.")
    if type(params.get("MIS_LND_ABRT_ALT")) is not int or not 0 < params["MIS_LND_ABRT_ALT"] < 2**31:
        raise ValueError("Check PX4 MIS_LND_ABRT_ALT above the recovery patch.")


def _along_right(project, coord, heading):
    east,north = project(coord[:2], "Field geometry")
    s,c = math.sin(heading), math.cos(heading)
    return east*s + north*c, east*c - north*s


def _geometry(raw, start, items, area, limits, site, params):
    if not isinstance(site, Site):
        raise ValueError("Supply the measured hand-launch and belly-landing profile.")
    site.check(limits)
    base._convex(area)
    if params is not None:
        _check_px4(params, area, start, limits, site)
    values = {} if params is None else params
    alt_tol = values.get("NAV_FW_ALT_RAD", 0.)
    land_tol = values.get("NAV_FW_ALTL_RAD", 0.)
    nudge = values.get("FW_LND_TD_OFF", 0.)
    horizontal = limits.margin_m + site.start_error_m
    site.check_patch(horizontal, nudge)
    vertical = limits.half_height_m + site.height_error_m
    radius = abs(items[1].params[2])
    signed = items[3].params[1]
    if min(radius, abs(signed)) < limits.radius_m:
        raise ValueError("The launch hold or approach orbit is below the tested turn radius.")
    outer = max(limits.radius_m, abs(values.get("NAV_LOITER_RAD", 0.)))
    lead = limits.max_ground * limits.response_s
    reserve = horizontal + lead + 2 * outer

    def point(index):
        p = items[index].params
        return base._coordinate((p[4]/1e7, p[5]/1e7, start[2]+p[6]), "Mission item")

    takeoff, anchor, approach, land = map(point, (0,1,3,4))
    if not (start[2] + site.height_error_m < limits.low_amsl
            and abs(land[2]-site.landing_height_m) <= site.height_error_m
            and land[2] + site.height_error_m < limits.low_amsl
            and limits.low_amsl + vertical + land_tol < approach[2] < limits.high_amsl - vertical - land_tol
            and approach[2] + land_tol < takeoff[2] - alt_tol
            and takeoff[2] == anchor[2]
            and limits.low_amsl + vertical + alt_tol < anchor[2] < limits.high_amsl - vertical - alt_tol
            and abs(anchor[2]-limits.survey_amsl) <= site.height_error_m):
        raise ValueError("Check launch, climb, survey, approach and recovery patch elevations.")
    rtl = abort = None
    if params is not None:
        # PX4 RTL_TYPE 1 with a mission landing uses the LAND item, not
        # home, as its destination altitude. Abort also references LAND.
        rtl = land[2] + params["RTL_RETURN_ALT"]
        abort = land[2] + params["MIS_LND_ABRT_ALT"]
        ceiling = limits.high_amsl - vertical - alt_tol
        if not (approach[2] + land_tol + alt_tol < rtl < ceiling
                and limits.low_amsl + vertical + alt_tol < abort < ceiling):
            raise ValueError("Check PX4 return and abort elevations above the recovery area.")

    throw = math.radians(site.heading_deg)
    origin = _plane(start[:2])
    distance, side = _along_right(origin,takeoff,throw)
    hold, hold_side = _along_right(origin,anchor,throw)
    run = distance - site.launch_distance_m - site.start_error_m
    rise = takeoff[2] - start[2] + site.height_error_m
    # PX4 v1.17 FixedWingModeManager uses the throw yaw at 10 m or
    # closer. Also check the spherical distance used by PX4, since the
    # local projection is ellipsoidal and can disagree near the threshold.
    lat,lon = map(math.radians,start[:2])
    target_lat,target_lon = map(math.radians,takeoff[:2])
    hav = (math.sin((target_lat-lat)/2)**2 +
           math.cos(lat)*math.cos(target_lat)*math.sin((target_lon-lon)/2)**2)
    firmware_distance = 2*6371000.*math.asin(math.sqrt(hav))
    if min(distance,firmware_distance) - site.launch_distance_m - site.start_error_m <= 10.:
        raise ValueError("Keep more than 10 m to Takeoff after the release segment and start tolerance.")
    if (abs(side)+horizontal >= site.launch_width_m/2
            or abs(math.atan2(side,distance)) > math.radians(site.heading_error_deg)
            or rise / run > min(math.tan(math.radians(site.climb_deg)), limits.max_climb/limits.max_ground)
            or hold - radius <= distance + lead):
        raise ValueError("Check throw alignment, room for climb and downrange survey hold.")
    spool = _number(values.get("COM_SPOOLUP_TIME", 0.), "PX4 spool time")
    launch_budget = spool + site.preflight_disarm_s + site.trigger_s + site.motor_delay_s
    transit = (math.hypot(hold,hold_side)-radius)/limits.max_ground
    if spool < 0 or site.launch_timeout_s <= launch_budget + transit:
        raise ValueError("Launch timeout must cover release, trigger, motor delay and transit to the hold.")

    # Use a tangent plane local to touchdown for both the surveyed footprint
    # and final position checks. The heading need not match launch.
    patch = _plane(land[:2])
    east,north = patch(approach[:2], "Approach")
    length2 = east*east + north*north - signed*signed
    if length2 <= 0:
        raise ValueError("Put the touchdown point outside the landing orbit.")
    tangent = math.sqrt(length2)
    incoming = (math.atan2(-east,-north) + math.atan2(signed,tangent)) % math.tau
    available = tangent - 2*site.start_error_m - site.scatter_m - nudge
    rise = approach[2] - min(site.landing_height_m, land[2]) + land_tol + site.height_error_m
    slope = math.degrees(math.atan2(rise,available))
    if (available <= site.patch_before_m or
            slope > min(site.glide_deg, values.get("FW_LND_ANG", site.glide_deg))):
        raise ValueError("Check the measured belly approach slope, contact scatter and tangent length.")

    # The convex region contains the swept strips if full endpoint discs
    # clear it. Include the orbit, patch corners and post-contact slide.
    half = site.approach_width_m/2
    footprint = math.hypot(half, max(site.patch_before_m,site.patch_after_m))
    for loc,extra in ((start,site.launch_width_m/2), (takeoff,site.launch_width_m/2+abs(side)),
                      (anchor,radius), (approach,abs(signed)+half+nudge), (land,footprint)):
        if area.clearance(loc[:2]) <= reserve + extra:
            raise ValueError("Field corridor, orbit or recovery patch conflicts with the return reserve.")
    # Keep the approach and slide clear of the launch crew. Check the
    # complete release segment, with the declared corridor widths.
    launch = patch(start[:2], "Launch")
    length = site.launch_distance_m + site.start_error_m
    release = (launch[0]+length*math.sin(throw), launch[1]+length*math.cos(throw))
    entry = -tangent*math.sin(incoming), -tangent*math.cos(incoming)
    finish = site.patch_after_m*math.sin(incoming), site.patch_after_m*math.cos(incoming)
    separation = half + site.launch_width_m/2 + horizontal
    if (_gap(launch, release, entry, finish) <= separation or
            _gap(launch, release, (east,north), (east,north)) <= separation + abs(signed) + nudge):
        raise ValueError("The recovery approach or slide overlaps the hand-launch area.")

    digest = sha256(raw)
    digest.update(repr((items, limits, site, tuple(sorted(values.items())))).encode())
    bearing = math.degrees(incoming) % 360.
    report = ("Field mission readback matched." if params is not None else "Local field geometry only.")
    report += (f" Throw {site.heading_deg:g}° true. Belly approach {round(bearing,1)%360:.1f}° true, "
               f"{tangent:.1f} m tangent, screened slope {slope:.2f}°. Edge reserve {reserve:.1f} m.")
    if site.terrain_glide:
        report += " Terrain-relative glide selected. Requires a level, surveyed final and downward ranging."
        if params is not None:
            tau = params["FW_T_ALT_TC"] * params["FW_LND_THRTC_SC"]
            report += (f" PX4 height rate feedforward {params['FW_T_HRATE_FF']:.2f}."
                       f" Configured low-height time constant {tau:.2f} s."
                       f" Flare time {params['FW_LND_FL_TIME']:.2f} s,"
                       f" minimum height {params['FW_LND_FLALT']:.2f} m,"
                       f" requested sink {params['FW_LND_FL_SINK']:.2f} m/s."
                       f" Speed weighting {params['FW_T_SPDWEIGHT']:.2f}. Actual response unverified.")
    return Plan(digest.hexdigest(), start, takeoff, anchor, radius, approach, abs(signed),
                land, reserve, rtl, report, bearing, tangent, abort, horizontal)


def load(path, area, limits, site):
    raw, start, expected = base._local(path, area)
    return _geometry(raw, start, expected, area, limits, site, None)


def review(path, items, area, limits, site, params):
    if not isinstance(params, dict):
        raise ValueError("Read back the PX4 field settings first.")
    raw, start, expected = base._local(path, area)
    return _geometry(raw, start, base._match(items, expected), area, limits, site, params)


def verify_start(plan, site, position, yaw):
    """Check launch position in degrees and metres AMSL, true yaw in radians."""
    if not isinstance(plan, Plan) or not isinstance(site, Site):
        raise ValueError("Require the reviewed hand-launch plan and profile.")
    base.verify_start(plan,site,position,yaw)


def verify_landing(plan, site, position):
    """Screen a stopped position. The caller separately confirms land and disarm."""
    if not isinstance(plan, Plan) or not isinstance(site, Site):
        raise ValueError("Require the reviewed belly-landing plan and profile.")
    current = base._coordinate(position, "Recovery position")
    along, cross = _along_right(_plane(plan.land[:2]),current,math.radians(plan.approach_deg))
    if (not -site.patch_before_m + plan.margin_m < along < site.patch_after_m - plan.margin_m
            or abs(cross)+plan.margin_m >= site.approach_width_m/2
            or abs(current[2]-site.landing_height_m) > site.height_error_m):
        raise ValueError("Reported stop lies outside the surveyed recovery patch.")
