"""One serial MAVLink 2 connection for a supervised fixed-wing survey.

No arming, route writes, position/attitude setpoints or parameter changes.
The only flight requests are Mission, Return and bounded survey airspeed.
Use a dedicated link. This is experimental and has no independent failsafe.
"""
from dataclasses import dataclass, replace
from hashlib import sha256
from math import isfinite, nan, radians, hypot
import json
from pathlib import Path
import time

from pymavlink.dialects.v20 import common as c

if __package__:
    from .survey_map import check_map, _plane
else:
    from survey_map import check_map, _plane

GCS, COMPONENT = 246, 190
AUTO, MISSION, RTL = 4, 4, 5
PARAMS = ("FW_AIRSPD_MIN", "FW_AIRSPD_TRIM", "FW_AIRSPD_MAX")


@dataclass(frozen=True)
class Plan:
    signature: str
    legs: tuple
    speeds: tuple
    report: str
    origin: tuple
    has_return: bool = True
    landing: tuple = ()
    origin_tolerance: float = 0
    acceptance_radii: tuple = ()

    def summary(self):
        rows = [f"Plan {self.signature[:12]}  ·  metres above home",
                f"Measured position at check   {self.origin[0]:.6f}    {self.origin[1]:.6f}"]
        for i, (lat, lon, alt) in enumerate(self.legs):
            label = 'Takeoff' if i == 0 else 'Waypoint'
            rows.append(f"{i:>2}  {label:<8}    {lat:11.6f}    {lon:11.6f}    {alt:6.1f} m")
        seq = len(self.legs)
        if self.has_return:
            rows.append(f"{seq:>2}  Return by PX4 settings · actual return path not screened")
            seq += 1
        if self.landing:
            loiter, land, radius = self.landing
            orbit = (f"{abs(radius):g} m " + ("clockwise" if radius > 0 else "counterclockwise")
                     if radius else "PX4 default radius")
            rows.extend([f"{seq:>2}  Landing start · pattern on board",
                         f"{seq+1:>2}  Loiter      {loiter[0]:11.6f}    {loiter[1]:11.6f}    {loiter[2]:6.1f} m · {orbit}",
                         f"{seq+2:>2}  Land        {land[0]:11.6f}    {land[1]:11.6f}    {land[2]:6.1f} m",
                         "Only chords via the loiter centre screened. Orbit and actual approach unchecked."])
        low, trim, high = self.speeds
        rows.extend([f"PX4 airspeed limits {low:.2f} to {high:.2f} m/s · trim {trim:.2f} m/s",
                     self.report])
        return '\n'.join(rows)


def review(items, speeds, origin, map_path, *, area_guard=None):
    if not 4 <= len(items) <= 64:
        raise ValueError("Expected takeoff, two or more waypoints, then Return or a landing pattern. Maximum 64 items.")
    if not (len(speeds) == 3 and all(isfinite(v) for v in speeds)
            and 0 < speeds[0] < speeds[1] < speeds[2]):
        raise ValueError("PX4 minimum, trim and maximum airspeeds must be positive and ordered.")
    # Keep non-survey sequence numbers outside the range of Plan.legs.
    commands = [it.command for it in items]
    landing_suffix = [c.MAV_CMD_DO_LAND_START, c.MAV_CMD_NAV_LOITER_TO_ALT, c.MAV_CMD_NAV_LAND]
    has_landing = commands[-3:] == landing_suffix
    stop = len(items) - (3 if has_landing else 0)
    has_return = commands[stop-1] == c.MAV_CMD_NAV_RETURN_TO_LAUNCH
    survey_end = stop - int(has_return)
    if (not (has_return or has_landing) or survey_end < 3 or
            commands[:survey_end] != [c.MAV_CMD_NAV_TAKEOFF] + [c.MAV_CMD_NAV_WAYPOINT] * (survey_end - 1)):
        raise ValueError("Use Takeoff, at least two waypoints, then Return or a complete landing pattern. "
                         "Return can also precede the landing pattern.")
    digest = sha256()
    legs, approach = [], []
    for i, it in enumerate(items):
        if it.seq != i or it.mission_type != c.MAV_MISSION_TYPE_MISSION or it.autocontinue != 1:
            raise ValueError(f"Check sequence, mission type and auto-continue for item {i}.")
        digest.update(repr((it.seq, it.command, it.frame, it.x, it.y, it.z,
                            it.param1, it.param2, it.param3, it.param4)).encode())
        if it.command in (c.MAV_CMD_NAV_RETURN_TO_LAUNCH, c.MAV_CMD_DO_LAND_START):
            # Neither the Return command nor the marker specifies a flown waypoint.
            continue
        landing = it.command == c.MAV_CMD_NAV_LAND
        pattern = it.command in (c.MAV_CMD_NAV_LOITER_TO_ALT, c.MAV_CMD_NAV_LAND)
        if (it.frame not in (c.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, c.MAV_FRAME_GLOBAL_RELATIVE_ALT)
                or not isfinite(it.z) or it.z < 0 or (it.z == 0 and not landing) or (it.x, it.y) == (0, 0)
                or not all(isfinite(v) for v in (it.param1, it.param2))
                or (not isfinite(it.param3) and not (pattern and it.param3 != it.param3))
                or (not isfinite(it.param4) and it.param4 == it.param4)):
            raise ValueError(f"Check global coordinates, altitude above home and parameters of item {i}.")
        if it.command == c.MAV_CMD_NAV_WAYPOINT and (it.param1 != 0 or it.param3 != 0 or it.param2 < 0):
            raise ValueError("Use simple waypoints without hold or pass-through offsets.")
        if pattern and isfinite(it.param3) and it.param3 != 0:
            raise ValueError(f"Unexpected reserved parameter on landing item {i}.")
        if it.command == c.MAV_CMD_NAV_LOITER_TO_ALT and (
                it.param1 not in (0, 1) or (isfinite(it.param4) and it.param4 not in (0, 1))):
            raise ValueError("Check the loiter heading and exit options.")
        if landing and (it.param1 < 0 or it.param2 != 0 or it.z >= approach[0][2]):
            raise ValueError("Use a standard landing below the loiter altitude with a nonnegative abort altitude.")
        points = approach if pattern else legs
        points.append((it.x/1e7, it.y/1e7, it.z))
    path = Path(map_path)
    def map_bytes():
        if not path.is_file() or path.stat().st_size > 1_048_576:
            raise ValueError("Choose an exclusion map file of 1 MiB or less.")
        with path.open("rb") as stream:
            data = stream.read(1_048_577)
        if len(data) > 1_048_576:
            raise ValueError("Choose an exclusion map file of 1 MiB or less.")
        return data

    data = map_bytes()
    points = [origin] + [leg[:2] for leg in legs + approach]
    if area_guard is not None:
        report = area_guard.check_route(data,points)
        margin = area_guard.margin
        digest.update(repr(margin).encode())
    else:
        report = check_map(points, path)
        margin = json.loads(data.decode("utf-8-sig"))["margin_m"]
    if map_bytes() != data:
        raise ValueError("The exclusion map changed during review.")
    digest.update(data)
    digest.update(repr(speeds).encode())
    landing_info = (approach[0], approach[1], items[-2].param2) if has_landing else ()
    return Plan(digest.hexdigest(), tuple(legs), tuple(speeds), report, origin, has_return, landing_info,
                min(10., margin), tuple(x.param2 for x in items if x.command == c.MAV_CMD_NAV_WAYPOINT))


def mode(h):
    return h.custom_mode >> 16 & 255, h.custom_mode >> 24 & 255


class Link:
    """Single worker owns both serial directions. No automatic flight-command retries."""

    def __init__(self, port, system, cancel, note=lambda text: None):
        if type(system) != int or not 1 <= system < GCS:
            raise ValueError("Check PX4 system ID (1–245).")
        self.port, self.system, self.cancel, self.note = port, system, cancel, note
        self.codec = c.MAVLink(None, srcSystem=GCS, srcComponent=COMPONENT)
        self.codec.robust_parsing = True
        self.seen = {}
        self.counter = 0
        self.review_timer = None
        self.plan = None
        self.monitor = None
        self.mission_type = c.MAV_MISSION_TYPE_MISSION
        self.area_guard = None
        self.inhibit_check = None
        self.launched = False
        self.pacing = False
        self.speed_band = None
        self.locked = False
        self.attempted = False
        self.fence_breached = False
        self._generation = 0
        self._launch_generation = None
        self.mission_status_check = None
        self.diversion_veto = None

    def _send(self, packet):
        if self.cancel.is_set() or self.locked:
            raise RuntimeError("Link stopped.")
        buf = packet.pack(self.codec)
        self.codec.seq = (self.codec.seq+1) % 256
        # Final veto at transmission, also covering operations delayed by disk or serial I/O.
        if packet.get_type() == "COMMAND_LONG":
            mission = (packet.command == c.MAV_CMD_DO_SET_STANDARD_MODE
                       and packet.param1 == c.MAV_STANDARD_MODE_MISSION)
            speed = packet.command == c.MAV_CMD_DO_CHANGE_SPEED
            if mission or speed:
                if self.inhibit_check is not None:
                    self.inhibit_check()
                if self.area_guard is not None:
                    self.area_guard.require(self)
                if mission:
                    if self._launch_generation != self._generation:
                        raise ValueError("Mode, arming or sensor health changed during launch review.")
                    self._state("start")
                elif not self.pacing or self.conditions() != self.leg:
                    raise ValueError("Airspeed permission interrupted.")
        if packet.get_type()=="MISSION_SET_CURRENT":
            if self.diversion_veto is None:
                raise ValueError("Survey item selection is not authorized.")
            self.diversion_veto(packet)
        if self.port.write(buf) != len(buf):
            self.locked = True
            raise IOError("Incomplete serial transmission. Use independent pilot control.")

    def _sensor_problem(self, sys):
        needed = (c.MAV_SYS_STATUS_SENSOR_GPS | c.MAV_SYS_STATUS_SENSOR_DIFFERENTIAL_PRESSURE
                  | c.MAV_SYS_STATUS_SENSOR_RC_RECEIVER)
        ok = (sys.onboard_control_sensors_present & sys.onboard_control_sensors_enabled
              & sys.onboard_control_sensors_health)
        if ok & needed != needed:
            return "GPS, airspeed and independent RC must report present, active and healthy."
        if self.area_guard is not None:
            return self.area_guard.fence_problem(sys)
        if sys.onboard_control_sensors_enabled & c.MAV_SYS_STATUS_GEOFENCE and not ok & c.MAV_SYS_STATUS_GEOFENCE:
            return "PX4 geofence must report present, active and healthy."
        return None

    def _interrupt(self):
        # A subsequent healthy packet in this same read cannot restore approval.
        self._generation += 1
        self.pacing = False
        if self.area_guard is not None:
            self.area_guard.invalidate()

    def pump(self):
        if self.cancel.is_set() or self.locked:
            raise InterruptedError("Link stopped.")
        timer = self.review_timer
        if timer is not None:
            before = timer.now()
        waiting = self.port.in_waiting
        data = self.port.read(max(1, min(4096, waiting)))
        if timer is not None:
            received = timer.now()
        if self.monitor is not None and data:
            self.monitor.ingest(data,time.monotonic())
        messages = self.codec.parse_buffer(data) or ()
        if timer is not None:
            timer.read(before, received, waiting, len(data), len(messages))
        for m in messages:
            kind = m.get_type()
            if kind == 'BAD_DATA' or m.get_srcComponent() != 1:
                continue
            if kind == "HEARTBEAT":
                if m.get_srcSystem() != self.system or m.autopilot != c.MAV_AUTOPILOT_PX4 or m.type != c.MAV_TYPE_FIXED_WING:
                    self.locked = True
                    raise ValueError("Unexpected autopilot. Use one PX4 fixed wing on a dedicated port.")
                previous = self.seen.get("HEARTBEAT")
                if previous is not None:
                    h = previous[2]
                    if (mode(h) != mode(m) or h.system_status != m.system_status or
                            (h.base_mode ^ m.base_mode) & c.MAV_MODE_FLAG_SAFETY_ARMED):
                        self._interrupt()
                if self.launched and (mode(m) != (AUTO, MISSION) or
                                      not m.base_mode & c.MAV_MODE_FLAG_SAFETY_ARMED):
                    self.launched = self.pacing = False
                    self.note("Mission mode ended. Automatic airspeed requests stopped.")
            if m.get_srcSystem() != self.system:
                continue
            if kind == "MISSION_CURRENT" and self.mission_status_check and not self.mission_status_check(m):
                self._interrupt()
            if kind == "SYS_STATUS" and self._sensor_problem(m):
                self._interrupt()
            if kind == "FENCE_STATUS" and m.breach_status:
                self.fence_breached = True
                self._interrupt()
            if kind in ("MISSION_ITEM_INT", "MISSION_COUNT", "COMMAND_ACK"):
                if m.target_system != GCS or m.target_component != COMPONENT:
                    continue
                if kind != "COMMAND_ACK" and m.mission_type != self.mission_type:
                    continue
            self.counter += 1
            received = time.monotonic()
            self.seen[kind] = (received, self.counter, m)
            if self.area_guard is not None and kind in ("HEARTBEAT","SYS_STATUS","GLOBAL_POSITION_INT","FENCE_STATUS"):
                self.area_guard.observe(self,m,received)

    def fresh(self, kind, age=2.5):
        row = self.seen.get(kind)
        if not row:
            raise ValueError(f"Missing or stale {kind}. Check the dedicated MAVLink stream.")
        # A reading at exactly 350 ms can round above .35 in float seconds.
        # Use the same integer timebase as the final transmission deadline.
        elapsed = round(time.monotonic()*1e9) - round(row[0]*1e9)
        limit = round(age*1e9)
        if elapsed < 0:
            raise ValueError(f"{kind} receipt clock reversal.")
        if elapsed > limit:
            # Ground fault identification uses this exact error. Attach
            # numerical detail without changing the protocol text.
            error = ValueError(f"Missing or stale {kind}. Check the dedicated MAVLink stream.")
            if hasattr(error, 'add_note'):
                error.add_note(f"Age {elapsed} ns, limit {limit} ns.")
            raise error
        return row[2]

    def _wait(self, kind, after, end, predicate=lambda m: True):
        while time.monotonic() < end:
            row = self.seen.get(kind)
            if row and row[1] > after and predicate(row[2]):
                return row[2]
            self.pump()
        raise TimeoutError(f"No matching {kind}. Check PX4 directly. No automatic retry.")

    def _ask(self, request, kind, end, predicate=lambda m: True):
        old = self.counter
        self._send(request)
        return self._wait(kind, old, min(end, time.monotonic()+2), predicate)

    def _state(self, phase):
        h = self.fresh("HEARTBEAT")
        flying = phase == "air"
        armed = phase != "review"
        if bool(h.base_mode & c.MAV_MODE_FLAG_SAFETY_ARMED) != armed:
            raise ValueError("Pilot arming required." if armed else "Review while disarmed.")
        if h.system_status != (c.MAV_STATE_ACTIVE if armed else c.MAV_STATE_STANDBY):
            raise ValueError("Check the PX4 system state.")
        state = self.fresh("EXTENDED_SYS_STATE").landed_state
        if state != (c.MAV_LANDED_STATE_IN_AIR if flying else c.MAV_LANDED_STATE_ON_GROUND):
            raise ValueError("PX4 must confirm " + ("in flight." if flying else "on the ground."))
        if flying and mode(h) != (AUTO, MISSION):
            raise ValueError("PX4 is outside Mission mode.")
        if not flying and mode(h)[0] not in (1, 2, 3, 7):
            raise ValueError("Expected a pilot-controlled ground mode before Mission.")
        current = self.fresh("MISSION_CURRENT")
        if not flying and current.seq != 0:
            raise ValueError("PX4 must report Takeoff as the current item (0).")
        if self.fence_breached:
            raise ValueError("PX4 reported a fence breach. Take pilot control and verify before reconnecting.")
        problem = self._sensor_problem(self.fresh("SYS_STATUS"))
        if problem:
            raise ValueError(problem)
        pos = self.fresh("GLOBAL_POSITION_INT", 1.5)
        if (pos.lat, pos.lon) == (0, 0):
            raise ValueError("No usable position.")
        return current.seq, (pos.lat/1e7, pos.lon/1e7)

    def _download(self, path, phase, *, reviewed_origin=None):
        self._state(phase)
        end = time.monotonic() + (5 if phase == "start" else 15)
        speeds = []
        for name in PARAMS:
            item = self._ask(c.MAVLink_param_request_read_message(self.system, 1, name.encode(), -1),
                              "PARAM_VALUE", end, lambda m: m.param_id == name)
            if item.param_type != c.MAV_PARAM_TYPE_REAL32:
                raise ValueError("Unexpected PX4 airspeed parameter type.")
            speeds.append(item.param_value)
        count = self._ask(c.MAVLink_mission_request_list_message(self.system, 1),
                          "MISSION_COUNT", end).count
        if not 4 <= count <= 64:
            raise ValueError("Survey needs 4–64 items including Takeoff and recovery.")
        items = []
        for i in range(count):
            items.append(self._ask(c.MAVLink_mission_request_int_message(self.system, 1, i),
                                   "MISSION_ITEM_INT", end, lambda m: m.seq == i))
        self._send(c.MAVLink_mission_ack_message(self.system, 1, c.MAV_MISSION_ACCEPTED))
        _, origin = self._state(phase)
        if reviewed_origin is not None:
            if phase != "air" or not self.plan or self.plan.origin != reviewed_origin:
                raise ValueError("Airborne comparison requires the disarmed review origin.")
            # Current aircraft position is checked separately by the area guard.
            # Do not interpret that position as the original takeoff location.
            origin = reviewed_origin
        plan = review(items, tuple(speeds), origin, path, area_guard=self.area_guard)
        if self.area_guard is None:
            return plan
        proof = self.area_guard.verify(self)
        self._state(phase)
        self.area_guard.require(self)
        signature = sha256((plan.signature+":"+proof).encode()).hexdigest()
        return replace(plan, signature=signature, report=f"{plan.report} {proof}")

    def inspect(self, path):
        if self.attempted:
            raise ValueError("Start a new session to review a different mission.")
        self.plan = None
        self.plan = self._download(path, "review")
        return self.plan

    def _command(self, command, *args, expected=None):
        count = self.counter
        values = list(args) + [nan] * (7-len(args))
        req = c.MAVLink_command_long_message(self.system, 1, command, 0, *values)
        ack = self._ask(req, "COMMAND_ACK", time.monotonic()+2,
                        lambda m: m.command == command and m.result != c.MAV_RESULT_IN_PROGRESS)
        if ack.result != c.MAV_RESULT_ACCEPTED:
            raise ValueError(f"PX4 rejected command {command}, result {ack.result}.")
        if expected is not None:
            self._wait("HEARTBEAT", count, time.monotonic()+3,
                       lambda h: mode(h) == (AUTO, expected)
                       and h.base_mode & c.MAV_MODE_FLAG_SAFETY_ARMED)
            if mode(self.fresh("HEARTBEAT")) != (AUTO, expected):
                raise ValueError("Mode changed again. Check PX4.")

    def start(self, path, approved_signature, ready):
        if self.attempted or not self.plan or self.plan.signature != approved_signature:
            raise ValueError("Review and confirm this exact mission first.")
        self._state("start")
        self.attempted = True
        self._launch_generation = self._generation
        current = self._download(path, "start")
        if current.signature != approved_signature:
            raise ValueError("Mission, map or airspeed settings changed after review. Launch blocked.")
        offset = _plane(self.plan.origin)(current.origin,"Launch position")
        if hypot(*offset) > self.plan.origin_tolerance:
            raise ValueError("Launch position changed since review. Inspect again in a new session.")
        self._state("start")
        if not ready():
            raise ValueError("Live camera stopped or delayed. Launch blocked.")
        self._command(c.MAV_CMD_DO_SET_STANDARD_MODE, c.MAV_STANDARD_MODE_MISSION, expected=MISSION)
        self.launched = True
        self.note("PX4 confirmed Mission mode. Check actual launch independently.")

    def return_home(self):
        self.pacing = False
        h = self.fresh("HEARTBEAT")
        if (not self.launched or not h.base_mode & c.MAV_MODE_FLAG_SAFETY_ARMED or mode(h) != (AUTO, MISSION)
                or self.fresh("EXTENDED_SYS_STATE").landed_state != c.MAV_LANDED_STATE_IN_AIR):
            raise ValueError("Return panel requires airborne, armed Mission mode. Use pilot controls.")
        self._command(c.MAV_CMD_DO_SET_STANDARD_MODE, c.MAV_STANDARD_MODE_SAFE_RECOVERY, expected=RTL)
        self.launched = False
        self.note("PX4 confirmed Return mode. Monitor recovery independently.")

    def conditions(self):
        if not self.launched or self.plan is None:
            raise ValueError("No confirmed survey in this session.")
        seq, _ = self._state("air")
        if not 2 <= seq < len(self.plan.legs):
            raise ValueError("Airspeed control requires the leg between two waypoints.")
        if abs(self.plan.legs[seq-1][2]-self.plan.legs[seq][2]) > .1:
            raise ValueError("Survey leg must be level.")
        hud = self.fresh("VFR_HUD", 1)
        pose = self.fresh("ATTITUDE", .6)
        low, trim, high = self.plan.speeds
        if not (low < hud.airspeed < high and abs(hud.climb) <= 1
                and abs(pose.roll) < radians(10) and abs(pose.pitch) < radians(12)):
            raise ValueError("Check indicated speed, bank and climb. Only straight level surveys supported.")
        return seq

    def enable(self, floor, ceiling):
        seq = self.conditions()
        low, trim, _ = self.plan.speeds
        if not low < floor < ceiling <= trim:
            raise ValueError("Need a tested airspeed band above PX4 minimum and at or below trim.")
        self.speed_band = (floor, ceiling)
        self.leg = seq
        self.pacing = True

    def airspeed(self, value):
        if not self.pacing or not self.speed_band[0] <= value <= self.speed_band[1]:
            raise ValueError("Outside the approved airspeed band.")
        try:
            if self.conditions() != self.leg:
                raise ValueError("Survey leg ended.")
            self._command(c.MAV_CMD_DO_CHANGE_SPEED, 0, value, -1, 0)
            self.note(f"PX4 accepted airspeed request {value:.2f} m/s. Check actual speed.")
        except Exception:
            self.pacing = False
            raise
