"""Read-only, dedicated PX4 MAVLink 2 telemetry and fence verification.

This module never selects a mode, writes parameters or sets a flight target.
Use a dedicated serial port with a short timeout (5 ms). A single worker owns
the link. The pilot controls launch and entry into the registered mode. This
monitor cannot replace independent controls or detect a mode change that PX4
never reports. Verify PX4's VFR_HUD airspeed convention against the actual
firmware and airspeed sensor. The measured value is used as an EAS proxy.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import struct
import time

from pymavlink.dialects.v20 import common as c

if __package__:
    from . import area_guard, survey_link
else:
    import area_guard, survey_link


@dataclass(frozen=True)
class Pose:
    stamp: float   # host monotonic, oldest position or attitude receipt
    east: float    # local tangent plane relative to inclusion origin, m
    north: float
    alt: float     # AMSL metres
    east_mps: float
    north_mps: float
    climb: float   # up positive
    eas: float     # VFR_HUD airspeed in m/s
    roll: float    # radians
    pitch: float
    yaw: float


class _Readback(survey_link.Link):
    """Allow only the four packet classes needed for the readback."""

    def _send(self, packet):
        kind = packet.get_type()
        if kind == "PARAM_REQUEST_READ":
            allowed = packet.param_id in (*survey_link.PARAMS, "GF_ACTION")
        else:
            allowed = (kind in ("MISSION_REQUEST_LIST", "MISSION_REQUEST_INT", "MISSION_ACK")
                       and packet.mission_type == c.MAV_MISSION_TYPE_FENCE
                       and (kind != "MISSION_ACK" or packet.type == c.MAV_MISSION_ACCEPTED))
        if (not allowed or packet.target_system != self.system or packet.target_component != 1):
            raise ValueError("The telemetry link permits fence and parameter readback only.")
        super()._send(packet)


_TIMES = {"HEARTBEAT": 1.6, "SYS_STATUS": 2.5, "EXTENDED_SYS_STATE": 2.5, "BATTERY_STATUS": 3.,
          "GLOBAL_POSITION_INT": .35, "ATTITUDE": .35, "VFR_HUD": .65}
_INITIAL = ((3, 0), (survey_link.AUTO, survey_link.MISSION))
_MODE_GRACE = 1.5


class _PoseSkew(ValueError):
    """Both packets are fresh individually but cannot be used together."""


class _ReviewTiming:
    """One bounded trace per outer review. Format reports only after dispatch."""
    def __init__(self, budget):
        self.start = self.last = round(time.monotonic()*1e9)
        self.budget = round(budget*1e9)
        self.read_ns = self.decode_ns = self.review_ns = self.peak = 0
        self.drains = self.reviews = self.superseded = self.packets = 0
        self.arrivals = []
        self.reads = 0

    def now(self):
        stamp = round(time.monotonic()*1e9)
        if stamp < self.last:
            raise ValueError("PX4 review clock reversed.")
        self.last = stamp
        return stamp

    def in_time(self):
        # The 5 ms SIH ticks can differ by exactly the inclusive 20 ms
        # budget, but a float subtraction can give 0.020000000000003126.
        return self.now()-self.start <= self.budget

    def read(self, before, received, waiting, size, frames):
        self.read_ns += received-before
        self.decode_ns += self.now()-received
        self.peak = max(self.peak, waiting)
        self.reads += 1
        if len(self.arrivals)<32:
            self.arrivals.append((received-self.start, waiting, size, frames))

    def report(self):
        return dict(elapsed_ns=self.last-self.start, budget_ns=self.budget,
                    read_ns=self.read_ns, decode_ns=self.decode_ns, review_ns=self.review_ns,
                    packets=self.packets, drains=self.drains, reviews=self.reviews,
                    superseded=self.superseded, peak_bytes=self.peak, reads=self.reads,
                    arrivals=self.arrivals)


class PilotLink:
    wire_type = _Readback

    def __init__(self, port, system, cancel, fence_path, limits, *, fence_health=None):
        self.link = self.wire_type(port, system, cancel)
        self.guard = self.link.area_guard = area_guard.AreaGuard(
            fence_path, limits.margin_m, fence_health=fence_health)
        self.area, self.limits = self.guard.area, limits
        self.reserve = limits.min_battery_pct
        if not (0 < self.reserve < 100 and 0 < limits.max_bank_deg < 90
                and 0 < limits.max_climb < math.inf and 0 < limits.max_ground < math.inf
                and -math.inf < limits.low_amsl < limits.high_amsl < math.inf):
            raise ValueError("Check airframe limits and battery reserve.")
        self._review = self._before = self._mode = self._active_at = None
        self._fault = None
        self._confirmed = False
        self.settle_trace = None
        self._watch = None
        self._last, self._source = {}, {}
        # Observe every decoded packet, even if a newer one overwrites it
        # in Link.seen during the same serial read.
        self.link.codec.set_callback(self._observe)

    def _require_open(self):
        if self._fault:
            raise ValueError(self._fault)
        if self.link.cancel.is_set() or self.link.locked or self.link.fence_breached:
            raise ValueError("PX4 connection stopped or fence breach reported. Reconnect.")

    def pump(self):
        """One short blocking read, then drain a bounded number of queued frames."""
        self._require_open()
        try:
            for _ in range(32):
                if self.link.port.in_waiting > 4096:
                    raise ValueError("PX4 telemetry backlog.")
                self.link.pump()
                self._require_open()
                if not self.link.port.in_waiting:
                    return
            raise ValueError("Cannot keep up with PX4 telemetry.")
        except Exception as exc:
            self._fault = str(exc) or "PX4 read failed."
            raise

    def _validate_packet(self, m, airborne):
        kind = m.get_type()
        lim = self.limits
        if kind == "HEARTBEAT":
            if (not m.base_mode & c.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
                    or bool(m.base_mode & c.MAV_MODE_FLAG_SAFETY_ARMED) != airborne
                    or m.system_status != (c.MAV_STATE_ACTIVE if airborne else c.MAV_STATE_STANDBY)
                    or not airborne and survey_link.mode(m)[0] not in (1, 2, 3, 7)):
                raise ValueError("PX4 arming, state or mode incompatible with this review.")
        elif kind == "EXTENDED_SYS_STATE":
            if m.landed_state != (c.MAV_LANDED_STATE_IN_AIR if airborne else c.MAV_LANDED_STATE_ON_GROUND):
                raise ValueError("PX4 landed state does not match the review.")
        elif kind == "SYS_STATUS":
            problem = self.link._sensor_problem(m)
            if problem:
                raise ValueError(problem)
            mask = c.MAV_SYS_STATUS_SENSOR_BATTERY
            if (not 0 < m.voltage_battery < 65535
                    or not self.reserve < m.battery_remaining <= 100
                    or not (m.onboard_control_sensors_present & m.onboard_control_sensors_health
                            & m.onboard_control_sensors_enabled & mask)):
                raise ValueError("Battery estimate unavailable, unhealthy or at reserve.")
        elif kind == "BATTERY_STATUS":
            if (m.fault_bitmask or m.mode or m.charge_state != c.MAV_BATTERY_CHARGE_STATE_OK
                    or not self.reserve < m.battery_remaining <= 100):
                raise ValueError("PX4 battery fault, low charge or unknown remaining energy.")
        elif kind == "PARAM_VALUE" and self._review:
            proof, speeds = self._review
            if m.param_id in survey_link.PARAMS:
                if (m.param_type != c.MAV_PARAM_TYPE_REAL32
                        or m.param_value != speeds[survey_link.PARAMS.index(m.param_id)]):
                    raise ValueError("Reviewed airspeed parameters changed.")
            if m.param_id == "GF_ACTION":
                code = struct.unpack("<i", struct.pack("<f", m.param_value))[0]
                action = {2: "Hold", 3: "Return", 5: "Land"}.get(code)
                if (m.param_type != c.MAV_PARAM_TYPE_INT32 or action is None
                        or f"GF_ACTION = {action}." not in proof):
                    raise ValueError("Reviewed GF_ACTION changed.")
        elif airborne and kind == "GLOBAL_POSITION_INT":
            speed = math.hypot(m.vx, m.vy) / 100.
            if (not 0 < speed <= lim.max_ground or abs(m.vz / 100.) > lim.max_climb
                    or not lim.low_amsl < m.alt / 1000. < lim.high_amsl):
                raise ValueError("GPS speed, vertical rate or AMSL height outside test limits.")
        elif airborne and kind == "ATTITUDE":
            if (not all(math.isfinite(x) for x in
                        (m.roll, m.pitch, m.yaw, m.rollspeed, m.pitchspeed, m.yawspeed))
                    or abs(m.roll) > math.radians(lim.max_bank_deg)
                    or abs(m.pitch) >= math.pi / 2 or abs(m.yaw) > math.pi + 1e-5):
                raise ValueError("Invalid attitude or excess bank angle.")
        elif airborne and kind == "VFR_HUD":
            if not lim.min_eas <= m.airspeed <= lim.max_eas:
                raise ValueError(f"Airspeed {m.airspeed:.3f} m/s outside the approved "
                                 f"{lim.min_eas:g} to {lim.max_eas:g} m/s range.")
            if not 0 < m.groundspeed <= lim.max_ground:
                raise ValueError(f"Ground speed {m.groundspeed:.3f} m/s must be positive "
                                 f"and at most {lim.max_ground:g} m/s.")
            if not abs(m.climb) <= lim.max_climb:
                raise ValueError(f"Vertical speed {m.climb:.3f} m/s outside the approved "
                                 f"±{lim.max_climb:g} m/s range.")

    def _timestamp(self, m, now):
        kind = m.get_type()
        if kind not in _TIMES:
            return
        if not 0 <= now - self._last.get(kind, now) <= _TIMES[kind]:
            raise ValueError(f"{kind} receipt gap.")
        self._last[kind] = now
        if kind in ("ATTITUDE", "GLOBAL_POSITION_INT"):
            stamp = m.time_boot_ms
            if kind in self._source:
                old, offset = self._source[kind]
                if (not 0 < stamp - old <= _TIMES[kind] * 1000
                        or abs((now - stamp / 1000.) - offset) > _TIMES[kind]):
                    raise ValueError(f"{kind} source clock stalled, changed or skipped.")
            else:
                offset = now - stamp / 1000.
            self._source[kind] = stamp, offset

    def _observe(self, m):
        if self._watch is None or self._fault:
            return
        try:
            if m.get_type() == "BAD_DATA":
                raise ValueError("Corrupt PX4 telemetry.")
            if m.get_srcComponent() != 1 or m.get_srcSystem() != self.link.system:
                return
            if m.get_msgbuf()[0] != 0xFD:
                raise ValueError("Require a dedicated MAVLink 2 stream.")
            self._validate_packet(m, self._watch)
            if self._watch:
                self._timestamp(m, time.monotonic())
        except Exception as exc:
            self._fault = str(exc) or "Invalid telemetry."

    def _status(self, airborne):
        self._require_open()
        self.guard.check_file()
        if self.link.port.in_waiting:
            self.pump()
        required = _TIMES if airborne else {"HEARTBEAT": 1.5, "EXTENDED_SYS_STATE": 1.5,
                                            "SYS_STATUS": 1.5, "GLOBAL_POSITION_INT": 1.5,
                                            "BATTERY_STATUS": _TIMES["BATTERY_STATUS"]}
        for kind, age in required.items():
            packet = self.link.fresh(kind, age)
            if self.link.seen[kind][0] > time.monotonic():
                raise ValueError(f"{kind} receipt clock reversal.")
            if packet.get_msgbuf()[0] != 0xFD:
                raise ValueError("Require a dedicated MAVLink 2 stream.")
            self._validate_packet(packet, airborne)
        boundary = self.guard.refresh(self.link)
        if boundary.state != "inside":
            raise ValueError(boundary.message)
        return survey_link.mode(self.link.seen["HEARTBEAT"][2])

    def _generation(self):
        return self.link._generation, self.guard.status.serial

    def _readback(self, airborne):
        expected = self._generation()
        proof = self.guard.verify(self.link)
        end = time.monotonic() + (5 if airborne else 12)
        speeds = []
        for name in survey_link.PARAMS:
            item = self.link._ask(c.MAVLink_param_request_read_message(self.link.system, 1, name.encode(), -1),
                                  "PARAM_VALUE", end, lambda m: m.param_id == name)
            if item.param_type != c.MAV_PARAM_TYPE_REAL32:
                raise ValueError("PX4 airspeed parameter type mismatch.")
            speeds.append(item.param_value)
        lo, trim, hi = speeds
        lim = self.limits
        if not (0 < lo < trim < hi < math.inf
                and lo < lim.min_eas < lim.cruise_eas < lim.max_eas < hi):
            raise ValueError("Airspeed profile must stay inside PX4 minimum and maximum. Check trim.")
        self._status(airborne)
        self.guard.require(self.link)
        if self._generation() != expected:
            raise ValueError("PX4 health, fence or mode changed during readback.")
        return proof, tuple(speeds)

    def inspect(self):
        if self._before is not None:
            raise ValueError("Reconnect before conducting another review.")
        self._review = None
        self._status(False)
        self._watch = False
        try:
            self._review = self._readback(False)
            return self._review[0] + " Airspeed parameters verified while disarmed."
        finally:
            self._watch = None

    def prepare(self):
        if self._review is None or self._before is not None:
            raise ValueError("A fresh disarmed inspection is required before airborne review.")
        try:
            self._before = self._status(True)
            if self._before not in _INITIAL:
                raise ValueError("Start in PX4 Position or Mission while airborne.")
            self._watch = True
            for kind in _TIMES:
                when, _, packet = self.link.seen[kind]
                self._timestamp(packet, when)
            if self._readback(True) != self._review:
                raise ValueError("Onboard parameters or fence changed after ground inspection.")
            self._baseline = self._generation()
            self._pose()
            return "Airborne fence and airspeed readback matched the ground review."
        except Exception as exc:
            self._fault = str(exc) or "Airborne checks failed."
            raise

    def _pose(self):
        gps, att, hud = (self.link.seen[k][2] for k in ("GLOBAL_POSITION_INT", "ATTITUDE", "VFR_HUD"))
        pos_time, att_time = (self.link.seen[k][0] for k in ("GLOBAL_POSITION_INT", "ATTITUDE"))
        if abs(gps.time_boot_ms - att.time_boot_ms) > 200 or abs(pos_time - att_time) > .20:
            raise _PoseSkew("PX4 attitude and position times disagree.")
        ground = math.hypot(gps.vy, gps.vx) / 100.
        if (abs(hud.groundspeed - ground) > max(.5, .1 * ground)
                or abs(hud.climb + gps.vz / 100.) > 1.):
            raise ValueError("PX4 velocities disagree.")
        pos = self.guard.status.point
        stamp = min(pos_time, att_time)
        if self.guard.clearance(pos) <= self.limits.margin_m + self.limits.max_ground * (time.monotonic() - stamp):
            raise ValueError("Insufficient time-adjusted fence clearance.")
        east, north = self.area._project(pos, "Aircraft")
        return Pose(stamp, east, north, gps.alt / 1000., gps.vy / 100., gps.vx / 100.,
                    -gps.vz / 100., hud.airspeed, att.roll, att.pitch, att.yaw)

    def _mode_request_in_progress(self):
        return False

    def snapshot(self, mode_id, active: bool) -> Pose:
        """Permit one asynchronous transition into the registered external mode."""
        if self._watch is not True:
            raise ValueError("Airborne review incomplete.")
        try:
            start = time.monotonic()
            for attempt in range(16):
                try:
                    pose = self._review_pose(mode_id, active)
                except _PoseSkew:
                    # Only a transient mismatch between two individually
                    # valid streams can wait. Recheck all interlocks and
                    # deadlines after every read. No extrapolation.
                    if attempt == 15 or not 0 <= time.monotonic()-start < .020:
                        raise
                    self.pump()
                    continue
                if attempt and not 0 <= time.monotonic()-start <= .020:
                    raise ValueError("PX4 attitude and position pair arrived too late.")
                return pose
            raise ValueError("Missing synchronized PX4 pose.")
        except Exception as exc:
            self._fault = str(exc) or "Telemetry check failed."
            raise

    def _review_pose(self, mode_id, active):
        if (type(mode_id) is not int or not 23 <= mode_id <= 30 or type(active) is not bool
                or self._mode not in (None, mode_id)):
            raise ValueError("Missing or changed PX4 external mode identity.")
        self._mode = mode_id
        mode = self._status(True)
        now = time.monotonic()
        if active and self._active_at is None:
            self._active_at = now
        if not active and self._active_at is not None:
            raise ValueError("Pilot override or external mode loss.")
        # A requested transition can reach the MAVLink reader before
        # ROS. Only the runway subclass has an outstanding mode request.
        early = (not active and self._mode_request_in_progress()
                 and mode == (survey_link.AUTO, mode_id - 12))
        if early:
            pass
        elif active and mode == (survey_link.AUTO, mode_id - 12):
            if not self._confirmed and now - self._active_at > _MODE_GRACE:
                raise ValueError("External mode heartbeat arrived too late.")
            self._confirmed = True
        elif (self._confirmed or mode != self._before
              or active and now - self._active_at > _MODE_GRACE):
            raise ValueError("Pilot override, unexpected mode or missing external heartbeat.")
        # Link._interrupt invalidates AreaGuard once on the one expected
        # heartbeat change. Any additional interruption revokes review.
        allowed = tuple(value + int(self._confirmed or early) for value in self._baseline)
        if self._generation() != allowed:
            raise ValueError("Pilot control, health or fence changed during the session.")
        self.guard.require(self.link, allowed[1])
        return self._pose()

    def _waiting(self):
        return self.link.port.in_waiting or self.link.codec.buf_len()

    def _settle(self, review, budget=.020):
        """Review one stable input generation before sending anything.

        Drain through the normal decoder so a transient veto in the middle
        of a burst cannot disappear. A guard may itself read another frame.
        Only repeat unsent checks, never the command or its acknowledgement.
        """
        timer = _ReviewTiming(budget)
        wire = self.link
        initial = wire.counter
        # A mode request can perform its own pose check. The outer
        # request still has one deadline covering all the nested work.
        outer = wire.review_timer
        if outer is None:
            wire.review_timer = timer
        try:
            for _ in range(8):
                self._require_open()
                if not timer.in_time():
                    break
                if self._waiting():
                    timer.drains += 1
                    self.pump()
                    if self._waiting():
                        continue
                counter = wire.counter
                before = timer.now()
                if before-timer.start > timer.budget:
                    break
                previous_io = timer.read_ns + timer.decode_ns
                timer.reviews += 1
                result = review()
                timer.review_ns += timer.now()-before-(timer.read_ns+timer.decode_ns-previous_io)
                self._require_open()
                if wire.counter != counter or self._waiting():
                    timer.superseded += 1
                    continue
                self._require_open()
                if timer.in_time():
                    return result
                break
        except Exception as exc:
            self._fault = self._fault or str(exc) or "PX4 review failed."
            raise
        finally:
            timer.packets = wire.counter-initial
            if outer is None:
                wire.review_timer = None
                self.settle_trace = timer
        # No additional I/O or decoded values in a failed review report.
        elapsed = (timer.last-timer.start)/1e6
        self._fault = ("PX4 telemetry did not settle in time. No transmission. "
                       f"Elapsed {elapsed:.2f} ms of {budget*1000:g} ms, "
                       f"{timer.packets} packets, {timer.drains} drains, "
                       f"{timer.reviews} reviews, {timer.superseded} superseded, "
                       f"{wire.codec.buf_len()} undecoded bytes. "
                       f"Read {timer.read_ns} ns, decode {timer.decode_ns} ns, "
                       f"review {timer.review_ns} ns, peak {timer.peak} queued bytes, "
                       f"total {timer.last-timer.start} ns. Reads {timer.arrivals!r}")
        raise ValueError(self._fault)

    def check(self, mode_id, active: bool) -> Pose:
        """Finish a fragmented frame and review the latest complete sample."""
        return self._settle(lambda: self.snapshot(mode_id, active))
