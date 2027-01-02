"""One reviewed PX4 runway or hand-launch sortie. No plan, parameter or direct actuator writes.

Mission start can arm the aircraft. Only the explicit automatic workflow
constructs this link. Each request is single-use, with a specific source
mode, recipient, parameter set, response deadline and observed transition.
"""
from __future__ import annotations

import math
import struct
import time

from pymavlink.dialects.v20 import common as c

if __package__:
    from . import flight_health, field_plan, flight_input, hand_launch, runway_plan, survey_link
else:
    import flight_health, field_plan, flight_input, hand_launch, runway_plan, survey_link

MISSION = (survey_link.AUTO, survey_link.MISSION)
RETURN = (survey_link.AUTO, survey_link.RTL)
START, ENTER, RECOVER = c.MAV_CMD_MISSION_START, c.MAV_CMD_DO_SET_MODE, c.MAV_CMD_NAV_RETURN_TO_LAUNCH
GROUND, AIR = c.MAV_LANDED_STATE_ON_GROUND, c.MAV_LANDED_STATE_IN_AIR


def _extensions(packet, offset, count):
    """Read PX4's MAVLink 2 extension IDs even with older pymavlink XML.

    parse_buffer has already checked framing and CRC. A truncated MAVLink 2
    payload is zero-padded here, never extended using the checksum bytes.
    """
    raw = packet.get_msgbuf()
    if not raw or raw[0] != 0xfd or len(raw) < 12 + raw[1]:
        raise ValueError("Require validated MAVLink 2 plan identifiers.")
    payload = bytes(raw[10:10+raw[1]]).ljust(offset + count*4, b"\0")
    return struct.unpack_from("<" + "I"*count, payload, offset)


def _parameter(m, types):
    kind = types[m.param_id]
    if kind is int and m.param_type == c.MAV_PARAM_TYPE_INT32:
        return struct.unpack("<i",struct.pack("<f",m.param_value))[0]
    if kind is float and m.param_type == c.MAV_PARAM_TYPE_REAL32 and math.isfinite(m.param_value):
        return m.param_value
    raise ValueError(f"Incorrect PX4 parameter type for {m.param_id}.")


class _Wire(flight_input._Readback):
    def _send(self, packet):
        kind = packet.get_type()
        if (kind == "PARAM_REQUEST_READ" and packet.param_id in self.types or
                kind in ("MISSION_REQUEST_LIST", "MISSION_REQUEST_INT", "MISSION_ACK") and
                packet.mission_type in (c.MAV_MISSION_TYPE_MISSION, c.MAV_MISSION_TYPE_RALLY)
                and (kind != "MISSION_ACK" or packet.type == c.MAV_MISSION_ACCEPTED)):
            if (packet.target_system,packet.target_component) != (self.system,1):
                raise ValueError("Unexpected mission readback recipient.")
            return survey_link.Link._send(self,packet)
        # Includes rejecting arbitrary COMMAND_LONG via inherited helpers.
        return super()._send(packet)

    def download_site(self):
        end = time.monotonic()+12
        params = {}
        for name in self.types:
            item = self._ask(c.MAVLink_param_request_read_message(self.system,1,name.encode(),-1),
                             "PARAM_VALUE",end,lambda m: m.param_id == name)
            params[name] = _parameter(item, self.types)
        items = []
        try:
            for kind in (c.MAV_MISSION_TYPE_RALLY,c.MAV_MISSION_TYPE_MISSION):
                self.mission_type = kind
                count = self._ask(c.MAVLink_mission_request_list_message(self.system,1,kind),
                                  "MISSION_COUNT",end,lambda m: m.mission_type == kind)
                if kind == c.MAV_MISSION_TYPE_RALLY:
                    if count.count:
                        raise ValueError("A rally point could divert PX4 away from the landing site.")
                else:
                    if count.count != 5:
                        raise ValueError("Expected the five-item fixed-wing mission.")
                    for seq in range(count.count):
                        req = c.MAVLink_mission_request_int_message(self.system,1,seq,kind)
                        items.append(self._ask(req,"MISSION_ITEM_INT",end,lambda m:m.seq == seq))
                self._send(c.MAVLink_mission_ack_message(self.system,1,c.MAV_MISSION_ACCEPTED,kind))
        finally:
            self.mission_type = c.MAV_MISSION_TYPE_MISSION
        return items, params


class AutomaticPilot(flight_input.PilotLink):
    wire_type = _Wire

    def __init__(self, port, system, cancel, fence_path, limits, site, channel):
        if type(site) not in (field_plan.Site,runway_plan.Site):
            raise ValueError("Unrecognised automatic launch profile.")
        site.check(limits)
        self.hand = hand_launch.Monitor(site) if type(site) is field_plan.Site else None
        self.profile = field_plan if self.hand else runway_plan
        self.site, self.channel = site, channel
        self.phase = "GROUND"
        self.plan = self.ids = self.params = self.base_mode = None
        self.last_ack = self.pending = self.deadline = None
        self.armed = self.in_air = self.external = self.returning = self.disarmed = False
        self.last_progress = 0
        self.return_due = False
        self.budget = flight_health.Budget()
        super().__init__(port,system,cancel,fence_path,limits,fence_health=channel.fence_health)
        self.link.types = dict(self.profile.PARAMS)
        if self.hand:
            self.link.types.update(hand_launch.PARAMS)
            if site.terrain_glide:
                self.link.types.update(field_plan.GLIDE_PARAMS)
        self.profile.load(self.guard.path,self.area,limits,site)

    def _current(self,m):
        ids = _extensions(m,6,3)
        if (m.total != 5 or not ids[0] or not ids[1] or
                (self.ids is not None and ids != self.ids)):
            raise ValueError("Mission, fence or rally set changed or missing PX4 IDs.")
        if self.phase == "GROUND":
            if m.seq != 0 or m.mission_state != c.MISSION_STATE_NOT_STARTED:
                raise ValueError("PX4 must report a valid, unstarted mission at item zero.")
        elif self.phase != "RECOVERY":
            if (m.seq < self.last_progress or m.seq > 1 or
                    m.mission_state not in (c.MISSION_STATE_NOT_STARTED,c.MISSION_STATE_ACTIVE,
                                            c.MISSION_STATE_PAUSED)):
                raise ValueError("Unexpected mission progress or invalidated flight plan.")
            self.last_progress = m.seq
        return ids

    def _home(self, home):
        # The aircraft diverges from launch heading in flight. This
        # comparison checks home coordinates only, using the surveyed bearing.
        yaw = math.remainder(math.radians(self.site.heading_deg),math.tau)
        self.profile.verify_start(self.plan,self.site,
                                  (home.latitude/1e7,home.longitude/1e7,home.altitude/1000),yaw)

    def _heartbeat(self,m):
        armed = bool(m.base_mode & c.MAV_MODE_FLAG_SAFETY_ARMED)
        mode = survey_link.mode(m)
        # PX4 can revert to UNINIT after disarming when a ground check
        # fails. Accept it only where no further flight request can follow.
        passive = self.hand and not armed and (
            self.phase=="TAKEOFF" and self.armed and not self.hand.air_transition or
            self.phase=="RECOVERY" and self.returning)
        expected = c.MAV_STATE_ACTIVE if armed else c.MAV_STATE_STANDBY
        if (self.phase=="TAKEOFF" and self.hand and self.armed and armed
                and not self.hand.air_transition and m.system_status==c.MAV_STATE_CRITICAL
                and m.base_mode & c.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED):
            # A native failsafe and its critical heartbeat can arrive in
            # either order. Surface a queued STOP with its source reason
            # before failing on the generic state mismatch. Never wait for
            # the bridge or resume on a healthy bridge report.
            self.channel.poll()
        if (not m.base_mode & c.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED or
                (m.system_status != expected and not (passive and m.system_status==c.MAV_STATE_UNINIT))):
            raise ValueError("Unexpected PX4 state.")
        if self.phase == "GROUND":
            if armed or mode != self.base_mode:
                raise ValueError("Pilot state changed before launch.")
        elif self.phase == "TAKEOFF":
            if self.hand and self.armed and not armed and not self.hand.air_transition:
                self.hand.disarmed_before_flight = True
                return
            if self.hand and self.hand.disarmed_before_flight:
                raise ValueError("Unexpected rearm after launch cancellation.")
            if not self.armed and not armed and mode == self.base_mode:
                return
            if not armed or mode != MISSION:
                raise ValueError("Pilot took control or Mission ended during takeoff.")
            self.armed = True
        elif self.phase == "ENTERING":
            if armed and mode == (survey_link.AUTO,self.channel.mode_id-12):
                self.external = True
            elif not armed or self.external or mode != MISSION:
                raise ValueError("Pilot changed mode during handover.")
        elif self.phase == "RECOVERY":
            if not armed:
                if not self.returning:
                    raise ValueError("Disarmed before confirmation of Return.")
                self.disarmed = True
            elif self.disarmed:
                raise ValueError("Aircraft rearmed during recovery.")
            elif mode == RETURN:
                self.returning = True
            elif self.returning or mode != self.departure:
                raise ValueError("Return interrupted. Check pilot controls.")

    def _observe(self,m):
        super()._observe(m)
        if self._fault or self.base_mode is None:
            return
        try:
            kind = m.get_type()
            if kind == "BAD_DATA":
                raise ValueError("Invalid MAVLink stream.")
            # Older pymavlink versions keep EVENT as an opaque v2 frame
            # with dummy source fields. The decoder checks the actual header.
            if self.hand and self.phase == "TAKEOFF" and kind in ("EVENT","UNKNOWN_410"):
                self.hand.observe(m,self.link.system)
                return
            if m.get_srcComponent()!=1 or m.get_srcSystem()!=self.link.system:
                return
            if m.get_msgbuf()[0]!=0xfd:
                raise ValueError("Require MAVLink 2 for the entire sortie.")
            if kind == "COMMAND_ACK" and self.pending is not None and (
                    m.command == self.pending and m.target_system == survey_link.GCS and
                    m.target_component == survey_link.COMPONENT):
                if time.monotonic() > self.deadline or m.result != c.MAV_RESULT_ACCEPTED:
                    raise ValueError(f"PX4 request {m.command} rejected or late. Result {m.result}.")
                self.last_ack, self.pending = self.pending, None
            if self.phase=="RECOVERY" and self.hand:
                # A second packet in the same read cannot hide renewed
                # movement or an interrupted touchdown report.
                if (kind=="EXTENDED_SYS_STATE" and m.landed_state!=GROUND or
                        kind=="GLOBAL_POSITION_INT" and max(math.hypot(m.vx,m.vy),abs(m.vz))>50):
                    self.hand.reset_stop()
            # Once the site is approved, a later stationary sample must
            # never conceal motion or misalignment earlier in the burst.
            # Check each component independently. _ground still requires
            # a synchronized position and heading pair before launch.
            if self.phase=="GROUND" and self.plan is not None:
                if kind=="GLOBAL_POSITION_INT":
                    if max(abs(m.vz),math.hypot(m.vx,m.vy))>50:
                        raise ValueError("Require a stationary aircraft before launch.")
                    self.profile.verify_start(self.plan,self.site,(m.lat/1e7,m.lon/1e7,m.alt/1000),
                                              math.remainder(math.radians(self.site.heading_deg),math.tau))
                elif kind=="ATTITUDE":
                    self.profile.verify_start(self.plan,self.site,self.plan.start,m.yaw)
            if kind == "HEARTBEAT":
                self._heartbeat(m)
            elif kind == "MISSION_CURRENT":
                self._current(m)
            elif kind == "HOME_POSITION" and self.plan is not None and self.phase != "RECOVERY":
                self._home(m)
            elif kind == "GLOBAL_POSITION_INT" and self.phase == "ENTERING":
                xy = self.area._project((m.lat/1e7,m.lon/1e7),"Aircraft")
                if self.area._clearance(xy)<=self.plan.reserve_m:
                    raise ValueError("Aircraft too close to the boundary for the return turn.")
            elif kind == "MISSION_COUNT" and self.ids and (
                    m.target_system,m.target_component) == (survey_link.GCS,survey_link.COMPONENT):
                if m.mission_type not in (0,1,2) or _extensions(m,5,1)[0] != self.ids[m.mission_type]:
                    raise ValueError("PX4 download and active plan IDs disagree.")
            elif kind == "PARAM_VALUE" and self.params and m.param_id in self.params:
                if _parameter(m, self.link.types) != self.params[m.param_id]:
                    raise ValueError("Launch or recovery settings changed.")
            elif kind == "EXTENDED_SYS_STATE" and self.phase == "TAKEOFF":
                if self.hand:
                    self.hand.landed_state(m.landed_state)
                if m.landed_state == AIR:
                    self.in_air = True
                elif self.in_air or m.landed_state not in (GROUND,c.MAV_LANDED_STATE_TAKEOFF):
                    raise ValueError("Unexpected landing state during takeoff.")
            elif kind in ("SYS_STATUS","BATTERY_STATUS") and self.phase != "RECOVERY":
                self._validate_packet(m,False)
                if m.battery_remaining <= self.site.return_pct:
                    self.return_due = True
            if self.phase == "TAKEOFF" and kind == "GLOBAL_POSITION_INT":
                if (math.hypot(m.vx,m.vy)/100 > self.limits.max_ground or
                        m.alt/1000 >= self.limits.high_amsl):
                    raise ValueError("Launch exceeds ground speed or altitude limit.")
        except Exception as exc:
            self._fault = str(exc) or "Runway status failed."

    def _require_open(self):
        super()._require_open()
        if self.pending is not None and time.monotonic() > self.deadline:
            raise TimeoutError("PX4 acknowledgement missing. No retry. Confirm mode independently.")

    def battery(self):
        for kind in ("BATTERY_STATUS","SYS_STATUS"):
            m = self.link.fresh(kind,flight_input._TIMES[kind])
            self._validate_packet(m,False)
            if m.battery_remaining <= self.site.return_pct:
                self.return_due = True
        reports=[self.link.seen[k] for k in ("BATTERY_STATUS","SYS_STATUS")]
        pct=min(row[2].battery_remaining for row in reports)
        prediction=getattr(reports[0][2],"time_remaining",None)
        if not self.armed:
            if (prediction is not None and prediction>0 and
                    prediction*(pct-self.reserve)/pct<=self.site.recovery_timeout_s+self.site.launch_timeout_s):
                raise ValueError("Reported battery time cannot cover launch, return and reserve.")
        else:
            if self.budget.update(min(row[0] for row in reports),pct,self.reserve,
                                  self.site.return_pct,self.site.recovery_timeout_s,prediction):
                self.return_due=True
        return self.return_due

    def inspect(self):
        if self.base_mode is not None:
            raise ValueError("Launch authorisation is single-use.")
        self.base_mode = self._status(False)
        self.ids = self._current(self.link.fresh("MISSION_CURRENT"))
        proof = super().inspect()
        self.ground_token = self._generation()
        self._watch = False
        items, self.params = self.link.download_site()
        self._require_open()
        if self.hand:
            self.hand.configure(self.params)
        self.plan = self.profile.review(self.guard.path,items,self.area,self.limits,self.site,self.params)
        self._ground()
        return proof + " " + self.plan.report

    def _ground(self):
        if self.phase != "GROUND" or not self.plan or self._status(False) != self.base_mode:
            raise ValueError("Unexpected launch state.")
        self.guard.require(self.link)
        if self._generation() != self.ground_token or self.battery():
            raise ValueError("Health, battery or control state changed before launch.")
        self._current(self.link.fresh("MISSION_CURRENT"))
        self._home(self.link.fresh("HOME_POSITION",3.))
        g = self.link.fresh("GLOBAL_POSITION_INT",.35)
        a = self.link.fresh("ATTITUDE",.35)
        if max(abs(g.vz),math.hypot(g.vx,g.vy)) > 50 or abs(g.time_boot_ms-a.time_boot_ms)>200:
            raise ValueError("Require a stationary aircraft and current position and attitude.")
        self.profile.verify_start(self.plan,self.site,(g.lat/1e7,g.lon/1e7,g.alt/1000),a.yaw)
        if not self.channel.fence_health() or self.channel.vehicle != "GROUND":
            raise ValueError("PX4 must confirm ground, RC, fence and preflight readiness.")

    def _review_request(self,command,guard):
        if self.pending is not None:
            raise ValueError("Another flight request is pending.")
        channel = self.channel
        if command == START and self.phase == "GROUND":
            self._ground()
            expected, args, phase = "GROUND", (0.,), "TAKEOFF"
        elif command == ENTER and self.phase == "TAKEOFF" and self.last_ack == START:
            if channel.state != "READY" or self.battery() or not self.at_anchor():
                raise ValueError("Not ready to leave the survey hold.")
            self.check(channel.mode_id,False)
            expected, args, phase = "MISSION",(1.,4.,float(channel.mode_id-12)),"ENTERING"
        elif command == RECOVER and self.phase in ("TAKEOFF","ENTERING"):
            if self.phase == "ENTERING":
                if not self.confirmed():
                    raise ValueError("External control not independently confirmed.")
                self.check(channel.mode_id,True)
                expected = "SURVEY"
            else:
                if not self.at_anchor():
                    raise ValueError("Not established at survey height.")
                if self._before is not None:
                    self.check(channel.mode_id,False)
                expected = "MISSION"
            self.departure = survey_link.mode(self.link.fresh("HEARTBEAT",1.6))
            args, phase = (), "RECOVERY"
        else:
            raise ValueError("Unauthorized or repeated flight transition.")
        wire = self.link
        packet = c.MAVLink_command_long_message(wire.system,1,command,0,
                                                  *(args + (math.nan,)*(7-len(args))))
        data = packet.pack(wire.codec)
        guard()
        self._require_open()
        if not channel.fence_health() or channel.vehicle != expected:
            raise ValueError("PX4 state changed at transmission.")
        return data, phase

    def _request(self,command,guard):
        # If telemetry arrived while checking the camera, scan or bridge,
        # repeat all command-specific checks against the new aircraft state.
        # Keep the existing ground and airborne drain deadlines.
        wire = self.link
        data, phase = self._settle(lambda: self._review_request(command,guard),
                                   .100 if command == START else .020)
        # Commit before the write so a partial send can never be retried.
        self.phase, self.pending, self.last_ack = phase,command,None
        self.deadline = time.monotonic()+2.
        if phase != "ENTERING":
            self._watch = None
        if self.hand and phase=="TAKEOFF":
            self.hand.start(wire.fresh("ATTITUDE",.35))
        if phase == "RECOVERY":
            # The mode process exits on deactivation. No further commands or
            # fence health assertions are made. Observe landing independently.
            wire.area_guard = None
            self.recovery_counter = wire.counter
        wire.codec.seq = (wire.codec.seq+1)%256
        if wire.cancel.is_set() or wire.locked or wire.port.write(data)!=len(data):
            wire.locked = True
            raise IOError("Flight request stopped or incomplete. Verify PX4 independently.")

    def launch(self,guard):
        self._request(START,guard)

    def at_anchor(self):
        self._require_open()
        self.guard.check_file()
        self.guard.require(self.link)
        self._home(self.link.fresh("HOME_POSITION",3.))
        progress = self.link.fresh("MISSION_CURRENT")
        self._current(progress)
        h = self.link.fresh("HEARTBEAT",1.6)
        g = self.link.fresh("GLOBAL_POSITION_INT",.35)
        land = self.link.fresh("EXTENDED_SYS_STATE",2.5)
        self.battery()
        if self.hand and self.hand.disarmed_before_flight:
            raise ValueError("PX4 disarmed before launch. No automatic retry.")
        if not (self.armed and self.last_ack==START and self.in_air and
                self.channel.vehicle == "MISSION" and survey_link.mode(h) == MISSION and
                progress.seq==1 and progress.mission_state==c.MISSION_STATE_ACTIVE and
                land.landed_state == AIR):
            return False
        implied_home = (g.alt-g.relative_alt)/1000
        if abs(implied_home-self.plan.start[2]) > self.site.height_error_m:
            raise ValueError("Airborne PX4 home elevation disagrees with the surveyed launch point. "
                             f"At {g.time_boot_ms} ms, AMSL {g.alt/1000:.3f} m minus relative "
                             f"{g.relative_alt/1000:.3f} m implies {implied_home:.3f} m. "
                             f"Surveyed {self.plan.start[2]:.3f} m, tolerance {self.site.height_error_m:.3f} m.")
        lat,lon,alt = self.plan.anchor
        xy = self.area._project((g.lat/1e7,g.lon/1e7),"Aircraft")
        distance = math.dist(xy,self.area._project((lat,lon),"Hold"))
        lim = self.limits
        return (abs(distance-abs(self.plan.radius_m)) <= max(lim.margin_m,lim.lead) and
                self.area._clearance(xy)>self.plan.reserve_m and
                abs(g.alt/1000-alt)<=lim.half_height_m and
                abs(g.vz/100)<=lim.max_climb and 0<math.hypot(g.vx,g.vy)/100<=lim.max_ground and
                lim.min_eas<=self.link.fresh("VFR_HUD",.65).airspeed<=lim.max_eas)

    def enter(self,guard):
        self._request(ENTER,guard)

    def snapshot(self, mode_id, active):
        self._current(self.link.fresh("MISSION_CURRENT"))
        self._home(self.link.fresh("HOME_POSITION",3.))
        return super().snapshot(mode_id,active)

    def _mode_request_in_progress(self):
        return self.phase=="ENTERING" and self.external and time.monotonic() <= self.deadline

    def confirmed(self):
        return (self.phase=="ENTERING" and self.last_ack==ENTER and self.channel.active and
                self.external and self._confirmed)

    def recover(self,guard):
        self._request(RECOVER,guard)

    def landed(self):
        """Require observed RTL, touchdown at the site and a later disarm."""
        self._require_open()
        if self.phase!="RECOVERY" or self.last_ack!=RECOVER or not self.returning:
            return False
        link = self.link
        h = link.fresh("HEARTBEAT",1.6)
        g = link.fresh("GLOBAL_POSITION_INT",.5)
        state = link.fresh("EXTENDED_SYS_STATE",2.5)
        if (not self.disarmed or h.base_mode & c.MAV_MODE_FLAG_SAFETY_ARMED or
                state.landed_state != GROUND or
                any(link.seen[k][1]<=self.recovery_counter for k in
                    ("HEARTBEAT","GLOBAL_POSITION_INT","EXTENDED_SYS_STATE"))):
            return False
        if self.hand:
            # Landing can be at another bearing and elevation. Verify the
            # resting position in patch coordinates instead of runway axes.
            if not self.hand.check_stopped(g):
                return False
            self.profile.verify_landing(self.plan,self.site,(g.lat/1e7,g.lon/1e7,g.alt/1000))
            return True
        if max(math.hypot(g.vx,g.vy),abs(g.vz)) > 50:
            return False
        xy = self.area._project((g.lat/1e7,g.lon/1e7),"Touchdown")
        origin = self.area._project(self.plan.start[:2],"Runway")
        e,n = xy[0]-origin[0], xy[1]-origin[1]
        a = math.radians(self.site.heading_deg)
        along, cross = e*math.sin(a)+n*math.cos(a),e*math.cos(a)-n*math.sin(a)
        if (not -self.site.start_error_m <= along <= self.site.length_m or
                abs(cross)>self.site.width_m/2 or
                abs(g.alt/1000-self.plan.land[2])>self.site.height_error_m):
            raise ValueError("Disarmed away from the expected runway. Check the aircraft.")
        return True


# Keep the original programmatic entry point for 4.7 integrations.
RunwayPilot = AutomaticPilot
