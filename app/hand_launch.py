"""PX4 fixed-wing hand-launch configuration and passive launch observation.

The FMU owns acceleration detection, motor timing, preflight auto-disarm
and flight control. Neither a status event nor a low throttle command can
establish hand clearance, a stopped propeller or an airworthy aircraft.
"""
from __future__ import annotations

import math
import struct
import time

from pymavlink.dialects.v20 import common as c

if __package__:
    from . import launch_event
else:
    import launch_event


PARAMS = {
    "FW_LAUN_DETCN_ON":int, "COM_THROW_EN":int, "FW_THR_IDLE":float,
    "FW_THR_MIN":float, "FW_LAUN_AC_THLD":float, "FW_LAUN_AC_T":float,
    "FW_LAUN_MOT_DEL":float, "COM_DISARM_PRFLT":float, "COM_SPOOLUP_TIME":float,
}


def _real(value):
    """Match the exact float32 value carried in a PX4 PARAM_VALUE."""
    try:
        result, = struct.unpack("<f",struct.pack("<f",value))
    except (OverflowError,struct.error) as error:
        raise ValueError("Measured value is outside the PX4 range.") from error
    if not math.isfinite(result) or result <= 0:
        raise ValueError("Hand-launch calibration must be finite and positive on PX4.")
    return result


def verify_parameters(site, values):
    expected = {"FW_LAUN_DETCN_ON":1, "COM_THROW_EN":0,
                "FW_THR_IDLE":0., "FW_THR_MIN":0.,
                "FW_LAUN_AC_THLD":_real(site.trigger_mps2),
                "FW_LAUN_AC_T":_real(site.trigger_s),
                "FW_LAUN_MOT_DEL":_real(site.motor_delay_s),
                "COM_DISARM_PRFLT":_real(site.preflight_disarm_s)}
    for name,value in expected.items():
        if type(values.get(name)) is not PARAMS[name] or values[name] != value:
            raise ValueError(f"{name} disagrees with the verified fixed-wing hand-launch profile.")
    spool = values.get("COM_SPOOLUP_TIME")
    if (type(spool) is not float or not 0 <= spool <= 30 or site.trigger_s > 5
            or site.motor_delay_s > 10 or
            site.trigger_s + site.motor_delay_s >= site.preflight_disarm_s or
            spool + site.preflight_disarm_s >= site.launch_timeout_s):
        raise ValueError("Check PX4 spool, trigger, motor delay and preflight auto-disarm times.")
    return spool + values["COM_DISARM_PRFLT"]


class Monitor:
    """Track informative PX4 events separately from actual flight evidence."""
    def __init__(self, site):
        self.site = site
        self.window = self.started = self.deadline = self.clock_ms = None
        self.last = self.received = None
        self.air_transition = self.disarmed_before_flight = False
        self.events = []
        self.reset_stop()

    def configure(self, params):
        self.window = verify_parameters(self.site, params)

    def start(self, attitude):
        if self.window is None or self.started is not None:
            raise ValueError("Missing or repeated hand-launch review.")
        self.started = time.monotonic()
        self.deadline = self.started+self.window
        self.clock_ms = attitude.time_boot_ms

    def observe(self, packet, system):
        if self.started is None:
            return
        event = launch_event.read(packet,system)
        if event is None:
            return
        now = time.monotonic()
        elapsed = (event.boot_ms-self.clock_ms) % 2**32
        # The serial stream may replay buffered events. Do not reuse a
        # pre-arming sample or replace a new phase with an earlier one.
        if (not elapsed or abs(elapsed/1000-(now-self.started)) > 1.
                or self.last and not 0 < (event.sequence-self.last.sequence)%65536 < 32768):
            return
        if self.last and self.last.state in ("detected","enabled") and event.state == "waiting":
            return
        if self.last and self.last.state == "enabled" and event.state == "detected":
            return
        self.last,self.received = event,now
        self.events.append((event.state,event.boot_ms,event.sequence))
        if event.state == "detected" and event.delay_s != _real(self.site.motor_delay_s):
            raise ValueError("Launch detector reported a different motor delay. Check PX4.")
        if event.state == "bypass":
            raise ValueError("PX4 reported launch without motor delay. Pilot verify the aircraft.")

    def landed_state(self, state):
        if state in (c.MAV_LANDED_STATE_TAKEOFF,c.MAV_LANDED_STATE_IN_AIR):
            self.air_transition = True
        elif self.air_transition and state == c.MAV_LANDED_STATE_ON_GROUND:
            raise ValueError("Returned to ground during launch. Check the aircraft.")

    def note(self, pilot):
        """Status for the field operator. This never authorizes motor output."""
        now = time.monotonic()
        if self.disarmed_before_flight:
            return "PX4 disarmed before confirmed flight. No automatic retry."
        if not pilot.armed or pilot.pending is not None:
            return "Checking the PX4 arm request. Keep clear of the propeller."
        if self.air_transition:
            return "PX4 takeoff · Monitoring climb to survey hold."
        if now > self.deadline + 3.:
            raise TimeoutError("No confirmed takeoff or disarm. Treat the propeller as live. Check PX4.")
        if now >= self.deadline:
            return "Launch window elapsed. Do not release. Awaiting PX4 disarm confirmation."
        if self.last and self.last.state in ("detected","enabled"):
            return "PX4 reports launch detection. Motor may be live. Awaiting airborne telemetry."
        current = pilot.link.fresh("MISSION_CURRENT")
        if (pilot.channel.vehicle == "MISSION" and current.seq == 0
                and current.mission_state == c.MISSION_STATE_ACTIVE and self.last
                and self.last.state == "waiting" and now-self.received<=4.5):
            return "PX4 armed · Launch detector reported running. Acceleration can start the propeller."
        return "PX4 armed · Detector status unconfirmed. Keep clear of the propeller."

    def reset_stop(self):
        self._stop_start = self._last_stamp = self._first_rx = self._last_rx = None

    def check_stopped(self, gps):
        """Require one second on both clocks and an uninterrupted position stream."""
        if max(math.hypot(gps.vx,gps.vy),abs(gps.vz)) > 50:
            self.reset_stop()
            return False
        stamp = gps.time_boot_ms
        now = time.monotonic()
        if self._last_stamp is not None:
            if stamp < self._last_stamp or now < self._last_rx:
                raise ValueError("PX4 position clock changed during landing confirmation.")
            if stamp-self._last_stamp > 500 or now-self._last_rx > .5:
                self.reset_stop()
        if self._stop_start is None:
            self._stop_start, self._first_rx = stamp, now
        if stamp != self._last_stamp:
            self._last_stamp, self._last_rx = stamp, now
        return stamp-self._stop_start >= 1000 and now-self._first_rx >= 1.
