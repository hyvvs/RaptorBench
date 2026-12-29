"""MAVLink wire tests against an isolated in-memory peer, never a serial port.

The peer scripts replies and telemetry. It does not emulate PX4's flight
dynamics, mission feasibility checks, firmware behaviour or sensor timing.
"""
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
from types import SimpleNamespace
import unittest
from unittest.mock import patch

try:
    from pymavlink.dialects.v20 import common as c
except ImportError:
    c = None

if c:
    if __package__:
        from . import survey_link as sl
    else:
        import survey_link as sl


class Wire:
    """Duplex byte stream. Fragment incoming MAVLink frames across reads."""

    def __init__(self):
        self.encoder = c.MAVLink(None, srcSystem=13, srcComponent=1)
        self.parser = c.MAVLink(None)
        self.inbox = bytearray()
        self.sent = []
        self.now = 0.
        self.speeds = {"FW_AIRSPD_MIN": 10., "FW_AIRSPD_TRIM": 15., "FW_AIRSPD_MAX": 25.}
        self.items = [
            c.MAVLink_mission_item_int_message(
                246, 190, i, c.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, command,
                int(i == 0), 1, 0, 0, 0, math.nan, 10000000+(i+1)*10000, 20000000, 80.)
            for i, command in enumerate([c.MAV_CMD_NAV_TAKEOFF, c.MAV_CMD_NAV_WAYPOINT,
                                         c.MAV_CMD_NAV_WAYPOINT, c.MAV_CMD_NAV_RETURN_TO_LAUNCH])]
        self.result = c.MAV_RESULT_ACCEPTED
        self.ack_component = 190
        self.mode_reply = True
        self.armed = False
        self.main, self.sub = 1, 0

    @property
    def commands(self):
        return [m for m in self.sent if m.get_type() == "COMMAND_LONG"]

    @property
    def in_waiting(self):
        return len(self.inbox)

    def read(self, size):
        self.now += .005 if self.inbox else .1
        n = min(size, 17)
        data = bytes(self.inbox[:n])
        del self.inbox[:n]
        return data

    def emit(self, packet):
        self.inbox.extend(packet.pack(self.encoder))
        self.encoder.seq = (self.encoder.seq + 1) % 256

    def heartbeat(self):
        base = c.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
        if self.armed:
            base |= c.MAV_MODE_FLAG_SAFETY_ARMED
        status = c.MAV_STATE_ACTIVE if self.armed else c.MAV_STATE_STANDBY
        self.emit(c.MAVLink_heartbeat_message(
            c.MAV_TYPE_FIXED_WING, c.MAV_AUTOPILOT_PX4, base,
            self.main << 16 | self.sub << 24, status, 3))

    def telemetry(self, airborne=False, seq=0, roll=0., healthy=True, stamp=1):
        self.heartbeat()
        landed = c.MAV_LANDED_STATE_IN_AIR if airborne else c.MAV_LANDED_STATE_ON_GROUND
        self.emit(c.MAVLink_extended_sys_state_message(0, landed))
        self.emit(c.MAVLink_mission_current_message(seq))
        sensors = (c.MAV_SYS_STATUS_SENSOR_GPS | c.MAV_SYS_STATUS_SENSOR_DIFFERENTIAL_PRESSURE
                   | c.MAV_SYS_STATUS_SENSOR_RC_RECEIVER | c.MAV_SYS_STATUS_GEOFENCE)
        self.emit(c.MAVLink_sys_status_message(
            sensors, sensors, sensors if healthy else 0, 0, 12000, 0, 100, 0, 0, 0, 0, 0, 0))
        self.emit(c.MAVLink_global_position_int_message(stamp, 10000000, 20000000, 0, 0, 0, 0, 0, 0))
        self.emit(c.MAVLink_vfr_hud_message(15, 15, 0, 30, 80, 0))
        self.emit(c.MAVLink_attitude_message(1, roll, 0, 0, 0, 0, 0))

    def write(self, data):
        if data[0] != 0xfd:
            raise AssertionError("Expected MAVLink 2")
        req, = self.parser.parse_buffer(data)
        if (req.get_srcSystem(), req.get_srcComponent(), req.target_system,
                req.target_component) != (246, 190, 13, 1):
            raise AssertionError("Unexpected addressing")
        self.sent.append(req)
        kind = req.get_type()
        if kind == "PARAM_REQUEST_READ":
            self.emit(c.MAVLink_param_value_message(
                req.param_id.encode(), self.speeds[req.param_id], c.MAV_PARAM_TYPE_REAL32,
                len(self.speeds), list(self.speeds).index(req.param_id)))
        elif kind == "MISSION_REQUEST_LIST":
            self.emit(c.MAVLink_mission_count_message(246, 190, len(self.items)))
        elif kind == "MISSION_REQUEST_INT":
            self.emit(self.items[req.seq])
        elif kind == "MISSION_ACK":
            if req.type != c.MAV_MISSION_ACCEPTED:
                raise AssertionError("Mission readback failed")
        elif kind == "COMMAND_LONG":
            self.emit(c.MAVLink_command_ack_message(
                req.command, self.result, target_system=246, target_component=self.ack_component))
            if req.command == c.MAV_CMD_DO_SET_STANDARD_MODE:
                if self.mode_reply and self.result == c.MAV_RESULT_ACCEPTED:
                    self.main = 4
                    self.sub = {6: 4, 5: 5}[req.param1]
                self.heartbeat()
            elif req.command != c.MAV_CMD_DO_CHANGE_SPEED:
                raise AssertionError(f"Unexpected flight command {req.command}")
        else:
            raise AssertionError(f"Unexpected message {kind}")
        return len(data)


@unittest.skipUnless(c, "Needs pymavlink")
class SurveyLinkTests(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / "map.json"
        self.path.write_text('{"margin_m":5,"exclusions":[{"lat":1,"lon":2.01,"radius_m":50}]}')
        self.wire = Wire()
        self.link = sl.Link(self.wire, 13, Event())
        clock = patch.object(sl, "time", SimpleNamespace(monotonic=lambda: self.wire.now))
        clock.start()
        self.addCleanup(clock.stop)
        self.status()

    def status(self, **kw):
        self.wire.telemetry(**kw)
        while self.wire.in_waiting:
            self.link.pump()

    def prepare(self):
        plan = self.link.inspect(self.path)
        self.assertEqual(self.wire.commands, [])
        self.wire.armed = True  # Independent state change at peer, never sent by Link.
        self.status()
        return plan.signature

    def airborne(self):
        self.link.start(self.path, self.prepare(), lambda: True)
        self.status(airborne=True, seq=2)
        self.link.enable(12, 14)

    def test_roundtrip(self):
        plan = self.link.inspect(self.path)
        self.assertEqual(plan.speeds, (10., 15., 25.))
        self.assertEqual(plan.legs[1], (1.002, 2., 80.))
        self.assertIn("1 mapped circle", plan.summary())
        with self.assertRaises(ValueError):
            self.link.start(self.path, plan.signature, lambda: True)
        self.assertFalse(self.wire.commands)
        self.wire.armed = True
        self.status()
        self.link.start(self.path, plan.signature, lambda: True)
        self.assertTrue(self.link.launched)
        self.assertEqual([m.seq for m in self.wire.sent if m.get_type() == "MISSION_REQUEST_INT"],
                         [0, 1, 2, 3] * 2)
        with self.assertRaises(ValueError):
            self.link.return_home()
        with self.assertRaises(ValueError):
            self.link.enable(12, 14)
        self.status(airborne=True, seq=1)
        with self.assertRaises(ValueError):
            self.link.enable(12, 14)
        self.status(airborne=True, seq=2)
        for bounds in [(10, 14), (14, 14), (11, 16)]:
            with self.assertRaises(ValueError):
                self.link.enable(*bounds)
        self.link.enable(12, 14)
        for value in [11.99, 14.01, math.nan, math.inf]:
            with self.assertRaises(ValueError):
                self.link.airspeed(value)
        self.link.airspeed(13.5)
        self.link.return_home()
        self.assertFalse(self.link.launched or self.link.pacing)
        with self.assertRaises(ValueError):
            self.link.airspeed(13.)
        start, speed, recovery = self.wire.commands
        self.assertEqual((start.command, start.param1), (262, 6))
        self.assertEqual((speed.command, speed.param1, speed.param2, speed.param3, speed.param4),
                         (178, 0, 13.5, -1, 0))
        self.assertEqual((recovery.command, recovery.param1), (262, 5))

    def test_armed_review_blocked(self):
        self.wire.armed = True
        self.status()
        with self.assertRaisesRegex(ValueError, "disarmed"):
            self.link.inspect(self.path)
        self.assertFalse(self.wire.sent)

    def test_nonzero_current_or_bad_sensors(self):
        for kw in [{"seq": 1}, {"healthy": False}]:
            self.status(**kw)
            with self.assertRaises(ValueError):
                self.link.inspect(self.path)
        self.assertFalse(self.wire.sent)

    def test_missing_takeoff(self):
        self.wire.items[0].command = c.MAV_CMD_NAV_WAYPOINT
        with self.assertRaises(ValueError):
            self.link.inspect(self.path)
        self.assertFalse(self.wire.commands)

    def test_altered_mission(self):
        signature = self.prepare()
        self.wire.items[1].y += 1000
        with self.assertRaisesRegex(ValueError, "changed"):
            self.link.start(self.path, signature, lambda: True)
        self.assertFalse(self.wire.commands)

    def test_altered_airspeed(self):
        signature = self.prepare()
        self.wire.speeds["FW_AIRSPD_TRIM"] = 16.
        with self.assertRaisesRegex(ValueError, "changed"):
            self.link.start(self.path, signature, lambda: True)
        self.assertFalse(self.wire.commands)

    def test_altered_map(self):
        signature = self.prepare()
        self.path.write_text(self.path.read_text().replace("50", "70"))
        with self.assertRaisesRegex(ValueError, "changed"):
            self.link.start(self.path, signature, lambda: True)
        self.assertFalse(self.wire.commands)

    def test_camera_offline(self):
        with self.assertRaisesRegex(ValueError, "camera"):
            self.link.start(self.path, self.prepare(), lambda: False)
        self.assertFalse(self.wire.commands)

    def test_no_retry_after_denial(self):
        signature = self.prepare()
        self.wire.result = c.MAV_RESULT_DENIED
        for _ in range(2):
            with self.assertRaises(ValueError):
                self.link.start(self.path, signature, lambda: True)
        self.assertFalse(self.link.launched)
        self.assertEqual(len(self.wire.commands), 1)

    def test_ack_alone_cannot_confirm_mission(self):
        self.wire.mode_reply = False
        with self.assertRaisesRegex(TimeoutError, "HEARTBEAT"):
            self.link.start(self.path, self.prepare(), lambda: True)
        self.assertFalse(self.link.launched)
        self.assertEqual(len(self.wire.commands), 1)

    def test_ack_for_another_component_ignored(self):
        self.wire.ack_component = 189
        with self.assertRaisesRegex(TimeoutError, "COMMAND_ACK"):
            self.link.start(self.path, self.prepare(), lambda: True)
        self.assertFalse(self.link.launched)
        self.assertEqual(len(self.wire.commands), 1)

    def test_wrong_vehicle_locks_link(self):
        self.wire.encoder.srcSystem = 14
        with self.assertRaisesRegex(ValueError, "autopilot"):
            self.status()
        self.assertTrue(self.link.locked)
        with self.assertRaises(InterruptedError):
            self.link.pump()
        self.assertFalse(self.wire.sent)

    def test_stale_status(self):
        signature = self.prepare()
        self.wire.now += 3
        with self.assertRaisesRegex(ValueError, "stale"):
            self.link.start(self.path, signature, lambda: True)
        self.assertFalse(self.wire.commands)

    def test_stale_attitude(self):
        self.airborne()
        self.wire.now += .7
        with self.assertRaisesRegex(ValueError, "ATTITUDE"):
            self.link.airspeed(13.)
        self.assertFalse(self.link.pacing)
        self.assertEqual(len(self.wire.commands), 1)

    def test_pilot_takeover(self):
        self.airborne()
        self.wire.main, self.wire.sub = 1, 0
        self.status(airborne=True, seq=2)
        self.assertFalse(self.link.pacing or self.link.launched)
        with self.assertRaises(ValueError):
            self.link.airspeed(13.)
        with self.assertRaises(ValueError):
            self.link.return_home()
        self.assertEqual(len(self.wire.commands), 1)

    def test_bank_stops_pacing(self):
        self.airborne()
        self.status(airborne=True, seq=2, roll=.5)
        with self.assertRaises(ValueError):
            self.link.airspeed(13.)
        self.assertFalse(self.link.pacing)
        self.assertEqual(len(self.wire.commands), 1)

    def test_speed_denial_stops_pacing(self):
        self.airborne()
        self.wire.result = c.MAV_RESULT_DENIED
        with self.assertRaisesRegex(ValueError, "rejected"):
            self.link.airspeed(13.)
        self.assertFalse(self.link.pacing)
        self.assertEqual(len(self.wire.commands), 2)


if __name__ == "__main__":
    unittest.main()
