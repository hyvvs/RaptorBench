"""MAVLink 2 telemetry guard tests with an in-memory wire, no device access."""
from dataclasses import FrozenInstanceError
import json
from pathlib import Path
import socket
from tempfile import TemporaryDirectory
from threading import Event
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

if __package__:
    from . import flight_input as fi
    from . import px4_bridge
    from .test_area_guard import Mixed, plan, c
else:
    import flight_input as fi
    import px4_bridge
    from test_area_guard import Mixed, plan, c


class PilotTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / "study.plan"
        self.path.write_text(json.dumps(plan()))
        self.limits = SimpleNamespace(
            min_eas=12., cruise_eas=15., max_eas=22., max_ground=30., min_battery_pct=25.,
            low_amsl=140., high_amsl=300., margin_m=12., max_bank_deg=35., max_climb=5.)
        self.wire = Mixed()
        self.cancel = Event()
        self.pilot = fi.PilotLink(self.wire, 13, self.cancel, self.path, self.limits)
        self.sensor_mask = (c.MAV_SYS_STATUS_SENSOR_GPS | c.MAV_SYS_STATUS_SENSOR_DIFFERENTIAL_PRESSURE
                            | c.MAV_SYS_STATUS_SENSOR_RC_RECEIVER | c.MAV_SYS_STATUS_GEOFENCE
                            | c.MAV_SYS_STATUS_SENSOR_BATTERY)

    def tearDown(self):
        self.assertEqual(self.wire.commands, [])

    def status(self, pct=95, unhealthy=0):
        m = self.sensor_mask
        self.wire.emit(c.MAVLink_sys_status_message(
            m, m, m & ~unhealthy, 0, 12000, 0, pct, 0, 0, 0, 0, 0, 0))

    def battery(self, pct=95, fault=0):
        self.wire.emit(c.MAVLink_battery_status_message(
            0, 1, 1, 2100, [4000]*3 + [65535]*7, 1000, 100, -1, pct,
            charge_state=c.MAV_BATTERY_CHARGE_STATE_OK, fault_bitmask=fault))

    def position(self, stamp, lat=10000000):
        self.wire.emit(c.MAVLink_global_position_int_message(
            stamp, lat, 20000000, 180000, 70000, 1200, 900, -20, 0))

    def hud(self, eas=15.):
        self.wire.emit(c.MAVLink_vfr_hud_message(eas, 15, 0, 32, 180., .2))

    def attitude(self, stamp, roll=0.):
        self.wire.emit(c.MAVLink_attitude_message(stamp, roll, 0., .1, 0., 0., 0.))

    def heartbeat(self, main, sub=0):
        self.wire.main, self.wire.sub = main, sub
        self.wire.heartbeat()

    def telemetry(self, airborne, main=3, sub=0):
        self.wire.armed = airborne
        self.heartbeat(main, sub)
        self.wire.emit(c.MAVLink_extended_sys_state_message(0, 2 if airborne else 1))
        self.status()
        self.battery()
        stamp = 1050 if airborne else 1000
        self.position(stamp)
        self.attitude(stamp)
        self.hud()
        self.pilot.pump()

    def inspect(self):
        self.telemetry(False)
        self.assertIn("verified", self.pilot.inspect())

    def prepare(self):
        self.inspect()
        self.telemetry(True)
        self.pilot.prepare()

    def activate(self):
        self.prepare()
        self.pilot.snapshot(23, False)
        self.pilot.snapshot(23, True)
        self.heartbeat(4, 11)
        self.pilot.check(23, True)

    def test_speed_trip_identifies_measurement_and_limit(self):
        def check(eas, ground, climb):
            self.pilot._validate_packet(c.MAVLink_vfr_hud_message(eas,ground,0,32,180.,climb),True)
        check(12.,30.,-5.)
        check(22.,30.,5.)
        for measurement,problem in (
                ((11.999,15.,0.),"Airspeed 11.999.*12 to 22"),
                ((float('nan'),15.,0.),"Airspeed nan"),
                ((13.,0.,0.),"Ground speed 0.000.*30"),
                ((13.,31.,0.),"Ground speed 31.000.*30"),
                ((13.,10.,-5.3),"Vertical speed -5.300.*5")):
            with self.subTest(measurement=measurement),self.assertRaisesRegex(ValueError,problem):
                check(*measurement)

    def test_reads_fence_without_mission_and_returns_pose(self):
        self.activate()
        self.assertNotIn("MISSION_CURRENT", self.pilot.link.seen)
        p = self.pilot.check(23, True)
        self.assertEqual((p.east_mps, p.north_mps, p.climb, p.alt, p.eas), (9., 12., .2, 180., 15.))
        self.assertAlmostEqual(p.yaw, .1)
        self.assertEqual((p.east, p.north), self.pilot.area._project((1., 2.), "Aircraft"))
        with self.assertRaises(FrozenInstanceError):
            p.alt = 0.
        self.assertEqual([msg.param_id for msg in self.wire.sent], list(fi.survey_link.PARAMS)*2)
        requests = [m for m in self.wire.fence.sent if m.get_type() == "MISSION_REQUEST_LIST"]
        self.assertEqual(len(requests), 2)
        self.assertTrue(all(m.mission_type == c.MAV_MISSION_TYPE_FENCE for m in requests))

    def test_all_writes_except_readback_blocked(self):
        for packet in [c.MAVLink_mission_request_list_message(13, 1),
                       c.MAVLink_param_set_message(13, 1, b"FW_AIRSPD_MIN", 8., c.MAV_PARAM_TYPE_REAL32),
                       c.MAVLink_command_long_message(13, 1, 400, 0, 1., 0., 0., 0., 0., 0., 0.)]:
            with self.assertRaises(ValueError):
                self.pilot.link._send(packet)
        self.assertFalse(self.wire.sent)

    def test_already_in_mission_is_allowed(self):
        self.inspect()
        self.telemetry(True, 4, 4)
        self.pilot.prepare()
        self.heartbeat(4, 18)
        self.pilot.snapshot(30, True)

    def test_premature_external_mode_blocked(self):
        self.prepare()
        self.heartbeat(4, 11)
        with self.assertRaises(ValueError):
            self.pilot.snapshot(23, False)

    def test_stale_activation(self):
        self.prepare()
        self.pilot.snapshot(23, True)
        self.pilot._active_at -= 2.
        with self.assertRaises(ValueError):
            self.pilot.snapshot(23, True)

    def test_transient_override_then_return_is_latched(self):
        self.activate()
        self.heartbeat(3)
        self.heartbeat(4, 11)
        self.pilot.pump()
        for active in (True, False, True):
            with self.assertRaises(ValueError):
                self.pilot.snapshot(23, active)
        with self.assertRaises(ValueError):
            self.pilot.prepare()

    def test_mode_loss_even_without_new_heartbeat(self):
        self.activate()
        with self.assertRaises(ValueError):
            self.pilot.check(23, False)
        with self.assertRaises(ValueError):
            self.pilot.check(23, True)

    def test_unexpected_airborne_mode(self):
        self.inspect()
        self.telemetry(True, 4, 5)
        with self.assertRaises(ValueError):
            self.pilot.prepare()

    def test_missing_review(self):
        self.telemetry(True)
        with self.assertRaises(ValueError):
            self.pilot.prepare()
        with self.assertRaises(ValueError):
            self.pilot.inspect()

    def test_changed_band(self):
        self.inspect()
        self.telemetry(True)
        self.wire.speeds["FW_AIRSPD_TRIM"] = 16.
        with self.assertRaises(ValueError):
            self.pilot.prepare()

    def test_invalid_band(self):
        self.telemetry(False)
        self.wire.speeds["FW_AIRSPD_MIN"] = self.limits.min_eas
        with self.assertRaises(ValueError):
            self.pilot.inspect()

    def test_changed_fence(self):
        self.inspect()
        self.telemetry(True)
        self.wire.fence.items[0].param1 += 1.
        with self.assertRaises(ValueError):
            self.pilot.prepare()

    def test_changed_local_plan(self):
        self.activate()
        self.path.write_bytes(self.path.read_bytes() + b" ")
        with self.assertRaises(ValueError):
            self.pilot.check(23, True)

    def test_changed_action(self):
        self.inspect()
        self.telemetry(True)
        self.wire.fence.action = 2
        with self.assertRaises(ValueError):
            self.pilot.prepare()

    def test_bad_airspeed_source(self):
        self.activate()
        self.hud(float("nan"))
        self.hud()
        with self.assertRaises(ValueError):
            self.pilot.check(23, True)

    def test_transient_rc_loss(self):
        self.activate()
        self.status(unhealthy=c.MAV_SYS_STATUS_SENSOR_RC_RECEIVER)
        self.status()
        with self.assertRaises(ValueError):
            self.pilot.snapshot(23, True)

    def test_exit_and_return(self):
        self.activate()
        self.position(1100, 11000000)
        self.position(1150)
        with self.assertRaises(ValueError):
            self.pilot.check(23, True)

    def test_battery_at_reserve(self):
        self.activate()
        self.status(pct=25)
        self.status()
        with self.assertRaises(ValueError):
            self.pilot.check(23, True)

    def test_battery_fault(self):
        self.activate()
        self.battery(fault=1)
        self.battery()
        with self.assertRaises(ValueError):
            self.pilot.check(23, True)

    def test_battery_sensor_unavailable(self):
        self.sensor_mask &= ~c.MAV_SYS_STATUS_SENSOR_BATTERY
        self.telemetry(False)
        with self.assertRaisesRegex(ValueError, "Battery"):
            self.pilot.inspect()

    def test_battery_stream_required(self):
        self.telemetry(False)
        self.pilot.link.seen.pop("BATTERY_STATUS")
        with self.assertRaisesRegex(ValueError, "BATTERY_STATUS"):
            self.pilot.inspect()

    def test_no_fence_flag_and_no_source(self):
        self.sensor_mask &= ~c.MAV_SYS_STATUS_GEOFENCE
        self.telemetry(False)
        with self.assertRaisesRegex(ValueError, "geofence"):
            self.pilot.inspect()

    def test_px4_117_fence_clear_and_interruption(self):
        self.sensor_mask &= ~c.MAV_SYS_STATUS_GEOFENCE
        clear = True
        self.pilot = fi.PilotLink(self.wire, 13, self.cancel, self.path, self.limits,
                                  fence_health=lambda: clear)
        self.activate()
        clear = False
        with self.assertRaisesRegex(ValueError, "geofence"):
            self.pilot.check(23, True)
        clear = True
        with self.assertRaises(ValueError):
            self.pilot.check(23, True)

    @unittest.skipUnless(hasattr(socket, "SOCK_SEQPACKET"), "Linux bridge transport")
    def test_external_mode_with_serial_and_bridge_timing(self):
        # Local scripted peer and fragmented MAVLink2 frames. No motor or
        # network access. The bridge reports activation first, then a later
        # autopilot heartbeat confirms the mode while telemetry continues.
        sock, peer = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.addCleanup(peer.close)
        channel = px4_bridge.Channel(sock)
        self.addCleanup(channel.close)
        self.sensor_mask &= ~c.MAV_SYS_STATUS_GEOFENCE
        self.pilot = fi.PilotLink(self.wire, 13, self.cancel, self.path, self.limits,
                                  fence_health=channel.fence_health)
        peer.send(b"PRIMING 23 1")
        self.prepare()
        self.pilot.snapshot(channel.mode_id, channel.active)
        channel.seq = 1  # as if the controller had primed the bridge
        peer.send(b"READY 23 1")
        channel.poll()
        self.assertFalse(channel.active)
        peer.send(b"ACTIVE 23 1")
        channel.poll()
        self.assertTrue(channel.active)
        old = self.pilot.check(channel.mode_id, channel.active)
        self.heartbeat(4, 11)
        self.position(1100, 10000054)
        self.attitude(1100, .1)
        self.hud(16.)
        new = self.pilot.check(channel.mode_id, channel.active)
        self.assertGreater(new.north, old.north)
        self.assertGreater(new.stamp, old.stamp)
        self.assertAlmostEqual(new.roll, .1)
        self.assertEqual(new.eas, 16.)
        self.assertTrue(self.pilot._confirmed)
        peer.send(b"STOP deactivated")
        with self.assertRaises(ValueError):
            self.pilot.check(channel.mode_id, channel.active)

    def test_independent_status_cannot_override_reported_fault(self):
        self.pilot = fi.PilotLink(self.wire, 13, self.cancel, self.path, self.limits,
                                  fence_health=lambda: True)
        self.activate()
        self.status(unhealthy=c.MAV_SYS_STATUS_GEOFENCE)
        with self.assertRaisesRegex(ValueError, "geofence"):
            self.pilot.check(23, True)

    def test_independent_status_required_if_configured(self):
        self.pilot = fi.PilotLink(self.wire, 13, self.cancel, self.path, self.limits,
                                  fence_health=lambda: None)
        self.telemetry(False)
        with self.assertRaisesRegex(ValueError, "geofence"):
            self.pilot.inspect()

    def test_stale_packet(self):
        self.activate()
        with patch.object(time, "monotonic", return_value=time.monotonic() + .4):
            with self.assertRaises(ValueError):
                self.pilot.check(23, True)

    def test_unpaired_position_waits_for_matching_attitude(self):
        self.activate()
        self.position(1280)
        self.pilot.pump()
        original=self.pilot.pump
        def second_half():
            self.attitude(1280,.15)
            original()
        with patch.object(self.pilot,'pump',side_effect=second_half):
            pose=self.pilot.snapshot(23,True)
        self.assertAlmostEqual(pose.roll,.15)

    def test_missing_partner_still_stops(self):
        self.activate()
        self.position(1280)
        with self.assertRaisesRegex(ValueError,'times disagree'):
            self.pilot.snapshot(23,True)

    def test_unpaired_position_cannot_mask_a_veto(self):
        self.activate()
        self.position(1280)
        self.pilot.pump()
        original=self.pilot.pump
        def bad_burst():
            self.hud(99.)
            self.hud()
            self.attitude(1280,.15)
            original()
        with patch.object(self.pilot,'pump',side_effect=bad_burst),self.assertRaisesRegex(ValueError,'Airspeed'):
            self.pilot.snapshot(23,True)

    def test_attitude_clock_stopped(self):
        self.activate()
        self.attitude(1050)
        with self.assertRaises(ValueError):
            self.pilot.check(23, True)

    def test_new_speed_during_proof_is_revalidated(self):
        self.activate()
        snapshot=self.pilot.snapshot
        calls=[]
        def race(*args):
            pose=snapshot(*args)
            calls.append(pose.eas)
            if len(calls)==1:
                self.hud(16.)
            return pose
        with patch.object(self.pilot,"snapshot",race):
            latest=self.pilot.check(23,True)
        self.assertEqual(calls,[15.,16.])
        self.assertEqual(latest.eas,16.)

    def test_cancel_during_final_telemetry_check(self):
        self.activate()
        def stopped():
            self.cancel.set()
            return False
        with patch.object(self.pilot,"_waiting",side_effect=[False,False]) as waiting:
            snapshot=self.pilot.snapshot
            def race(*args):
                pose=snapshot(*args)
                waiting.side_effect=stopped
                return pose
            with patch.object(self.pilot,"snapshot",race),self.assertRaisesRegex(ValueError,"stopped"):
                self.pilot.check(23,True)

    def test_slow_review_cannot_publish_stale_evidence(self):
        self.activate()
        now=time.monotonic()
        def slow():
            nonlocal now
            now+=.021
        with patch.object(time,"monotonic",lambda:now),self.assertRaisesRegex(
                ValueError,"did not settle.*21.00 ms of 20 ms.*1 reviews, 0 superseded"):
            self.pilot._settle(slow)
        with self.assertRaisesRegex(ValueError,"did not settle"):
            self.pilot.check(23,True)

    def test_settle_counts_superseded_reviews_without_retrying_a_write(self):
        self.activate()
        with patch.object(time,"monotonic",return_value=time.monotonic()),self.assertRaisesRegex(
                ValueError,"No transmission.*7 packets, 7 drains, 8 reviews, 8 superseded"):
            self.pilot._settle(self.hud)

    def test_partial_frame(self):
        self.activate()
        self.status()
        del self.wire.inbox[-2:]
        with self.assertRaises(ValueError):
            self.pilot.check(23, True)

    def test_fragment_finishes_on_next_serial_read(self):
        self.activate()
        self.status()
        tail = self.wire.inbox[-2:]
        del self.wire.inbox[-2:]
        self.pilot.pump()
        self.assertTrue(self.pilot.link.codec.buf_len())
        read = self.wire.read
        def finish(size):
            self.wire.read = read
            self.wire.inbox.extend(tail)
            return read(size)
        self.wire.read = finish
        self.pilot.check(23, True)
        self.assertFalse(self.pilot.link.codec.buf_len())

    def test_cancel(self):
        self.activate()
        self.cancel.set()
        with self.assertRaises(ValueError):
            self.pilot.check(23, True)


if __name__ == "__main__":
    unittest.main()
