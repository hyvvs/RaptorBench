"""MAVLink bytes and local mode socket, without PX4 or a physical aircraft."""
from dataclasses import replace
import json
import sys
import unittest
from unittest.mock import patch

if __package__:
    from . import route_recovery, test_hand_launch as hand, test_runway_session as runway
else:
    import route_recovery, test_hand_launch as hand, test_runway_session as runway


def partial():
    # Keep supported sectors to the rear, with no close measured returns.
    return [xyz for xyz in runway.ring() if xyz[0] < 0.]


def interrupt(case, points):
    cloud = runway.fixture(points)
    def step():
        if case.job.can_finish.is_set():
            case.wire.cloud = cloud
    case.step = step


@unittest.skipUnless(sys.platform.startswith("linux"), "Linux companion socket")
class Recovery(runway.Scenario, unittest.TestCase):
    def test_return_once_when_active(self):
        interrupt(self, partial())
        self.assertEqual(self.fly(), [300,176,20], self.job.status)
        self.assertIn("No local route during survey", self.job.status)
        events = [json.loads(row) for row in self.log.read_text().splitlines()]
        self.assertEqual([e["phase"] for e in events if "phase" in e][-3:],
                         ["RETURN REQUESTED","RETURN CONFIRMED","LANDED AND DISARMED"])
        rejected = next(i for i,e in enumerate(events) if "rejected" in e)
        self.assertFalse(any("command" in e for e in events[rejected:]))

    def test_return_from_hold_without_entering(self):
        self.wire.cloud = runway.fixture(partial())
        self.assertEqual(self.fly(), [300,20], self.job.status)
        self.assertIn("No local route at hold", self.job.status)

    def test_no_return_while_external_entry_unconfirmed(self):
        self.wire.mav_first = True
        cloud = runway.fixture(partial())
        def transition():
            if self.wire.sub == 11:
                self.wire.cloud = cloud
        self.step = transition
        self.assertEqual(self.fly(), [300,176], self.job.status)
        self.assertNotIn("RETURN REQUESTED", self.log.read_text())

    def test_contact_veto(self):
        interrupt(self, partial()+[(21.,0.,0.)])
        self.assertEqual(self.fly(), [300,176], self.job.status)
        self.assertIn("nearby Livox", self.job.status)

    def test_historical_contact_veto(self):
        self.wire.cloud = runway.fixture(runway.ring()+[(-32.,0.,0.)])
        interrupt(self, partial())
        self.assertEqual(self.fly(), [300,176], self.job.status)
        self.assertIn("Retained obstacle", self.job.status)

    def test_unknown_scan_not_clear(self):
        interrupt(self, [])
        self.assertEqual(self.fly(), [300,176], self.job.status)

    def test_visual_uncertainty(self):
        interrupt(self, partial())
        original = self.job.camera.snapshot
        self.job.camera.snapshot = lambda: (replace(original(), state="ambiguous")
                                            if self.job.can_finish.is_set() else original())
        self.assertEqual(self.fly(), [300,176], self.job.status)
        self.assertIn("bird observation", self.job.status)

    def test_track_conflicts_with_return_turn(self):
        interrupt(self, partial())
        w = self.wire
        self.job.camera.snapshot = lambda: runway.camera(w.tick,(60.,0.,0.),w.now)
        self.assertEqual(self.fly(), [300,176], self.job.status)
        self.assertIn("Bird separation conflicts", self.job.status)

    def test_lost_track_still_blocks_return(self):
        interrupt(self, partial())
        w = self.wire
        self.job.camera.snapshot = lambda: runway.camera(
            w.tick,None if self.job.can_finish.is_set() else (60.,0.,0.),w.now)
        self.assertEqual(self.fly(), [300,176], self.job.status)
        self.assertIn("bird observation", self.job.status)

    def interrupt_after_screen(self, fn):
        interrupt(self, partial())
        screen = route_recovery.screen
        def guarded(*args):
            screen(*args)
            fn()
        with patch.object(route_recovery, "screen", side_effect=guarded) as checked:
            self.assertEqual(self.fly(), [300,176], self.job.status)
            checked.assert_called_once()

    def test_override_during_handover(self):
        self.interrupt_after_screen(lambda: self.wire.peer.send(b"STOP pilot takeover"))
        self.assertIn("pilot takeover", self.job.status)

    def test_mavlink_takeover_during_handover(self):
        def override():
            self.wire.main,self.wire.sub = 3,0
            self.wire.heartbeat()
        self.interrupt_after_screen(override)
        self.assertNotIn("RETURN REQUESTED", self.log.read_text())

    def test_new_scan_during_handover(self):
        self.interrupt_after_screen(lambda: setattr(self.wire,"cloud",replace(self.wire.cloud)))
        self.assertIn("Evidence changed", self.job.status)

    def test_new_bird_during_handover(self):
        w = self.wire
        self.interrupt_after_screen(lambda: setattr(
            self.job.camera,"snapshot",lambda: runway.camera(w.tick+1,(21.,0.,0.),w.now)))
        self.assertIn("Evidence changed", self.job.status)

    def test_cancel_during_handover(self):
        self.interrupt_after_screen(self.job.stop)
        self.assertIn("stopped", self.job.status)

    def test_expired_bridge_during_handover(self):
        self.interrupt_after_screen(lambda: setattr(self.wire,"now",self.wire.now+.26))
        self.assertIn("timeout", self.job.status)

    def test_no_retry_of_denied_recovery(self):
        interrupt(self, partial())
        original = self.step
        def deny():
            original()
            if self.job.can_finish.is_set():
                self.wire.result = runway.c.MAV_RESULT_DENIED
        self.step = deny
        self.assertEqual(self.fly(), [300,176,20], self.job.status)
        self.assertIn("rejected", self.job.status)


@unittest.skipUnless(sys.platform.startswith("linux"), "Linux companion socket")
class HandRecovery(runway.Scenario, unittest.TestCase):
    profile = staticmethod(hand.field.site)
    mission = staticmethod(hand.field.document)
    aircraft = hand.ThrowAircraft

    def test_return_to_patch(self):
        interrupt(self, partial())
        self.assertEqual(self.fly(), [300,176,20], self.job.status)
        self.assertIn("Landing patch arrival and disarm confirmed",self.job.status)
        self.assertIn("No local route during survey", self.job.status)
