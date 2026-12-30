"""Synthetic cross-track observations and full scripted hand recovery."""
import json
import struct
import sys
from types import SimpleNamespace as NS
import unittest

from pymavlink.dialects.v20 import common as c

if __package__:
    from .approach_watch import ApproachWatch
    from . import test_hand_launch as launch, test_runway_session as runway, test_field_plan as field
else:
    from approach_watch import ApproachWatch
    import test_hand_launch as launch, test_runway_session as runway, test_field_plan as field


def position(north,east,alt,stamp=100):
    lat,lon,_ = field.coordinate(north,east,alt)
    return NS(lat=round(lat*1e7),lon=round(lon*1e7),alt=round(alt*1000),time_boot_ms=stamp)


class WatchTests(unittest.TestCase):
    def setUp(self):
        self.watch = ApproachWatch()
        self.plan = NS(land=field.coordinate(-250,200,55),margin_m=3.,
                       approach_deg=90.,approach_m=480.,approach=field.coordinate(-305,-280,75))
        self.seen = dict(GLOBAL_POSITION_INT=(11.,23,position(-50,0,66)),
                         MISSION_CURRENT=(11.,22,NS(seq=4)),
                         EXTENDED_SYS_STATE=(11.,21,NS(landed_state=c.MAV_LANDED_STATE_IN_AIR)))
        self.pilot = NS(link=NS(seen=self.seen),hand=True,returning=True,pending=None,disarmed=False,
                        phase="RECOVERY",recovery_counter=20,plan=self.plan,
                        params=field.params(),site=field.site())

    def test_signed_lateral_error_along_eastward_tangent_and_latch(self):
        event = self.watch.observe(self.pilot,11.)
        self.assertAlmostEqual(event["cross_track_m"],-200,delta=.1)
        self.assertAlmostEqual(event["along_track_m"],-200,delta=.1)
        self.assertEqual(event["limit_m"],12.)
        self.assertIsNone(self.watch.observe(self.pilot,11.))
        for i,north in enumerate((-510,-250)):
            self.seen["GLOBAL_POSITION_INT"] = (11.,24+i,position(north,100,60,101+i))
            self.assertIsNone(self.watch.observe(self.pilot,11.1))
        self.assertEqual(self.watch.samples,3)
        self.assertAlmostEqual(self.watch.peak,260,delta=.1)
        self.assertIn("APPROACH DEVIATION",self.watch.message("Landed",finished=True))

    def test_no_alarm_on_orbit_return_stale_or_post_landing_data(self):
        for key,bad in (("returning",False),("phase","ENTERING"),("pending",20),("hand",None),
                        ("disarmed",True),("recovery_counter",21)):
            value = getattr(self.pilot,key)
            setattr(self.pilot,key,bad)
            self.assertIsNone(self.watch.observe(self.pilot,11.))
            setattr(self.pilot,key,value)
        self.assertIsNone(self.watch.observe(self.pilot,11.6))
        for kind,bad in (("MISSION_CURRENT",NS(seq=3)),
                         ("EXTENDED_SYS_STATE",NS(landed_state=c.MAV_LANDED_STATE_ON_GROUND)),
                         ("GLOBAL_POSITION_INT",position(-305,-280,74.9)),
                         ("GLOBAL_POSITION_INT",position(-50,-390,60)),
                         ("GLOBAL_POSITION_INT",position(-50,400,60))):
            saved = self.seen[kind]
            self.seen[kind] = (11.,40,bad)
            self.assertIsNone(self.watch.observe(self.pilot,11.))
            self.seen[kind] = saved
        self.assertEqual(self.watch.summary()["status"],"unobserved")

    def test_missing_optional_records_and_malformed_position_leave_landing_alone(self):
        self.assertIsNone(self.watch.observe(NS(),11.))
        self.seen["GLOBAL_POSITION_INT"][2].lat = 0
        self.assertIsNone(self.watch.observe(self.pilot,11.))
        del self.seen["MISSION_CURRENT"]
        self.assertIsNone(self.watch.observe(self.pilot,11.))
        self.assertIn("unobserved",self.watch.message("At patch",finished=True))

    def test_possible_overshoot_is_reviewed_even_when_ground_report_lags(self):
        self.seen["GLOBAL_POSITION_INT"] = (11.,24,position(-250,211,55.6))
        self.assertIsNone(self.watch.observe(self.pilot,11.))
        info=self.watch.summary()
        self.assertFalse(info["touchdown_verified"])
        self.assertAlmostEqual(info["past_target_before_ground_report"]["along_track_m"],11.,delta=.1)
        self.assertIn("Review touchdown",self.watch.message("Landed",finished=True))
        self.assertIsNone(self.watch.alert)

    def test_on_axis_sample(self):
        self.seen["GLOBAL_POSITION_INT"] = (11.,24,position(-250,100,60))
        self.assertIsNone(self.watch.observe(self.pilot,11.))
        self.assertEqual(self.watch.summary()["status"],"sampled")
        self.assertLess(self.watch.peak,.1)


class OffAxis(launch.ThrowAircraft):
    def extended(self,message,payload):
        if self.recovery and message.get_type()=="MISSION_CURRENT":
            payload = struct.pack("<H",4)+payload[2:]
        super().extended(message,payload)

    def emit(self,packet):
        if 1<=self.recovery<6 and packet.get_type()=="GLOBAL_POSITION_INT":
            gps = position(-50 if self.recovery in (2,3) else -250,0,65)
            packet.lat,packet.lon,packet.alt = gps.lat,gps.lon,gps.alt
        super().emit(packet)


@unittest.skipUnless(sys.platform.startswith("linux"),"Linux companion socket")
class ConfirmedStop(runway.Scenario,unittest.TestCase):
    profile=staticmethod(field.site)
    mission=staticmethod(field.document)
    aircraft=OffAxis

    def test_patch_confirmation_does_not_clear_deviation_or_issue_extra_requests(self):
        history = []
        self.step = lambda:history.append(self.job.status)
        self.assertEqual(self.fly(),[300,176,20],self.job.status)
        self.assertTrue(any("APPROACH DEVIATION" in s for s in history))
        self.assertIn("APPROACH DEVIATION",self.job.status)
        self.assertIn("Landing patch arrival and disarm confirmed",self.job.status)
        log = [json.loads(row) for row in self.log.read_text().splitlines()]
        warning, = [r for r in log if "approach_alert" in r]
        self.assertNotIn("phase",warning)
        self.assertAlmostEqual(warning["approach_alert"]["cross_track_m"],-200,delta=.1)
        self.assertEqual(log[-2]["phase"],"LANDED AND DISARMED")
        self.assertEqual(log[-2]["approach_review"]["status"],"deviation")


if __name__=="__main__":
    unittest.main()
