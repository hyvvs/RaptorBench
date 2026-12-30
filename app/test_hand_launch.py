"""Simulated hand launch and belly recovery. No real equipment or flight."""
from dataclasses import replace
import json
import struct
import sys
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from pymavlink.dialects.v20 import common as c

if __package__:
    from . import hand_launch, test_field_plan as field, test_runway_session as runway
    from .test_launch_event import frame, Packet
else:
    import hand_launch, test_field_plan as field, test_runway_session as runway
    from test_launch_event import frame, Packet


def parameters():
    site = field.site()
    return dict(field.params(),FW_LAUN_DETCN_ON=1,COM_THROW_EN=0,FW_THR_IDLE=0.,FW_THR_MIN=0.,
                FW_LAUN_AC_THLD=site.trigger_mps2,FW_LAUN_AC_T=site.trigger_s,
                FW_LAUN_MOT_DEL=site.motor_delay_s,COM_DISARM_PRFLT=site.preflight_disarm_s,
                COM_SPOOLUP_TIME=1.)


class ThrowAircraft(runway.Aircraft):
    def __init__(self,peer):
        super().__init__(peer)
        self.items=field.wire(field.document())
        self.params.update(parameters())
        self.release_tick = 25
        self.launch_ticks = 0
        self.patch = (-250,210,55.)
        self.detect_delay = True
        self.events = True
        self.stop_speed = 0

    def advance(self):
        if self.sub == 4:
            self.launch_ticks += 1
            if self.launch_ticks < self.release_tick:
                self.roll = 0
            if self.events:
                if self.launch_ticks == 2:
                    self.inbox.extend(frame(system=13,boot=(self.tick+1)*100,seq=65535))
                if self.launch_ticks == self.release_tick:
                    name = ("launch_detection_wait_for_throttle" if self.detect_delay else
                            "launch_detection_no_motor_delay")
                    args = struct.pack("<f",field.site().motor_delay_s) if self.detect_delay else b""
                    self.inbox.extend(frame(name=name,system=13,boot=(self.tick+1)*100,seq=0,args=args))
                if self.launch_ticks == self.release_tick+7:
                    self.inbox.extend(frame(name="launch_detection_enable_motors",system=13,
                                            boot=(self.tick+1)*100,seq=2))
        super().advance()

    def emit(self,packet):
        if self.recovery >= 6 and packet.get_type()=="GLOBAL_POSITION_INT":
            lat,lon,alt = field.coordinate(*self.patch)
            packet.lat,packet.lon = round(lat*1e7),round(lon*1e7)
            packet.alt,packet.relative_alt = round(alt*1000),round((alt-50.)*1000)
            packet.vx = self.stop_speed
        if packet.get_type()=="EXTENDED_SYS_STATE" and self.sub == 4 and 1 < self.roll < 4:
            packet.landed_state = c.MAV_LANDED_STATE_TAKEOFF
        super().emit(packet)


@unittest.skipUnless(sys.platform.startswith("linux"),"Linux companion socket")
class FieldFlight(runway.Scenario,unittest.TestCase):
    profile=staticmethod(field.site)
    mission=staticmethod(field.document)
    aircraft=ThrowAircraft

    def test_hand_launch_to_independent_patch(self):
        history = []
        self.step = lambda:history.append(self.job.status)
        self.assertEqual(self.fly(),[300,176,20],self.job.status)
        self.assertIn("Landing patch arrival and disarm confirmed",self.job.status)
        self.assertTrue(any("detector reported running" in s for s in history))
        self.assertFalse(any("runway" in s.lower() for s in history))
        rows = list(map(json.loads,self.log.read_text().splitlines()))
        self.assertEqual(rows[1]["phase"],"HAND LAUNCH REVIEW")
        self.assertEqual([r["detector"] for r in rows if "detector" in r],
                         ["waiting","detected","enabled"])
        self.assertEqual(rows[-2]["phase"],"LANDED AND DISARMED")
        self.assertEqual(rows[-2]["altitude_amsl_m"],55.)
        self.assertGreaterEqual(self.wire.recovery,18)

    def test_scoped_glide_reads_controller_and_preserves_return_commands(self):
        self.job.automatic=replace(self.job.automatic,terrain_glide=True)
        gains=dict(FW_T_HRATE_FF=.3,FW_T_ALT_TC=5.,FW_LND_THRTC_SC=.2,
                   FW_LND_FL_TIME=.5,FW_LND_FLALT=.5,FW_LND_FL_SINK=.25,FW_T_SPDWEIGHT=.4)
        self.wire.params.update(FW_LND_USETER=2,**gains)
        self.assertEqual(self.fly(),[300,176,20],self.job.status)
        record=json.loads(self.log.read_text().splitlines()[1])
        self.assertIs(record['site']['terrain_glide'],True)
        for key,value in gains.items():
            self.assertAlmostEqual(record['px4_parameters'][key],value)
        self.assertIn('Terrain-relative glide',record['plan']['report'])

    def test_no_launch_on_unreviewed_terrain_setting(self):
        self.wire.params["FW_LND_USETER"]=2
        self.assertEqual(self.fly(),[])
        self.assertIn("FW_LND_USETER",self.job.status)

    def test_pilot_takeover_during_wait(self):
        def step():
            if self.wire.launch_ticks==5:
                self.wire.main,self.wire.sub = 3,0
        self.step=step
        self.assertEqual(self.fly(),[300],self.job.status)
        self.assertIn("Pilot",self.job.status)

    def test_wrong_trigger(self):
        self.wire.params["FW_LAUN_AC_THLD"]+=.1
        self.assertEqual(self.fly(),[])
        self.assertIn("FW_LAUN_AC_THLD",self.job.status)

    def test_no_runway_fallback(self):
        self.wire.params["RWTO_TKOFF"]=1
        self.assertEqual(self.fly(),[])
        self.assertIn("RWTO_TKOFF",self.job.status)

    def test_no_wheel_clamp(self):
        self.wire.params["FW_LND_TD_TIME"]=1.
        self.assertEqual(self.fly(),[])
        self.assertIn("FW_LND_TD_TIME",self.job.status)

    def test_positive_idle(self):
        self.wire.params["FW_THR_IDLE"]=.1
        self.assertEqual(self.fly(),[])
        self.assertIn("FW_THR_IDLE",self.job.status)

    def test_no_throw_disarms(self):
        self.wire.release_tick=500
        def step():
            if self.wire.launch_ticks >=130:
                self.wire.armed=False
        self.step=step
        self.assertEqual(self.fly(),[300],self.job.status)
        self.assertIn("disarmed before confirmed flight",self.job.status)
        self.assertNotIn("LANDED AND DISARMED",self.log.read_text())

    def test_no_throw_no_disarm(self):
        self.wire.release_tick=500
        self.assertEqual(self.fly(),[300],self.job.status)
        self.assertIn("No confirmed takeoff or disarm",self.job.status)

    def test_no_automatic_disarm_command_on_failed_detection(self):
        self.wire.detect_delay=False
        self.assertEqual(self.fly(),[300],self.job.status)
        self.assertIn("without motor delay",self.job.status)

    def test_event_loss_does_not_imply_detector_readiness(self):
        history=[]
        self.step=lambda:history.append(self.job.status)
        self.wire.events=False
        self.assertEqual(self.fly(),[300,176,20],self.job.status)
        self.assertFalse(any("detector reported running" in s for s in history))
        self.assertTrue(any("Detector status unconfirmed" in s for s in history))

    def test_parameter_changed_after_check(self):
        def change():
            if self.wire.tick==20:
                self.wire.emit(c.MAVLink_param_value_message(
                    b"FW_LAUN_MOT_DEL",0.,c.MAV_PARAM_TYPE_REAL32,50,0))
        self.step=change
        self.assertEqual(self.fly(),[],self.job.status)
        self.assertIn("settings changed",self.job.status)

    def test_stop_at_launch_point_is_not_recovery(self):
        self.wire.patch=(0.,0.,50.)
        self.assertEqual(self.fly(),[300,176,20],self.job.status)
        self.assertIn("outside",self.job.status)

    def test_disarmed_still_sliding(self):
        self.job.automatic=replace(field.site(),recovery_timeout_s=8.)
        self.wire.stop_speed=90
        self.assertEqual(self.fly(),[300,176,20],self.job.status)
        self.assertNotIn("LANDED AND DISARMED",self.log.read_text())
        self.assertIn("unconfirmed",self.job.status)

    def test_detection_is_not_proof_of_flight(self):
        def step():
            if self.wire.launch_ticks >= self.wire.release_tick:
                self.wire.roll=0
        self.step=step
        self.assertEqual(self.fly(),[300],self.job.status)
        self.assertIn("No confirmed takeoff or disarm",self.job.status)


class HandSettings(unittest.TestCase):
    def test_exact_floats_and_guards(self):
        profile=field.site()
        self.assertEqual(hand_launch.verify_parameters(profile,parameters()),13.)
        for k,v in (("COM_THROW_EN",1),("COM_DISARM_PRFLT",0.),("COM_SPOOLUP_TIME",float("nan")),
                    ("FW_LAUN_AC_THLD",False),("FW_LAUN_AC_T",0.),("FW_LAUN_DETCN_ON",0),
                    ("FW_THR_MIN",.01),("FW_LAUN_MOT_DEL",0.)):
            with self.subTest(field=k),self.assertRaises(ValueError):
                hand_launch.verify_parameters(profile,parameters()|{k:v})

    def test_no_instant_or_interrupted_stop(self):
        monitor=hand_launch.Monitor(field.site())
        def stopped(t,stamp,vx=0):
            with patch.object(time,"monotonic",lambda:t):
                return monitor.check_stopped(SimpleNamespace(time_boot_ms=stamp,vx=vx,vy=0,vz=0))
        self.assertFalse(stopped(1.,100))
        self.assertFalse(stopped(1.,400))
        self.assertFalse(stopped(1.,800))
        self.assertFalse(stopped(1.,1100))
        self.assertFalse(stopped(1.1,1200,75))
        self.assertFalse(stopped(2.,2100))
        self.assertFalse(stopped(2.5,2600))
        self.assertTrue(stopped(3.,3100))
        self.assertFalse(stopped(4.,4100))

    def test_unexpected_reported_motor_delay(self):
        watch=hand_launch.Monitor(field.site())
        watch.configure(parameters())
        watch.start(SimpleNamespace(time_boot_ms=2500))
        changed=frame(boot=2530,seq=3,name="launch_detection_wait_for_throttle",
                      args=struct.pack("<f", .25))
        with self.assertRaisesRegex(ValueError,"different motor delay"):
            watch.observe(Packet(changed),7)

    def test_ignore_old_duplicate_and_reversing_messages(self):
        watch=hand_launch.Monitor(field.site())
        watch.configure(parameters())
        with patch.object(time,"monotonic",lambda:10.):
            watch.start(SimpleNamespace(time_boot_ms=2500))
            watch.observe(Packet(frame(boot=2400)),7)
            self.assertIsNone(watch.last)
            watch.observe(Packet(frame(boot=2600,seq=2)),7)
            for s in (2,1,1):
                watch.observe(Packet(frame(boot=2650,seq=s)),7)
            self.assertEqual(len(watch.events),1)
            watch.observe(Packet(frame(boot=2700,seq=3,name="launch_detection_enable_motors")),7)
            watch.observe(Packet(frame(boot=2800,seq=5)),7)
            self.assertEqual(watch.last.state,"enabled")
