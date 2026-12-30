"""One-start lifecycle over simulated serial bytes and real local mode sockets.

No ROS node, actual aircraft, autopilot simulator or measured geometry.
"""
from dataclasses import replace
import json
from pathlib import Path
import socket
import struct
import sys
import tempfile
import threading
from types import SimpleNamespace as NS
import time
import unittest
from unittest.mock import patch

from pymavlink.dialects.v20 import common as c

if __package__:
    from . import integrated_session as app, runway_link as rl, px4_bridge
    from .test_horizon_scan import fixture, ring
    from .test_local_guidance import cfg, limits, camera
    from .test_runway_plan import site, params, wire, document, coordinate
    from .test_survey_link import Wire
else:
    import integrated_session as app, runway_link as rl, px4_bridge
    from test_horizon_scan import fixture, ring
    from test_local_guidance import cfg, limits, camera
    from test_runway_plan import site, params, wire, document, coordinate
    from test_survey_link import Wire


class Aircraft(Wire):
    """Reply with full v1.17 MAVLink 2 extension fields including plan IDs."""
    def __init__(self, peer):
        super().__init__()
        self.peer = peer
        self.ids = (555,444,0)
        self.tick = self.roll = self.guidance = self.recovery = 0
        self.now = 100.
        self.items = wire(document())
        self.params = dict(params(),GF_ACTION=3,FW_AIRSPD_MIN=6.,FW_AIRSPD_TRIM=9.,FW_AIRSPD_MAX=12.)
        self.rallies = 0
        self.yaw = 0.
        self.home = 50000
        self.battery = 94
        self.after = lambda: None
        self.ack = self.accept = self.allow_disarm = True
        self.mav_first = False
        self.cloud = fixture(ring())
        self.mask = (c.MAV_SYS_STATUS_SENSOR_GPS | c.MAV_SYS_STATUS_SENSOR_DIFFERENTIAL_PRESSURE |
                     c.MAV_SYS_STATUS_SENSOR_RC_RECEIVER | c.MAV_SYS_STATUS_SENSOR_BATTERY)

    def extended(self, message, payload):
        self.inbox.extend(message._pack(self.encoder,message.crc_extra,payload))
        self.encoder.seq = (self.encoder.seq+1)%256

    def write(self,data):
        msg, = self.parser.parse_buffer(data)
        assert (msg.target_system,msg.target_component) == (13,1)
        self.sent.append(msg)
        kind = msg.get_type()
        if kind == "PARAM_REQUEST_READ":
            value = self.params[msg.param_id]
            is_int = type(value) is int
            if is_int:
                value = struct.unpack("<f",struct.pack("<i",value))[0]
            self.emit(c.MAVLink_param_value_message(msg.param_id.encode(),value,
                      c.MAV_PARAM_TYPE_INT32 if is_int else c.MAV_PARAM_TYPE_REAL32,50,0))
        elif kind == "MISSION_REQUEST_LIST":
            typ = msg.mission_type
            count = (5,1,self.rallies)[typ]
            self.extended(c.MAVLink_mission_count_message(246,190,count,typ),
                          struct.pack("<HBBBI",count,246,190,typ,self.ids[typ]))
        elif kind == "MISSION_REQUEST_INT":
            if msg.mission_type == 1:
                self.emit(c.MAVLink_mission_item_int_message(246,190,0,c.MAV_FRAME_GLOBAL_INT,
                    c.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION,0,0,1000,0,0,0,410000000,20000000,0.,1))
            else:
                self.emit(self.items[msg.seq])
        elif kind == "COMMAND_LONG":
            if self.ack:
                self.emit(c.MAVLink_command_ack_message(msg.command,self.result,
                              target_system=246,target_component=self.ack_component))
            if self.accept and self.result==0:
                if msg.command==rl.START:
                    self.armed, self.main, self.sub = True,4,4
                elif msg.command==rl.ENTER:
                    self.main, self.sub = 4,11
                elif msg.command==rl.RECOVER:
                    self.main, self.sub = 4,5
                else:
                    raise AssertionError("Unexpected command")
        elif kind != "MISSION_ACK":
            raise AssertionError(kind)
        return len(data)

    def read(self,size):
        if not self.inbox:
            self.advance()
        n = min(size,128)
        result = bytes(self.inbox[:n])
        del self.inbox[:n]
        return result

    def advance(self):
        self.tick+=1
        self.now = 100.+self.tick*.1
        if self.sub == 4:
            self.roll+=1
        if self.sub == 5:
            self.recovery+=1
        if self.recovery>=8 and self.allow_disarm:
            self.armed = False
        self.after()
        airborne = self.roll>=4 and self.recovery<6
        if self.sub != 5:
            if self.sub==0:
                message = b"PRIMING 23 1 GROUND"
            elif self.sub==11 and not self.mav_first:
                message = b"ACTIVE 23 1 SURVEY"
            else:
                message = (b"READY" if self.guidance>=12 else b"PRIMING")+b" 23 1 MISSION"
                if self.sub==11:
                    self.mav_first = False
            self.peer.send(message)
            try:
                while self.peer.recv(200):
                    self.guidance+=1
            except BlockingIOError:
                pass
        self.heartbeat()
        self.emit(c.MAVLink_home_position_message(410000000,20000000,self.home,0.,0.,0.,
                    [1.,0.,0.,0.],0.,0.,0.,self.tick*100000))
        self.emit(c.MAVLink_extended_sys_state_message(0,rl.AIR if airborne else rl.GROUND))
        self.emit(c.MAVLink_sys_status_message(self.mask,self.mask,self.mask,0,12000,0,
                    self.battery,0,0,0,0,0,0))
        self.emit(c.MAVLink_battery_status_message(0,1,1,2100,[4000]*3+[65535]*7,1000,100,-1,
                    self.battery,charge_state=c.MAV_BATTERY_CHARGE_STATE_OK))
        n = 600 if airborne else (48 if self.recovery else 0)
        lat,lon,_ = coordinate(n,0,0)
        stamp = self.tick*100
        self.emit(c.MAVLink_attitude_message(stamp,0.,0.,self.yaw,0.,0.,0.))
        self.emit(c.MAVLink_global_position_int_message(stamp,round(lat*1e7),round(lon*1e7),
                       100000 if airborne else 50000,50000 if airborne else 0,900 if airborne else 0,0,0,0))
        self.emit(c.MAVLink_vfr_hud_message(9.,9.,0,20,100.,0.))
        seq = 1 if self.roll>=4 else 0
        state = (c.MISSION_STATE_NOT_STARTED if self.sub==0 else c.MISSION_STATE_ACTIVE
                 if self.sub==4 else c.MISSION_STATE_PAUSED)
        self.extended(c.MAVLink_mission_current_message(seq),
                      struct.pack("<HHBBIII",seq,5,state,1,*self.ids))
        self.cloud = replace(self.cloud,received=self.now,ordinal=self.tick,
                             stamp_ns=1_000_000_000+100_000_000*self.tick)


class Scenario:
    profile = staticmethod(site)
    mission = staticmethod(document)
    aircraft = Aircraft

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        root = Path(temp.name)
        path = root/"runway.plan"
        path.write_text(json.dumps(self.mission()))
        end, peer = socket.socketpair(socket.AF_UNIX,socket.SOCK_SEQPACKET)
        peer.setblocking(False)
        self.addCleanup(peer.close)
        self.channel = px4_bridge.Channel(end,runway=True)
        self.addCleanup(self.channel.close)
        self.wire = w = self.aircraft(peer)
        vision = NS(start=lambda:None,close=lambda:None,cfg=cfg(),done=threading.Event(),error="",
                    snapshot=lambda:camera(w.tick,t=w.now),folder=root)
        scanner = NS(start=lambda:None,close=lambda:None,snapshot=lambda:w.cloud)
        self.log = root/"guidance.jsonl"
        with patch.object(app.bird_stream,"BirdStream",return_value=vision), \
             patch.object(app.livox_input,"ROSFeed",return_value=scanner):
            self.job = app.Run(replace(limits(),duration_s=1.),path,cfg(),root,"device",13,
                              "/points","frame",0,"bridge",trusted=True,surveyed=True,automatic=self.profile())
        self.step = lambda: None

    def fly(self):
        w = self.wire
        def display():
            self.job.poll()
            self.step()
            if w.tick>300:
                raise RuntimeError("Missed end condition.")
        w.after=display
        from contextlib import nullcontext
        with patch.object(time,"monotonic",lambda:w.now), patch.object(time,"monotonic_ns",lambda:round(w.now*1e9)), \
             patch.object(app.serial,"Serial",return_value=nullcontext(w)), \
             patch.object(app.px4_bridge.Channel,"spawn",return_value=self.channel) as spawn:
            self.job.poll()
            self.job._worker()
            spawn.assert_called_once_with("bridge",13,runway=True)
        self.assertTrue(self.job.done.is_set())
        self.assertFalse(self.job.can_finish.is_set())
        return [m.command for m in w.commands]



@unittest.skipUnless(sys.platform.startswith("linux"),"Linux companion socket")
class SortieTests(Scenario,unittest.TestCase):
    def _during_request(self,inject):
        # The real guard checks camera, bridge and cancellation. Simulate
        # input arriving after it returns but before the serial commit.
        review=rl.AutomaticPilot._review_request
        self.guards=[]
        def intercept(pilot,command,guard):
            def race():
                guard()
                self.guards.append(command)
                inject(pilot,command,self.guards.count(command))
            return review(pilot,command,race)
        with patch.object(rl.AutomaticPilot,"_review_request",intercept):
            return self.fly()

    def test_new_data_rechecks_start_enter_and_return_without_resending(self):
        def healthy(pilot,command,n):
            if n==1:
                self.wire.emit(c.MAVLink_vfr_hud_message(9.,9.,0,20,100.,0.))
        self.assertEqual(self._during_request(healthy),[300,176,20],self.job.status)
        self.assertEqual(self.guards,[300,300,176,176,20,20])

    def test_guard_draining_valid_telemetry_still_requires_a_new_review(self):
        def consume(pilot,command,n):
            if command==rl.START and n==1:
                self.wire.heartbeat()
                pilot.pump()
        self.assertEqual(self._during_request(consume),[300,176,20],self.job.status)
        self.assertEqual(self.guards,[300,300,176,20])

    def test_transient_ground_motion_during_guard_blocks_launch(self):
        def moving(pilot,command,n):
            if command==rl.START and n==1:
                self.wire.emit(c.MAVLink_global_position_int_message(
                    self.wire.tick*100+10,410000000,20000000,50000,0,100,0,0,0))
                self.wire.emit(c.MAVLink_global_position_int_message(
                    self.wire.tick*100+20,410000000,20000000,50000,0,0,0,0,0))
        self.assertEqual(self._during_request(moving),[],self.job.status)
        self.assertIn("stationary",self.job.status)

    def test_transient_bad_heading_during_guard_blocks_launch(self):
        def heading(pilot,command,n):
            if command==rl.START and n==1:
                for offset,yaw in ((10,.9),(20,0.)):
                    self.wire.emit(c.MAVLink_attitude_message(
                        self.wire.tick*100+offset,0.,0.,yaw,0.,0.,0.))
        self.assertEqual(self._during_request(heading),[],self.job.status)
        self.assertIn("heading",self.job.status)

    def test_transient_override_before_return_is_not_lost_in_burst(self):
        def override(pilot,command,n):
            if command==rl.RECOVER and n==1:
                self.wire.main,self.wire.sub = 3,0
                self.wire.heartbeat()
                self.wire.main,self.wire.sub = 4,11
                self.wire.heartbeat()
        self.assertEqual(self._during_request(override),[300,176],self.job.status)
        self.assertIn("Pilot",self.job.status)

    def test_stop_while_settling_prevents_command(self):
        def cancel(pilot,command,n):
            if command==rl.ENTER:
                self.wire.heartbeat()
                pilot.link.cancel.set()
        self.assertEqual(self._during_request(cancel),[300],self.job.status)

    def test_perpetually_changing_data_fails_closed_even_with_frozen_clock(self):
        def burst(pilot,command,n):
            self.wire.heartbeat()
        self.assertEqual(self._during_request(burst),[])
        self.assertIn("did not settle",self.job.status)
        self.assertEqual(len(self.guards),8)

    def test_queued_ack_cannot_authorize_an_unsent_request(self):
        self.wire.ack=False
        def early(pilot,command,n):
            if n==1:
                self.wire.emit(c.MAVLink_command_ack_message(command,0,
                                   target_system=246,target_component=190))
        self.assertEqual(self._during_request(early),[300],self.job.status)
        self.assertIn("acknowledgement",self.job.status)

    def test_from_ground_to_disarm(self):
        self.assertEqual(self.fly(),[300,176,20],self.job.status)
        self.assertIn("landing and disarm confirmed",self.job.status)
        arm,enter,rtl = self.wire.commands
        self.assertEqual(arm.param1,0.)
        self.assertEqual((enter.param1,enter.param2,enter.param3),(1.,4.,11.))
        phases = [v["phase"] for v in map(json.loads,self.log.read_text().splitlines()) if "phase" in v]
        self.assertEqual(phases,["RUNWAY REVIEW","MISSION START REQUESTED","HOLD","AIRBORNE REVIEW",
                    "SURVEY REQUESTED","SURVEY CONFIRMED","RETURN REQUESTED","RETURN CONFIRMED",
                    "LANDED AND DISARMED"])

    def test_mavlink_first(self):
        self.wire.mav_first=True
        self.assertEqual(self.fly(),[300,176,20],self.job.status)

    def test_finish_early(self):
        def finish():
            if self.job.can_finish.is_set():
                self.job.finish()
        self.step=finish
        self.assertEqual(self.fly(),[300,176,20],self.job.status)
        self.assertIn("Finish and land",self.log.read_text())

    def test_battery_requests_return(self):
        def drop():
            if self.job.can_finish.is_set():
                self.wire.battery=39
        self.step=drop
        self.assertEqual(self.fly(),[300,176,20],self.job.status)
        self.assertIn("Return battery threshold",self.log.read_text())

    def test_high_charge_but_short_endurance(self):
        emit=self.wire.emit
        def short(msg):
            if msg.get_type()=="BATTERY_STATUS":
                msg.time_remaining=1
            emit(msg)
        self.wire.emit=short
        self.assertEqual(self.fly(),[])
        self.assertIn("battery time",self.job.status)

    def test_low_before_launch(self):
        self.wire.battery=37
        self.assertEqual(self.fly(),[])
        self.assertIn("battery",self.job.status)

    def test_override_ends_authority(self):
        def takeover():
            if self.job.can_finish.is_set():
                self.wire.main,self.wire.sub = 3,0
        self.step=takeover
        self.assertEqual(self.fly(),[300,176],self.job.status)
        self.assertNotIn("disarm confirmed",self.job.status)

    def test_mission_mismatch(self):
        self.wire.items[-1].x+=20
        self.assertEqual(self.fly(),[])
        self.assertIn("differs",self.job.status)

    def test_rally_preempts_takeoff(self):
        self.wire.rallies=1
        self.assertEqual(self.fly(),[])
        self.assertIn("rally",self.job.status)

    def test_launch_rejection_not_retried(self):
        self.wire.result=c.MAV_RESULT_DENIED
        self.assertEqual(self.fly(),[300],self.job.status)
        self.assertIn("rejected",self.job.status)

    def test_missing_ack_not_retried(self):
        self.wire.ack=False
        self.assertEqual(self.fly(),[300],self.job.status)
        self.assertIn("acknowledgement",self.job.status)

    def test_stop_countdown(self):
        def cancel():
            if self.wire.tick==20:
                self.job.stop()
        self.step=cancel
        self.assertEqual(self.fly(),[])
        self.assertIn("stopped",self.job.status)

    def test_changed_home_before_arm(self):
        self.wire.home=40000
        self.assertEqual(self.fly(),[])
        self.assertIn("elevation",self.job.status)

    def test_changed_home_during_launch(self):
        def move():
            if self.wire.roll==2:
                self.wire.home+=5000
        self.step=move
        self.assertEqual(self.fly(),[300],self.job.status)
        self.assertIn("elevation",self.job.status)

    def test_no_scan_at_hold_returns_without_switching(self):
        self.wire.cloud=fixture([])
        self.assertEqual(self.fly(),[300,20],self.job.status)
        self.assertIn("Survey skipped",self.job.status)

    def test_unavailable_airborne_energy(self):
        def drop():
            if self.wire.roll==3:
                self.wire.battery=39
        self.step=drop
        self.assertEqual(self.fly(),[300,20],self.job.status)
        self.assertIn("threshold at hold",self.job.status)

    def test_bad_heading(self):
        self.wire.yaw=.3
        self.assertEqual(self.fly(),[])
        self.assertIn("heading",self.job.status)

    def test_no_arm_until_actual_mission_state(self):
        self.wire.accept=False
        self.assertEqual(self.fly(),[300],self.job.status)
        self.assertIn("confirmation",self.job.status)

    def test_changed_fence_identity_at_hold(self):
        def change():
            if self.wire.roll==5:
                self.wire.ids=(555,456,0)
        self.step=change
        self.assertEqual(self.fly(),[300],self.job.status)
        self.assertIn("IDs",self.job.status)

    def test_no_false_completion_on_touchdown(self):
        self.job.automatic=replace(site(),recovery_timeout_s=8.)
        self.wire.allow_disarm=False
        self.assertEqual(self.fly(),[300,176,20],self.job.status)
        self.assertIn("unconfirmed",self.job.status)
