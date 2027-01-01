"""Automatic diversion tests with encoded MAVLink and a synthetic range sweep."""
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
import json
import math
import time
import unittest
from unittest.mock import patch

if __package__:
    from . import search_watch as sw, search_plan as sp
    from .test_area_guard import Mixed, c
    from .test_search_plan import sample,wire
else:
    import search_watch as sw, search_plan as sp
    from test_area_guard import Mixed,c
    from test_search_plan import sample,wire


class Peer(Mixed):
    def __init__(self,generated):
        super().__init__()
        self.items=wire(generated.document["mission"]["items"])
        self.fence.items=[c.MAVLink_mission_item_int_message(246,190,0,c.MAV_FRAME_GLOBAL_INT,
                    c.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION,0,0,240,0,0,0,420000000,120000000,0.,
                    c.MAV_MISSION_TYPE_FENCE)]
        self.fence.count=1
        self.skips=[]
        self.ms=100

    def write(self,data):
        packet,=c.MAVLink(None).parse_buffer(data)
        if packet.get_type()=="MISSION_SET_CURRENT":
            assert (packet.target_system,packet.target_component)==(13,1)
            self.skips.append(packet.seq)
            return len(data)
        return super().write(data)

    def state(self,seq=0,roll=0.,speed=15.,armed=None):
        self.ms+=77
        self.armed=bool(seq) if armed is None else armed
        self.main,self.sub=((4,4) if seq else (1,0))
        self.heartbeat()
        self.emit(c.MAVLink_extended_sys_state_message(0,2 if seq else 1))
        self.emit(c.MAVLink_mission_current_message(seq))
        sensors=(c.MAV_SYS_STATUS_SENSOR_GPS|c.MAV_SYS_STATUS_SENSOR_DIFFERENTIAL_PRESSURE
              |c.MAV_SYS_STATUS_SENSOR_RC_RECEIVER|c.MAV_SYS_STATUS_GEOFENCE)
        self.emit(c.MAVLink_sys_status_message(sensors,sensors,sensors,0,12000,0,100,0,0,0,0,0,0))
        lat,lon=(420011551,120017188) if seq else (420000000,120000000)
        self.emit(c.MAVLink_global_position_int_message(self.ms,lat,lon,170000,70000,-1087,1034,0,13642))
        self.emit(c.MAVLink_vfr_hud_message(15,speed,136,35,170,0))
        self.emit(c.MAVLink_attitude_message(self.ms,roll,0.,2.38090508,0.,0.,0.))

class Scanner:
    def __init__(self):
        self.value=sw.obstacle_feed.Scan(time.monotonic(),10000,0.,(450.,)*72,450.,.1,0)
    def hazard(self,value=85):
        self.value=replace(self.value,received=time.monotonic(),time_usec=self.value.time_usec+1,
                           ranges=(value,)+(450.,)*71)
    def snapshot(self):
        return self.value

class SearchTests(unittest.TestCase):
    def setUp(self):
        work=TemporaryDirectory()
        self.addCleanup(work.cleanup)
        root=Path(work.name)
        template=root/"area.plan"
        data=sample()
        data["geoFence"]["circles"][0]["circle"]=dict(center=[42,12],radius=240)
        data["mission"]["plannedHomePosition"]=[42,12,100]
        template.write_text(json.dumps(data))
        generated=sp.make(template,bearing_deg=0,launch_m=75,altitude_m=70,spacing_m=90,
                          margin_m=8,radius_m=18,cruise_mps=15,budget_m=80000)
        self.path=root/"search.plan"
        generated.save(self.path)
        self.port=Peer(generated)
        self.link=sw.survey_link.Link(self.port,13,Event())
        self.feed=Scanner()
        self.notes=[]
        self.abort=Event()
        self.watch=sw.Watch(self.link,self.feed,generated,self.path,
                   sw.diversion.Envelope(18,8,20,.4,130,4),self.notes.append,self.abort.is_set)
        self.hear(0)

    def hear(self,seq,**kwargs):
        self.port.state(seq,**kwargs)
        while self.port.in_waiting:
            self.link.pump()

    def ready(self):
        self.watch.inspect()
        self.hear(3)
        self.watch.approve()
        self.assertIsNotNone(self.watch.authorization)
        self.assertEqual(self.port.skips,[])

    def _confirm_after(self, delay):
        self.ready()
        # Model a single scanner sweep and an explicit wire delay. Scheduling
        # on the PX4 test host must not determine when this fake peer replies.
        with patch.object(time,"monotonic",return_value=time.monotonic()) as now:
            self.feed.hazard()
            self.watch.tick()
            self.assertEqual(self.port.skips,[6],self.watch.message)
            self.assertIsNotNone(self.watch.pending)
            self.watch.tick()
            self.assertEqual(self.port.skips,[6])
            now.return_value+=delay
            self.hear(6)
            self.watch.tick()
        self.assertIsNone(self.watch.pending)
        self.assertEqual(self.port.skips,[6])
        self.assertFalse(self.port.commands)

    def test_skip_confirm_and_no_repeat(self):
        self._confirm_after(.077)
        self.assertEqual(self.watch.rejoin,6,self.watch.message)

    def test_stale_scan_at_confirmation(self):
        self._confirm_after(.36)
        self.assertIsNone(self.watch.rejoin)
        self.assertIsNone(self.watch.authorization)
        self.assertIn("stale",self.watch.message.lower())

    def test_unconfirmed_timeout_never_retries(self):
        self.ready()
        self.feed.hazard()
        self.watch.tick()
        self.watch.pending=(*self.watch.pending[:3],time.monotonic()-3)
        self.watch.tick()
        self.watch.tick()
        self.assertEqual(self.port.skips,[6])
        self.assertTrue(self.watch.permanent)
        self.assertIsNone(self.watch.authorization)
        with self.assertRaises(ValueError):
            self.watch.approve()

    def test_no_automatic_permissions(self):
        self.watch.inspect()
        self.hear(3)
        self.feed.hazard()
        self.watch.tick()
        self.assertFalse(self.port.skips)
        with self.assertRaises(ValueError):
            self.watch.approve()
        self.assertFalse(self.port.commands)

    def test_transient_loss_and_mode_change(self):
        self.ready()
        self.port.main,self.port.sub=3,0
        self.port.heartbeat()
        self.hear(3)
        self.feed.hazard()
        self.watch.tick()
        self.assertIsNone(self.watch.authorization)
        self.assertFalse(self.port.skips)

    def test_pilot_stop_at_final_check(self):
        self.ready()
        self.feed.hazard()
        self.watch.note=lambda msg: self.abort.set()
        self.watch.tick()
        self.assertIsNone(self.watch.authorization)
        self.assertFalse(self.port.skips)

    def test_scan_gap(self):
        self.ready()
        self.feed.hazard()
        self.feed.value=replace(self.feed.value,generation=1)
        self.watch.tick()
        self.assertIsNone(self.watch.authorization)
        self.assertFalse(self.port.skips)

    def test_stale_scan(self):
        self.ready()
        self.feed.hazard()
        self.feed.value=replace(self.feed.value,received=time.monotonic()-1.)
        self.watch.tick()
        self.assertIsNone(self.watch.authorization)
        self.assertFalse(self.port.skips)

    def test_no_diversion_in_bank(self):
        self.ready()
        self.hear(3,roll=.4)
        self.feed.hazard()
        self.watch.tick()
        self.assertIsNone(self.watch.authorization)
        self.assertFalse(self.port.skips)

    def test_modified_mission_rejected_on_airborne_readback(self):
        self.watch.inspect()
        self.hear(3)
        self.port.items[3].z+=1
        with self.assertRaises(ValueError):
            self.watch.approve()
        self.assertFalse(self.port.skips)

    def test_unexpected_onboard_acceptance(self):
        self.port.items[2].param2=40
        with self.assertRaisesRegex(ValueError,"acceptance"):
            self.watch.inspect()
        self.assertIsNone(self.watch.screen)

    def test_geofence_breach(self):
        self.ready()
        self.port.emit(c.MAVLink_fence_status_message(1,1,1,3333))
        self.hear(3)
        self.feed.hazard()
        self.watch.tick()
        self.assertIsNone(self.watch.authorization)
        self.assertFalse(self.port.skips)

    def test_area_changed(self):
        self.ready()
        self.path.write_text("changed")
        self.feed.hazard()
        self.watch.tick()
        self.assertIsNone(self.watch.authorization)
        self.assertFalse(self.port.skips)


    def test_suspended_status_even_if_resumed_before_tick(self):
        self.ready()
        self.port.emit(c.MAVLink_mission_current_message(3,0,c.MISSION_STATE_PAUSED,2))
        self.hear(3)
        self.feed.hazard()
        self.watch.tick()
        self.assertIsNone(self.watch.authorization)
        self.assertFalse(self.port.skips)

    def test_status_conflict_at_approval(self):
        self.watch.inspect()
        self.hear(3)
        self.port.emit(c.MAVLink_mission_current_message(3,240,c.MISSION_STATE_ACTIVE,1))
        while self.port.in_waiting:
            self.link.pump()
        with self.assertRaisesRegex(ValueError,"suspended"):
            self.watch.approve()
        self.assertFalse(self.port.skips)

    def test_near_return_during_pending(self):
        self.ready()
        self.feed.hazard()
        self.watch.tick()
        self.feed.hazard(18)
        self.watch.tick()
        self.assertIsNone(self.watch.authorization)
        self.assertIn("PILOT",self.watch.message)
        self.assertEqual(self.port.skips,[6])

    def test_near_return_during_rejoin(self):
        self.ready()
        self.feed.hazard()
        self.watch.tick()
        self.hear(6,roll=.15)
        self.watch.tick()
        self.feed.hazard(18)
        self.watch.tick()
        self.assertIsNone(self.watch.authorization)
        self.assertIn("PILOT",self.watch.message)
        self.assertEqual(self.port.skips,[6])


    def test_scanner_overrun(self):
        self.ready()
        self.feed.hazard()
        self.feed.value=replace(self.feed.value,ordinal=7)
        self.watch.tick()
        self.assertIn("missed",self.watch.message)
        self.assertFalse(self.port.skips)

    def test_direct_item_request_denied(self):
        self.ready()
        with self.assertRaisesRegex(ValueError,"not authorized"):
            self.link._send(c.MAVLink_mission_set_current_message(13,1,6))
        self.assertFalse(self.port.skips)

    def test_pilot_stop_after_pack_before_write(self):
        self.ready()
        self.feed.hazard()
        send=self.link._send
        def abort(m):
            self.abort.set()
            return send(m)
        self.link._send=abort
        self.watch.tick()
        self.assertIsNone(self.watch.authorization)
        self.assertFalse(self.port.skips)
        self.assertIsNone(self.link.diversion_veto)
