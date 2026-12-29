"""Instrumented local MAVLink peer. No real aircraft or flight environment."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
from types import SimpleNamespace
import unittest
from unittest.mock import patch

if __package__:
    from . import area_guard as ag, area_readback as rb, study_area as panel
    from .test_area_readback import FenceWire
    from .test_survey_link import Wire, sl, c
else:
    import area_guard as ag, area_readback as rb, study_area as panel
    from test_area_readback import FenceWire
    from test_survey_link import Wire, sl, c


def plan():
    return {"fileType":"Plan","version":1,"groundStation":"QGroundControl",
            "geoFence":{"version":2,
                        "polygons":[{"version":1,"inclusion":True,
                                     "polygon":[[.998,1.998],[1.005,1.998],[1.005,2.004],[.998,2.004]]}],
                        "circles":[{"version":1,"inclusion":False,
                                    "circle":{"center":[1.001,2.001],"radius":25}}]}}


class Mixed(Wire):
    def __init__(self):
        super().__init__()
        self.fence=FenceWire()
        self.fence.emit=self.emit
        for item,idx in zip(self.fence.items[1:],(2,1,0,3)):
            lat,lon=plan()["geoFence"]["polygons"][0]["polygon"][idx]
            item.x=round(lat*1e7)
            item.y=round(lon*1e7)
        self.decoder=c.MAVLink(None)

    def write(self,data):
        msg,=self.decoder.parse_buffer(data)
        if (getattr(msg,'mission_type',None)==c.MAV_MISSION_TYPE_FENCE
                or getattr(msg,"param_id",None)=="GF_ACTION"):
            return self.fence.write(data)
        return super().write(data)


class AreaGuardTests(unittest.TestCase):
    def setUp(self):
        tmp=TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path=Path(tmp.name)/"study.plan"
        self.path.write_text(json.dumps(plan()))
        self.watch=ag.AreaGuard(self.path,10.)
        self.port=Mixed()
        self.link=sl.Link(self.port,13,Event())
        self.link.area_guard=self.watch
        clock=SimpleNamespace(monotonic=lambda:self.port.now)
        for mod in (ag,rb,sl):
            timer=patch.object(mod,"time",clock)
            timer.start()
            self.addCleanup(timer.stop)
        self.port.telemetry()
        self.drain()

    def drain(self):
        while self.port.in_waiting:
            self.link.pump()

    def pos(self,stamp,lat=1.,lon=2.):
        self.port.emit(c.MAVLink_global_position_int_message(stamp,round(lat*1e7),round(lon*1e7),
                                                             0,0,0,0,0,0))

    def test_monitor_works_without_mission(self):
        result=self.watch.verify(self.link)
        self.assertIn("Return",result)
        self.assertFalse(self.port.sent)
        self.assertEqual(self.watch.status.state,"inside")
        self.pos(100,lat=1.001,lon=2.001)
        self.drain()
        self.assertEqual(self.watch.status.state,"outside")
        self.pos(200,lon=1.99805)
        self.drain()
        self.assertEqual(self.watch.status.state,"margin")

    def test_verify_again_on_recheck_and_no_flight_traffic(self):
        result=self.link.inspect(self.path)
        self.assertIn("matched",result.report)
        self.port.armed=True
        self.port.telemetry()
        self.drain()
        fresh=self.link._download(self.path,"start")
        self.assertEqual(result.signature,fresh.signature)
        self.assertEqual([m.get_type() for m in self.port.fence.sent].count("MISSION_REQUEST_LIST"),2)
        self.assertFalse(self.port.commands)

    def test_different_action_changes_signed_review(self):
        original=self.link.inspect(self.path)
        self.port.fence.action=2
        self.assertNotEqual(original.signature,self.link.inspect(self.path).signature)

    def test_different_onboard_geometry_blocks(self):
        self.port.fence.items[0].param1+=4
        with self.assertRaises(ValueError):
            self.link.inspect(self.path)
        self.assertIsNone(self.watch.readback)
        self.assertEqual(self.port.commands,[])

    def test_position_loss_even_if_same_stamp_repeats(self):
        self.watch.verify(self.link)
        self.port.now+=1.55
        self.pos(1)
        self.drain()
        with self.assertRaises(ValueError):
            self.watch.require(self.link)
        self.assertEqual(self.watch.status.state,"unknown")

    def test_timestamp_regression_latches(self):
        self.pos(500)
        self.pos(400)
        self.pos(600)
        self.drain()
        self.assertEqual(self.watch.status.state,"unknown")

    def test_brief_exit_revokes_approval(self):
        self.watch.verify(self.link)
        self.watch.approve(self.link,self.watch.status.serial)
        self.watch.veto_check(self.link)
        self.pos(10,lat=1.1)
        self.pos(11)
        self.drain()
        self.assertEqual(self.watch.status.state,"inside")
        with self.assertRaises(ValueError):
            self.watch.veto_check(self.link)

    def test_health_loss(self):
        self.watch.verify(self.link)
        self.port.telemetry(healthy=False)
        self.drain()
        self.assertEqual(self.watch.status.state,"unknown")

    def test_geofence_presence_enable_and_health_all_required(self):
        sys=self.link.fresh("SYS_STATUS")
        for field in ("onboard_control_sensors_present", "onboard_control_sensors_enabled",
                      "onboard_control_sensors_health"):
            with self.subTest(field=field):
                original=getattr(sys,field)
                setattr(sys,field,original & ~c.MAV_SYS_STATUS_GEOFENCE)
                self.port.emit(sys)
                self.drain()
                self.assertEqual(self.watch.status.state,"unknown")
                with self.assertRaisesRegex(ValueError,"geofence"):
                    self.link.inspect(self.path)
                setattr(sys,field,original)
                self.port.emit(sys)
                self.drain()
                self.assertEqual(self.watch.status.state,"inside")
        self.assertFalse(self.port.commands)

    def interrupted_start(self, interrupt):
        signature=self.link.inspect(self.path).signature
        self.port.armed=True
        self.port.telemetry(stamp=100)
        self.drain()
        token=self.watch.status.serial
        self.watch.approve(self.link,token)
        original=self.port.write
        def inject(data):
            self.port.write=original
            interrupt()
            return original(data)
        self.port.write=inject
        with self.assertRaisesRegex(ValueError,"changed during launch|fence breach"):
            self.link.start(self.path,signature,lambda:True)
        with self.assertRaises(ValueError):
            self.watch.veto_check(self.link)
        self.assertFalse(self.port.commands)

    def test_ground_mode_change_during_launch_check(self):
        def change():
            self.port.main=3
            self.port.heartbeat()
        self.interrupted_start(change)

    def test_disarm_rearm_during_launch_check(self):
        def change():
            self.port.armed=False
            self.port.heartbeat()
            self.port.armed=True
            self.port.heartbeat()
        self.interrupted_start(change)

    def test_breach_during_launch_check_latches_even_after_clear(self):
        def change():
            self.port.emit(c.MAVLink_fence_status_message(1,1,3,200))
            self.port.emit(c.MAVLink_fence_status_message(0,1,0,200))
        self.interrupted_start(change)
        self.assertTrue(self.link.fence_breached)
        self.assertEqual(self.watch.status.state,"unknown")

    def airborne(self):
        signature=self.link.inspect(self.path).signature
        self.port.armed=True
        self.port.telemetry(stamp=100)
        self.drain()
        self.link.start(self.path,signature,lambda:True)
        self.port.telemetry(airborne=True,seq=2,stamp=200)
        self.drain()
        self.watch.approve(self.link,self.watch.status.serial)
        self.link.enable(12.,15.)
        self.assertTrue(self.link.pacing)

    def assert_speed_blocked_return_available(self):
        self.assertFalse(self.link.pacing)
        with self.assertRaises(ValueError):
            self.watch.veto_check(self.link)
        with self.assertRaises(ValueError):
            self.link.airspeed(14.)
        self.link.return_home()
        self.assertEqual([(m.command,m.param1) for m in self.port.commands],[(262,6),(262,5)])

    def test_transient_rc_loss_stops_speed_and_preserves_return(self):
        self.airborne()
        sys=self.link.fresh("SYS_STATUS")
        sys.onboard_control_sensors_health &= ~c.MAV_SYS_STATUS_SENSOR_RC_RECEIVER
        self.port.emit(sys)
        sys.onboard_control_sensors_health |= c.MAV_SYS_STATUS_SENSOR_RC_RECEIVER
        self.port.emit(sys)
        self.drain()
        self.assertEqual(self.watch.status.state,"inside")
        self.assert_speed_blocked_return_available()

    def test_breach_stops_speed_and_preserves_return(self):
        self.airborne()
        self.port.emit(c.MAVLink_fence_status_message(1,1,3,200))
        self.drain()
        self.assert_speed_blocked_return_available()

    def test_onboard_waypoint_outside(self):
        self.port.items[2].x=11000000
        with self.assertRaises(ValueError):
            self.link.inspect(self.path)
        self.assertEqual(self.port.commands,[])

    def test_changed_plan_rejected(self):
        self.path.write_bytes(self.path.read_bytes()+b" ")
        with self.assertRaises(ValueError):
            self.link.inspect(self.path)
        self.assertFalse(self.port.commands)

    def test_missing_margin_and_missing_review(self):
        for v in [None,"",0,-1,float("nan"),float("inf"),True]:
            with self.assertRaises(ValueError):
                ag.AreaGuard(self.path,v)
        with self.assertRaises(ValueError):
            self.watch.veto_check(self.link)

    def test_standalone_readback_worker(self):
        received=[]
        stop=Event()
        def send(message):
            received.append(message)
            if message[0]=="state":
                stop.set()
        self.port.telemetry()
        self.port.reset_input_buffer=lambda:None
        with patch.object(panel.px4_monitor,'ports',return_value=["TEST"]), \
                patch('serial.Serial') as serial,patch.object(panel,'time',ag.time):
            serial.return_value.__enter__.return_value=self.port
            panel.inspect_port("TEST",13,self.watch,stop,send)
        self.assertEqual([k for k,_ in received],["proof","state","closed"])
        self.assertFalse(self.port.sent)


if __name__=="__main__":
    unittest.main()
