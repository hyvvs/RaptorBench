"""Cloud to MAVLink interlock regression tests with synthetic sensor inputs."""
from dataclasses import replace
from types import SimpleNamespace
import time
import unittest
from unittest.mock import patch
import numpy as np

if __package__:
    from . import livox_guard as guard,livox_input as src, search, test_search_watch as fixture
    from .test_livox_input import message
else:
    import livox_guard as guard,livox_input as src, search, test_search_watch as fixture
    from test_livox_input import message

def cloud(points=((-44,0,0),),tags=None,ordinal=1):
    return src.Cloud(np.array(points,dtype=float),np.array(tags if tags is not None else
                     [0]*len(points),dtype=np.uint8),time.monotonic(),
                     100_000_000*ordinal,.099,ordinal,0)

class Geometry(unittest.TestCase):
    def test_horizontal_and_clockwise(self):
        r=guard.summary(cloud([(0,2,6),(0,-3,1),(-1,0,2),(4,0,1),(3,.01,0),(0,0,0)],
                              [0,0,2,0,0,255]))
        self.assertAlmostEqual(r.ranges[0],3,places=3)
        self.assertEqual((r.ranges[18],r.ranges[36],r.ranges[54]),(3.,1.,2.))
        self.assertEqual((r.nearest_m,r.count,r.uncertain,r.invalid),(1.,5,1,1))
        self.assertEqual(r.ranges.count(None),68)
    def test_missing_is_unknown(self):
        r=guard.summary(cloud([(0,0,0)]))
        self.assertEqual(r.ranges,(None,)*72)
        self.assertIsNone(r.nearest_m)
    def test_vertical_and_invalid(self):
        self.assertEqual(guard.summary(cloud([(0,0,1)])).nearest_m,0)
        for pts in [[(float('nan'),1,1)],[(50,100,0)],[(1,2)]]:
            with self.assertRaises(ValueError):
                guard.summary(cloud(pts))
    def test_same_host_delivery_counted_in_age(self):
        stream=src._Stream("livox_frame",17)
        stream.put(message(),100.,b"one")
        stream.put(message(1),100.1,b"one",.28)
        with self.assertRaisesRegex(ValueError,"stale"):
            stream.snapshot(100.101)
    def test_dds_sequence_jump(self):
        stream=src._Stream("livox_frame",17)
        stream.put(message(),100.,b"one",.001,13)
        stream.put(message(1),100.1,b"one",.001,15)
        with self.assertRaises(ValueError):
            stream.snapshot(100.105)
    def test_large_cloud(self):
        angle=np.arange(10000)*np.pi/5000
        r=guard.summary(cloud(np.column_stack((np.sin(angle),np.cos(angle),np.zeros(len(angle))))))
        self.assertEqual(r.count,10000)
        self.assertNotIn(None,r.ranges)
        self.assertAlmostEqual(r.nearest_m,1.)

class Interlocks(unittest.TestCase):
    def setUp(self):
        t=self.t=fixture.SearchTests()
        t.setUp()
        self.addCleanup(t.doCleanups)
        self.value=cloud()
        feed=SimpleNamespace(snapshot=lambda:self.value)
        self.v=t.watch.livox=guard.Interlock(feed,40.,t.watch.limits)
    def test_settings(self):
        v=search.make_interlock('/livox/lidar','livox_frame','17','40,5',self.t.watch.limits)
        self.assertEqual(v.radius_m,40.5)
        for arg in ('34','46','nan'):
            with self.assertRaises(ValueError):
                search.make_interlock('/livox/lidar','livox_frame','17',arg,self.t.watch.limits)
        with self.assertRaises(ValueError):
            search.make_interlock('/livox/lidar','livox_frame','', '40',self.t.watch.limits)
        vals=dict(speed_limit_mps="20",latency_s=".4",trigger_m="130",altitude_tolerance_m="4")
        self.assertEqual(search.scanner_fit(self.t.watch.generated,vals,'45').eligible,0)
        with self.assertRaises(ValueError):
            search.scanner_fit(None,vals,'45')
    def test_range_gate_uses_connected_primary_not_typical_livox_range(self):
        t=self.t
        t.watch.inspect()
        t.hear(3)
        t.feed.value=replace(t.feed.value,max_m=180,ranges=(180.,)*72)
        with self.assertRaisesRegex(ValueError,"all nominal diversions"):
            t.watch.approve()
        self.assertIsNone(t.watch.authorization)
        self.assertFalse(t.port.skips)
    def test_contact_never_proposes_a_turn(self):
        self.t.ready()
        self.value=cloud([(5,0,0)],ordinal=2)
        # This case needs a fresh, paired primary sweep. A busy test host
        # may have spent the whole freshness budget in ready().
        primary=self.t.feed.value
        self.t.feed.value=replace(primary,received=self.value.received,time_usec=primary.time_usec+1)
        self.t.watch.tick()
        self.assertIn("Livox contact",self.t.watch.message)
        self.assertIsNone(self.t.watch.authorization)
        self.assertEqual(self.t.port.skips,[])
    def test_driver_messages_to_real_packet_veto(self):
        # The test supplies ROS-shaped data rather than constructing a Reading.
        # Both the primary obstruction and loaded mission support a shortcut.
        t=self.t
        v=search.make_interlock('/livox/lidar','livox_frame','17','40',t.watch.limits)
        v.feed._thread=SimpleNamespace(is_alive=lambda:False)
        def publish(index,d):
            data=message(index)
            for i,p in enumerate(data.points):
                p.x,p.y,p.z,p.tag=-d,float(i),0.,0
            v.feed._stream.put(data,time.monotonic(),b"source",.002,index+1)
        publish(0,44.)
        publish(1,44.)
        t.watch.livox=v
        t.ready()
        t.feed.hazard()
        original=t.link._send
        def incoming(packet):
            publish(2,10.)
            return original(packet)
        t.link._send=incoming
        t.watch.tick()
        self.assertIn("Livox contact",t.watch.message)
        self.assertEqual(t.port.skips,[])
        self.assertIsNone(t.watch.authorization)

    def test_near_hit_out_of_sync_with_main_scanner(self):
        # Pin the receipt times so the injected skew is exactly 230 ms.
        self.value=replace(self.value,received=self.t.feed.value.received,delivery_s=.23)
        with self.assertRaisesRegex(ValueError,"sync"):
            self.v.require(self.t.feed.value,0,reviewing=True)

    def test_tagged_contact_veto_at_write(self):
        t=self.t
        t.ready()
        t.feed.hazard()
        original=t.link._send
        def alarm(m):
            self.value=cloud([(42,0,0),(0,-12,4)],[0,2],2)
            return original(m)
        t.link._send=alarm
        t.watch.tick()
        self.assertIn("Livox contact",t.watch.message)
        self.assertIsNone(t.watch.authorization)
        self.assertEqual(t.port.skips,[])
    def test_livox_alone_cannot_trigger_steering(self):
        t=self.t
        t.ready()
        self.value=cloud([(44,0,0)],ordinal=2)
        t.watch.tick()
        self.assertIn("disagree",t.watch.message)
        self.assertIsNone(t.watch.authorization)
        self.assertFalse(t.port.skips)
    def test_returns_outside_veto_distance_block_shortcut(self):
        t=self.t
        t.ready()
        t.feed.hazard()
        # A contact at about 20 degrees, 44 metres away on the rejoin side.
        self.value=cloud([(41,-15,0)],ordinal=2)
        t.watch.tick()
        self.assertIsNone(t.watch.authorization)
        self.assertFalse(t.port.skips)
        self.assertIn("Livox returns block",t.watch.message)
    def test_clipping_offset_and_no_increase(self):
        scan=replace(self.t.feed.value,offset_deg=90)
        self.v.require(scan,0,reviewing=True)
        clipped=self.v.restrict(scan)
        self.assertTrue(all(a<=b for a,b in zip(clipped.ranges,scan.ranges)))
        self.assertLess(clipped.ranges[18],44)
        self.assertEqual(clipped.ranges[0],450)
    def test_veto_does_not_replace_primary(self):
        t=self.t
        t.ready()
        t.feed.hazard()
        t.feed.value=replace(t.feed.value,ranges=(85.,None)+(450.,)*70)
        t.watch.tick()
        self.assertIsNone(t.watch.authorization)
        self.assertEqual(t.port.skips,[])
    def test_clear_livox_with_primary_alternate(self):
        t=self.t
        t.ready()
        t.feed.hazard()
        self.value=cloud(ordinal=2)
        t.watch.tick()
        self.assertEqual(t.port.skips,[6],t.watch.message)
        self.value=cloud([(0,0,0)],ordinal=3)
        t.watch.tick()
        self.assertIn("no reliable",t.watch.message)
        self.assertIsNone(t.watch.authorization)
    def test_delay_and_dropped_clouds(self):
        for data in [dict(generation=2),dict(ordinal=5),dict(stamp_ns=300_000_000),dict(span_s=.03),
                     dict(delivery_s=.29),dict(received=time.monotonic()-1)]:
            with self.subTest(data=data):
                self.value=cloud()
                self.v.require(self.t.feed.value,0,reviewing=True)
                self.value=replace(cloud(ordinal=2),**data)
                with self.assertRaises(ValueError):
                    self.v.require(self.t.feed.value,0)
    def test_readback_can_span_multiple_frames(self):
        t=self.t
        t.watch.inspect()
        t.hear(3)
        original=t.link._download
        def slow(*a,**kw):
            self.value=cloud(ordinal=20)
            return original(*a,**kw)
        t.link._download=slow
        t.watch.approve()
        self.assertIsNotNone(t.watch.authorization)
        self.value=cloud(ordinal=22)
        t.watch.tick()
        self.assertIsNone(t.watch.authorization)

class FlightChecks(unittest.TestCase):
    def setUp(self):
        self.t=t=fixture.SearchTests()
        t.setUp()
        self.addCleanup(t.doCleanups)
        t.ready()
        t.feed.hazard()
    def test_rear_hazard_during_forward_threat(self):
        t=self.t
        t.feed.value=replace(t.feed.value,ranges=(85.,)+(450.,)*35+(20.,)+(450.,)*35)
        t.watch.tick()
        self.assertFalse(t.port.skips)
        self.assertIsNone(t.watch.authorization)
        self.assertIn("response",t.watch.message)
    def test_gps_overspeed_during_pending(self):
        t=self.t
        t.watch.tick()
        self.assertTrue(t.watch.pending)
        t.link.seen["GLOBAL_POSITION_INT"][2].vx=2050
        t.link.seen["GLOBAL_POSITION_INT"][2].vy=0
        t.link.seen["VFR_HUD"][2].groundspeed=19.9
        t.watch.tick()
        self.assertIsNone(t.watch.authorization)
        self.assertIn("GPS ground",t.watch.message)
    def test_watch_response_uses_shorter_profile_limit(self):
        t=self.t
        t.watch.tick()
        t.watch.pending=(*t.watch.pending[:3],time.monotonic()-.5)
        t.hear(6,roll=.15)
        t.watch.tick()
        self.assertIsNone(t.watch.authorization)
        self.assertIn("Outcome unknown",t.watch.message)
    def test_no_progress_in_bank(self):
        t=self.t
        t.watch.tick()
        t.hear(6,roll=.15)
        t.watch.tick()
        t.watch.progress=(t.watch.progress[0],time.monotonic()-1.1)
        t.watch.tick()
        self.assertIsNone(t.watch.authorization)
        self.assertIn("progress",t.watch.message)
        self.assertEqual(t.port.skips,[6])
    def test_inside_fence_but_timing_margin_lost_in_bank(self):
        t=self.t
        t.watch.tick()
        t.hear(6,roll=.15)
        t.watch.tick()
        t.feed.value=replace(t.feed.value,received=time.monotonic()-.15)
        area=t.watch.generated.area
        with patch.object(type(area),"clearance",return_value=9.):
            t.watch.tick()
        self.assertIsNone(t.watch.authorization)
        self.assertIn("time-adjusted",t.watch.message)
