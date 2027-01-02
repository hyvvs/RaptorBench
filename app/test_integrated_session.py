"""Public boundary tests with local sockets, simulated sensors and no aircraft."""
from dataclasses import replace
from io import StringIO
import json
from pathlib import Path
import socket
import sys
import tempfile
import threading
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

if __package__:
    from . import integrated_session as session, px4_bridge
    from .test_horizon_scan import fixture, ring
    from .test_local_guidance import area, camera, pose, cfg, limits
else:
    import integrated_session as session, px4_bridge
    from test_horizon_scan import fixture, ring
    from test_local_guidance import area, camera, pose, cfg, limits


@unittest.skipUnless(sys.platform.startswith("linux"), "Linux external mode socket")
class Commands(unittest.TestCase):
    def setUp(self):
        self.now = 100.01
        for func,factor in [("monotonic",1),("monotonic_ns",1_000_000_000)]:
            p = patch.object(session.time, func, new=(lambda f: lambda: round(self.now*f, 6)
                            if f == 1 else round(self.now*f))(factor))
            p.start()
            self.addCleanup(p.stop)
        end, peer = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.peer = peer
        self.addCleanup(peer.close)
        peer.setblocking(False)
        self.c = px4_bridge.Channel(end)
        self.addCleanup(self.c.close)
        self.log = StringIO()
        self.image = camera()
        self.cam = NS(cfg=cfg(), snapshot=lambda: self.image)
        self.background = fixture(ring())
        self.cloud = self.background
        self.here = pose()
        self.pilot = NS(area=area(), snapshot=lambda *args: self.here, check=lambda *args: self.here)
        self.pilot.link = NS(seen={})
        self.receipts(0)
        self.driver = session.Driver(self.pilot,self.c,NS(snapshot=lambda:self.cloud),
                                     self.cam,limits(),lambda:None,self.log)
        peer.send(b"PRIMING 23 1")

    def receipts(self, i):
        boot = round(self.here.stamp*1000)
        for n, kind in enumerate(session.flight_input._TIMES, 1):
            self.pilot.link.seen[kind] = (self.here.stamp, i*10+n, NS(time_boot_ms=boot))

    def frame(self, i, xyz=None, status=b"PRIMING 23 1", background=None):
        self.now = 100.01+i*.1
        self.image = camera(i,xyz)
        self.here = pose(self.now-.01)
        self.receipts(i)
        self.cloud = replace(background or self.background,received=self.here.stamp,ordinal=i+1,
                             stamp_ns=1_000_000_000+i*100_000_000)
        self.peer.send(status)

    def packet(self):
        data = self.peer.recv(256).decode().split()
        self.assertEqual(len(data),6)
        self.assertEqual(data[0],"RB1")
        self.assertEqual(int(data[1]),self.c.seq)
        self.assertEqual(int(data[2]),round(self.now*1e9))
        return list(map(float,data[3:]))

    def silent(self):
        with self.assertRaises(BlockingIOError):
            self.peer.recv(256)

    def test_sweeps_into_real_socket(self):
        for i in range(15):
            state = "PRIMING" if i<11 else ("READY" if i==11 else "ACTIVE")
            self.frame(i,(70+.1*i,5+.15*i,0.) if i>5 else None,
                       (state+" 23 1").encode())
            cmd = self.driver.tick()
            course,alt,eas = self.packet()
            self.assertAlmostEqual(course,cmd.course)
            self.assertAlmostEqual(eas,cmd.eas)
            self.assertAlmostEqual(alt,cmd.altitude)
            self.assertIsNone(self.driver.tick())
            self.silent()
        self.assertGreater(course,0.)
        self.assertGreater(eas,9.)
        self.assertTrue(self.c.active)
        self.assertEqual(cmd.state,"FOLLOW")
        self.frame(15,status=b"ACTIVE 23 1")
        self.assertEqual(self.driver.tick().state,"LOST")
        self.packet()
        logs = [json.loads(row) for row in self.log.getvalue().splitlines()]
        self.assertEqual([logs[j]["command"]["state"] for j in (0,7,14,15)],
                         ["SEARCH","ACQUIRE","FOLLOW","LOST"])
        self.assertEqual(logs[14]["bridge"],"ACTIVE")
        self.peer.send(b"STOP deactivated")
        with self.assertRaisesRegex(ValueError,"deactivated"):
            self.driver.tick()
        self.peer.send(b"ACTIVE 23 1")
        with self.assertRaisesRegex(ValueError,"deactivated"):
            self.driver.tick()
        self.silent()

    def test_priming_never_ramps_unflown_commands(self):
        for i in range(10):
            self.frame(i,(72.,0.,-4.))
            self.driver.tick()
            course,alt,eas = self.packet()
            self.assertLessEqual(eas,9.+limits().slew*.1+1e-6)
            self.assertLessEqual(alt,100.+limits().max_climb*.1+1e-6)

    def test_direct_obstacle_in_cloud(self):
        self.frame(0,background=fixture(ring()+[(25.,0.,0.)]))
        self.assertEqual(self.driver.tick().state,"AVOID")
        self.assertGreater(abs(self.packet()[0]),.15)

    def test_changed_identity_during_computation(self):
        self.frame(0,(67.,0.,0.))
        def switch(*a):
            self.image=replace(self.image,generation=99)
            return self.here
        self.pilot.check=switch
        self.assertIsNone(self.driver.tick())
        self.silent()

    def test_camera_minimum_before_write(self):
        self.frame(0,(55.,0.,0.))
        def close(*a):
            self.image=camera(1,(11.,0.,0.),self.now)
            return self.here
        self.pilot.check=close
        with self.assertRaisesRegex(ValueError,"minimum"):
            self.driver.tick()
        self.silent()

    def test_intervening_sweep_not_ignored(self):
        def replace_scan(*a):
            self.frame(1,background=fixture(ring()+[(1.,0.,0.)]))
            return self.here
        self.pilot.check=replace_scan
        self.assertIsNone(self.driver.tick())
        self.silent()
        with self.assertRaises(ValueError):
            self.driver.tick()
        self.silent()

    def test_stop_during_computation(self):
        def veto(*a):
            self.peer.send(b"STOP pilot_override")
            return self.here
        self.pilot.check=veto
        with self.assertRaisesRegex(ValueError,"pilot_override"):
            self.driver.tick()
        self.silent()

    def test_expired_before_send(self):
        def delay(*a):
            self.now+=.30
            return self.here
        self.pilot.check=delay
        with self.assertRaisesRegex(ValueError,"expired"):
            self.driver.tick()
        self.silent()

    def test_superseded_preview_is_not_replaced_in_the_same_clock_tick(self):
        self.frame(0)
        self.now=100.1
        self.here=pose(self.now)
        def advance(*a):
            self.cloud=replace(self.background,received=100.1,ordinal=2,stamp_ns=1100000000)
            self.image=camera(1)
            self.pilot.check=lambda *args: self.here
            return self.here
        self.pilot.check=advance
        self.assertIsNone(self.driver.tick())
        self.assertIsNone(self.driver.tick())
        self.assertEqual(self.driver.cloud.ordinal,1)
        self.silent()
        self.now+=.005
        self.assertEqual(self.driver.tick().state,'SEARCH')
        self.assertEqual(self.driver.cloud.ordinal,2)
        self.packet()
        self.silent()

    def test_deferred_preview_cannot_hide_a_missed_or_expired_sweep(self):
        self.frame(0)
        self.now=100.1
        self.here=pose(self.now)
        self.driver.tick()
        self.packet()
        self.frame(1)
        self.now=100.1
        self.assertIsNone(self.driver.tick())
        self.silent()
        self.frame(2)
        with self.assertRaisesRegex(ValueError,'Interrupted'):
            self.driver.tick()
        self.silent()

    def hold_frame(self, background=None):
        self.frame(0, background=background)
        self.now=100.11
        self.here=pose(self.now)
        self.pilot.at_anchor=lambda:True
        self.driver=session.Driver(self.pilot,self.c,NS(snapshot=lambda:self.cloud),
                                   self.cam,limits(),lambda:None,self.log,return_margin=3.)

    def test_initial_hold_waits_once_for_a_fresh_sweep_without_priming(self):
        self.hold_frame()
        self.assertIsNone(self.driver.tick())
        self.assertIsNone(self.driver.tick())
        self.assertIsNone(self.driver.planner.last_t)
        self.assertFalse(self.driver.planner.contacts)
        self.silent()
        event=json.loads(self.log.getvalue())
        self.assertIn('hold_sync',event)
        self.assertNotIn('seq',event)
        self.assertEqual(event['sweep'],1)
        self.frame(1)
        self.now=100.12
        self.here=pose(self.now)
        self.assertEqual(self.driver.tick().state,'SEARCH')
        self.packet()
        self.assertEqual(self.c.seq,1)
        self.assertEqual(self.driver.cloud.ordinal,2)
        self.silent()

    def test_initial_wait_does_not_skip_an_echo_or_camera_contact(self):
        points=ring()+[(30.,0.,12.)]
        for background in (fixture(points),fixture(points,[0]*(len(points)-1)+[255]),fixture([])):
            self.hold_frame(background)
            with self.assertRaisesRegex(ValueError,'timing disagree'):
                self.driver.tick()
        self.hold_frame()
        self.image=replace(self.image,near_m=11.)
        with self.assertRaisesRegex(ValueError,'timing disagree'):
            self.driver.tick()
        self.silent()

    def test_initial_wait_preserves_hold_age_and_continuity_vetoes(self):
        self.hold_frame()
        self.assertIsNone(self.driver.tick())
        self.frame(2)
        with self.assertRaisesRegex(ValueError,'Interrupted'):
            self.driver.tick()
        self.hold_frame()
        self.assertIsNone(self.driver.tick())
        self.now+=.051
        with self.assertRaisesRegex(ValueError,'timed out'):
            self.driver.tick()
        self.hold_frame()
        self.assertIsNone(self.driver.tick())
        self.pilot.at_anchor=lambda:False
        with self.assertRaisesRegex(ValueError,'verified hold'):
            self.driver.tick()
        self.silent()

    def test_second_misaligned_sweep_cannot_restart_the_wait(self):
        self.hold_frame()
        self.assertIsNone(self.driver.tick())
        self.frame(1)
        self.now=100.14
        self.here=pose(self.now)
        self.cloud=replace(self.cloud,delivery_s=.08)
        with self.assertRaisesRegex(ValueError,'timing disagree'):
            self.driver.tick()
        self.silent()

    def test_initial_wait_cannot_hide_a_camera_change_or_expired_cloud(self):
        self.hold_frame()
        self.now=100.27
        self.here=pose(self.now)
        with self.assertRaisesRegex(ValueError,'Stale Livox'):
            self.driver.tick()
        self.hold_frame()
        self.assertIsNone(self.driver.tick())
        self.frame(1,(10.,0.,0.))
        with self.assertRaisesRegex(ValueError,'camera changed'):
            self.driver.tick()
        self.silent()

    def test_misalignment_after_priming_never_reenters_initial_wait(self):
        self.hold_frame()
        self.frame(0)
        self.driver.tick()
        self.packet()
        self.frame(1)
        self.now=100.21
        self.here=pose(self.now)
        with self.assertRaisesRegex(ValueError,'timing disagree'):
            self.driver.tick()
        self.silent()

    def test_alignment_waits_for_real_pose_and_sends_only_once(self):
        self.frame(0,(55.,0.,0.))
        self.here=pose(99.82)
        def delayed():
            self.silent()
            self.now+=.015
            self.here=pose(100.02)
        self.pilot.pump=delayed
        self.assertEqual(self.driver.tick().state,'ACQUIRE')
        self.packet()
        self.silent()
        record=json.loads(self.log.getvalue())
        self.assertEqual(record['pose']['stamp'],100.02)
        self.assertEqual(record['capture_s'],100.)
        self.assertAlmostEqual(record['alignment_wait_s'],.015)

    def test_alignment_blocking_read_does_not_sleep_again(self):
        self.frame(0,(55.,0.,0.))
        self.here=pose(99.82)
        arrivals=iter((100.025,100.045,100.060))
        def pump():
            self.silent()
            self.now=next(arrivals)
            if self.now==100.060:
                self.here=pose(self.now)
        self.pilot.pump=pump
        with patch.object(session,'_yield_reader') as wait:
            self.assertEqual(self.driver.tick().state,'ACQUIRE')
            wait.assert_not_called()
        self.packet()
        self.assertEqual(json.loads(self.log.getvalue())['alignment_wait_s'],.05)

    def test_alignment_overrun_by_one_ns_still_fails(self):
        self.frame(0,(55.,0.,0.))
        self.here=pose(99.82)
        def pump():
            self.now=100.060000001
            self.here=pose(self.now)
        self.pilot.pump=pump
        with patch.object(session.time,'monotonic',side_effect=lambda:self.now):
            with self.assertRaisesRegex(ValueError,'catch up'):
                self.driver.tick()
        self.silent()

    def test_alignment_reverse_clock_sends_nothing(self):
        self.frame(0,(55.,0.,0.))
        self.here=pose(99.82)
        arrivals=iter((100.03,100.02))
        def pump():
            self.now=next(arrivals)
            if self.now==100.02:
                self.here=pose(self.now)
        self.pilot.pump=pump
        with self.assertRaisesRegex(ValueError,'catch up'):
            self.driver.tick()
        self.silent()

    def test_delayed_pose_cannot_mask_pilot_intervention(self):
        self.frame(0,(55.,0.,0.))
        self.here=pose(99.82)
        def override():
            self.here=pose(100.)
            self.peer.send(b"STOP pilot_override")
        self.pilot.pump=override
        with self.assertRaisesRegex(ValueError,'pilot_override'):
            self.driver.tick()
        self.silent()

    def test_alignment_rejects_late_or_missing_telemetry(self):
        self.frame(0,(55.,0.,0.))
        self.here=pose(99.82)
        def late():
            self.now+=.051
            self.here=pose(self.now)
        self.pilot.pump=late
        with self.assertRaisesRegex(ValueError,'catch up'):
            self.driver.tick()
        self.silent()
        self.assertIsNone(self.driver.planner.last_t)

    def test_frozen_clock_does_not_spin_on_unsynchronized_pose(self):
        self.frame(0,(55.,0.,0.))
        self.here=pose(99.82)
        with patch.object(self.pilot,'pump',create=True) as pump, patch.object(session,'_yield_reader') as wait:
            with self.assertRaisesRegex(ValueError,'32 reads, elapsed.*sweep minus pose'):
                self.driver.tick()
            self.assertEqual(pump.call_count,32)
            self.assertEqual(wait.call_count,31)
        self.silent()

    def test_idle_reads_allow_a_fresh_packet_before_deadline(self):
        self.frame(0,(55.,0.,0.))
        self.here=pose(99.82)
        def wait(dt):
            self.silent()
            self.assertLessEqual(dt,.0015)
            self.now+=dt
        def pump():
            if self.now>=100.035:
                self.here=pose(self.now)
        self.pilot.pump=pump
        with patch.object(session,'_yield_reader',side_effect=wait):
            self.assertEqual(self.driver.tick().state,'ACQUIRE')
        self.packet()
        self.silent()
        self.assertGreaterEqual(json.loads(self.log.getvalue())['alignment_wait_s'],.025)

    def test_idle_wait_cannot_extend_deadline_or_send_old_data(self):
        self.frame(0,(55.,0.,0.))
        self.here=pose(99.82)
        def oversleep(_):
            self.now+=.055
            self.here=pose(self.now)
        with patch.object(self.pilot,'pump',create=True) as pump, patch.object(
                session,'_yield_reader',side_effect=oversleep):
            with self.assertRaisesRegex(ValueError,'1 reads, elapsed 55'):
                self.driver.tick()
            pump.assert_called_once()
        self.assertIsNone(self.driver.planner.last_t)
        self.silent()

    def test_cannot_wait_for_a_future_frame_to_become_valid(self):
        self.frame(0,(55.,0.,0.))
        self.here=pose(99.82)
        self.image=replace(self.image,capture_s=100.02)
        with self.assertRaisesRegex(ValueError,'clock'):
            self.driver.tick()
        self.silent()

    def test_no_clearance_or_sky_inference(self):
        self.frame(0,background=fixture([]))
        with self.assertRaisesRegex(ValueError,"coverage"):
            self.driver.tick()
        self.silent()

    def test_skip_is_fault(self):
        self.driver.tick()
        self.packet()
        self.frame(2)
        with self.assertRaisesRegex(ValueError,"Interrupted"):
            self.driver.tick()
        self.silent()

    def test_missed_deadline_is_permanent(self):
        self.driver.tick()
        self.packet()
        self.now+=.26
        self.peer.send(b"PRIMING 23 1")
        with self.assertRaisesRegex(ValueError,"timeout"):
            self.driver.tick()
        self.silent()

    def test_abort_fence_drop(self):
        self.peer.send(b"PRIMING 23 0")
        with self.assertRaisesRegex(ValueError,"fence"):
            self.driver.tick()
        self.silent()

    def test_no_autoactivation(self):
        self.peer.send(b"ACTIVE 23 1")
        with self.assertRaisesRegex(ValueError,"transition"):
            self.driver.tick()
        self.silent()

    def test_registration_changed(self):
        self.peer.send(b"PRIMING 25 1")
        with self.assertRaisesRegex(ValueError,"transition"):
            self.driver.tick()
        self.silent()

    def test_session_time(self):
        self.c.poll()
        self.c.state="ACTIVE"
        self.c.activated=100.-limits().duration_s
        with self.assertRaisesRegex(ValueError,"time limit"):
            self.driver.tick()
        self.silent()


class Lifecycle(unittest.TestCase):
    def test_must_confirm(self):
        with self.assertRaisesRegex(ValueError,"Review"):
            session.Run(*([None]*10))

    def test_ui_watchdog_and_single_use(self):
        with patch.object(session.bird_stream,"BirdStream",return_value=NS(done=threading.Event())):
            job=session.Run(limits(),"example.plan",cfg(),".","tty",1,"/livox/lidar","frame",0,
                            "unavailable",trusted=True,surveyed=True)
        with self.assertRaises(ValueError):
            job.prepare()
        job.heartbeat=session.time.monotonic()-1
        with self.assertRaisesRegex(ValueError,"display"):
            job._guard()
        job.poll()
        job._guard()
        job.ready.set()
        job.prepare()
        with self.assertRaises(ValueError):
            job.prepare()
        job.stop()
        with self.assertRaises(ValueError):
            job.start()

    @unittest.skipUnless(sys.platform.startswith("linux"),"Linux external mode socket")
    def test_real_child_descriptor(self):
        import select
        with tempfile.TemporaryDirectory() as tmp:
            child=Path(tmp)/"test_bridge"
            child.write_text(f"""#!{sys.executable}
import socket, sys
assert sys.argv[2] == '7'
s=socket.socket(fileno=int(sys.argv[1]))
s.send(b'PRIMING 24 1')
assert s.recv(128).startswith(b'RB1 1 ')
s.send(b'STOP deactivated')
s.recv(128)
""")
            child.chmod(0o700)
            channel=px4_bridge.Channel.spawn(child,7)
            try:
                self.assertTrue(select.select([channel.socket],[],[],3)[0])
                self.assertTrue(channel.fence_health())
                self.assertEqual(channel.mode_id,24)
                channel.send(NS(course=-1.,altitude=80.,eas=9.))
                self.assertTrue(select.select([channel.socket],[],[],3)[0])
                with self.assertRaisesRegex(ValueError,"deactivated"):
                    channel.poll()
            finally:
                channel.close()
            self.assertEqual(channel.process.returncode,0)
