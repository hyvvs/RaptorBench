"""Freshness, setpoint conflicts and SIH host scheduling without an aircraft."""
import os
import struct
from types import SimpleNamespace
import unittest

import mission
import speed_audit
from ulog_timeline import TopicView


class Handoff(unittest.TestCase):
    def setUp(self):
        scope=mission.clock()
        self.timer=scope.__enter__()
        self.addCleanup(scope.__exit__,None,None,None)
        self.channel=SimpleNamespace(state='PRIMING',vehicle='GROUND')

    def publish(self, milliseconds):
        os.pwrite(self.timer.fd,struct.pack("=Q",milliseconds*1_000_000),0)

    def ack(self):
        return struct.unpack("=Q",os.pread(self.timer.fd,8,8))[0]

    def test_grants_never_reverse_or_rewrite_the_measured_clock(self):
        self.publish(1000)
        self.assertEqual(self.timer.monotonic_ns(),1_000_000_000)
        self.assertEqual(self.ack(),1_000_000_000)
        self.timer.paced=True
        self.channel.vehicle='MISSION'
        for stamp,expected in [(1005,1000),(1030,1000),(1045,1015),(1060,1030)]:
            self.publish(stamp)
            self.timer.handoff(self.channel)
            self.assertEqual(self.ack(),expected*1_000_000)
            self.assertEqual(self.timer.monotonic_ns(),stamp*1_000_000)
        self.channel.state='READY'
        self.timer.handoff(self.channel)
        self.assertEqual(self.ack(),1_060_000_000)
        self.channel.state='ACTIVE'
        self.channel.vehicle='SURVEY'
        self.publish(1065)
        self.timer.handoff(self.channel)
        self.assertEqual(self.ack(),1_065_000_000)
        self.publish(1060)
        with self.assertRaisesRegex(RuntimeError,'clock reversed'):
            self.timer.handoff(self.channel)

    def test_partial_telemetry_read_cannot_advance_host_acknowledgement(self):
        self.publish(1000)
        self.timer.monotonic_ns()
        self.publish(1035)
        port=mission.Loopback()
        self.addCleanup(port.socket.close)
        port.gcs=2.
        port.backlog.extend(b'ab')
        self.assertEqual(port.read(1),b'a')
        self.assertEqual(port.read(1),b'b')
        self.assertEqual(self.ack(),1_000_000_000)

    def test_priming_step_tracks_active_window(self):
        # The fixture publishes its new time before checking the grant.
        # With 5 ms steps it can lead the window by one additional tick.
        self.timer.paced=True
        self.channel.vehicle='MISSION'
        for ms in range(1000,1200,5):
            self.publish(ms)
            self.timer.handoff(self.channel)
            self.assertEqual(self.ack()+40_000_000,ms*1_000_000+10_000_000)


class Evidence(unittest.TestCase):
    def test_conflicting_altitudes_cannot_be_substituted(self):
        data={'timestamp':[103235000,103235000],'current.alt':[529.97906494,534.50280762]}
        view=TopicView(SimpleNamespace(get_dataset=lambda name:SimpleNamespace(data=data)))
        with self.assertRaisesRegex(ValueError,'103235000 us .*529.979065 and 534.502808 m'):
            view.read('position_setpoint_triplet')
        self.assertFalse(view.removed)

    def test_validated_gap_includes_ends_and_reports_exact_boundaries(self):
        times=[t for t in range(87535000,88235001,100000)]+[88670000,88735000,88835000]
        def review(start=87.535,end=88.835):
            return speed_audit.samples({'timestamp':times,'calibrated_airspeed_m_s':[12.]*len(times),
                                         'airspeed_source':[1]*len(times)},start,end)
        with self.assertRaisesRegex(ValueError,'435000 us from 88235000 to 88670000 us'):
            review()
        times[8]=88585000
        self.assertEqual(review()['max_gap_ms'],350.)
        times[8]+=1
        with self.assertRaisesRegex(ValueError,'350001 us'):
            review()
        with self.assertRaisesRegex(ValueError,'400000 us from 88835000 to 89235000 us'):
            review(end=89.235)
        with self.assertRaisesRegex(ValueError,'535000 us from 87000000 to 87535000 us'):
            review(start=87.)


if __name__=='__main__':
    unittest.main()
