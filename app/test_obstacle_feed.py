"""Synthetic MAVLink 2 scanner tests. No devices or flight outputs."""
from dataclasses import FrozenInstanceError
import threading
import time
import unittest
from unittest.mock import patch

from pymavlink.dialects.v20 import common as mav

if __package__:
    from .obstacle_feed import Feed, _Stream
else:
    from obstacle_feed import Feed, _Stream


def packet(i, *, seq=None, system=9, component=15, **kw):
    fields = dict(time_usec=1000000+100000*i, sensor_type=0,
                  distances=[5001]*72, increment=5, min_distance=10,
                  max_distance=5000, angle_offset=-180., frame=mav.MAV_FRAME_BODY_FRD)
    fields.update(kw)
    codec = mav.MAVLink(None, srcSystem=system, srcComponent=component)
    codec.seq = (i if seq is None else seq) % 256
    return mav.MAVLink_obstacle_distance_message(**fields).pack(codec)


def ready():
    s = _Stream()
    s.ingest(packet(0), 11.)
    s.ingest(packet(1), 11.1)
    return s


class Sweeps(unittest.TestCase):
    def test_partial_frames_and_ranges(self):
        s = _Stream()
        data = packet(0, seq=255)
        s.ingest(data[:38], 3.21)
        s.ingest(data[38:], 3.22)
        with self.assertRaisesRegex(ValueError, "second"):
            s.snapshot(3.22)
        ranges = [0, 7, 10, 1245, 5000, 5001, 65535] + [900]*65
        s.ingest(packet(1, seq=0, distances=ranges, increment=1, increment_f=5.), 3.32)
        scan = s.snapshot(3.33)
        self.assertEqual(scan.ranges[:7], (0.,0.,.1,12.45,50.,50.,None))
        self.assertEqual((scan.max_m, scan.min_m, scan.offset_deg), (50.,.1,-180.))
        self.assertEqual(scan.time_usec, 1100000)
        self.assertEqual(scan.received, 3.32)
        with self.assertRaises(FrozenInstanceError):
            scan.received = 1

    def test_invalid_frame_expires_and_must_recover(self):
        for kwargs in (dict(frame=0),dict(increment=6),dict(increment_f=-5),
                       dict(angle_offset=float('nan')),dict(max_distance=65534),
                       dict(min_distance=5000),dict(distances=[5002]*72)):
            with self.subTest(kwargs=kwargs):
                s = ready()
                s.ingest(packet(2, **kwargs), 11.2)
                with self.assertRaises(ValueError):
                    s.snapshot(11.2)
                s.ingest(packet(3), 11.3)
                with self.assertRaises(ValueError):
                    s.snapshot(11.3)
                s.ingest(packet(4), 11.4)
                self.assertGreater(s.snapshot(11.4).generation, 0)

    def test_stream_disruptions_latch(self):
        for kw in (dict(system=2),dict(component=3),dict(component=0),
                   dict(time_usec=1),dict(time_usec=0),dict(time_usec=1100000),
                   dict(time_usec=999999999),dict(angle_offset=15.),dict(max_distance=6200)):
            with self.subTest(kw=kw):
                s = ready()
                s.ingest(packet(2,**kw),11.2)
                with self.assertRaises(ValueError):
                    s.snapshot(11.2)
                with self.assertRaises(ValueError):
                    s.ingest(packet(3),11.3)

    def test_missed_packet_and_latency(self):
        for value in (packet(2,seq=3), packet(2,time_usec=1460000)):
            s=ready()
            s.ingest(value,11.2)
            with self.assertRaises(ValueError):
                s.snapshot(11.2)
        s=ready()
        s.ingest(packet(2)+packet(3),11.3)
        with self.assertRaisesRegex(ValueError, "queued"):
            s.snapshot(11.3)

    def test_expiry_without_poll_and_recovery(self):
        for check in (True,False):
            s = ready()
            if check:
                with self.assertRaisesRegex(ValueError, "stale"):
                    s.snapshot(11.46)
            s.ingest(packet(6,seq=2),11.6)
            s.ingest(packet(7,seq=3),11.7)
            self.assertGreater(s.snapshot(11.8).generation,0)

    def test_crc_and_host_clock_fail_closed(self):
        s = ready()
        bad = bytearray(packet(2))
        bad[45] ^= 1
        s.ingest(bad,11.2)
        with self.assertRaisesRegex(ValueError,"Invalid"):
            s.snapshot(11.2)
        for when in (float("nan"),10.9):
            with self.assertRaisesRegex(ValueError,"clock"):
                ready().snapshot(when)

    def test_unknown_latches_loss_of_coverage(self):
        s=ready()
        s.ingest(packet(2,distances=[65535]*72),11.2)
        self.assertEqual(s.snapshot(11.2).ranges, (None,)*72)
        s.ingest(packet(3),11.3)
        self.assertGreater(s.snapshot(11.3).generation,0)


class FakePort:
    def __init__(self, chunks):
        self.chunks=list(chunks)
        self.cleared=False
        self.closed=threading.Event()

    def __enter__(self):
        return self

    def __exit__(self,*_):
        self.closed.set()

    def reset_input_buffer(self):
        self.cleared=True

    @property
    def in_waiting(self):
        if self.chunks and self.chunks[0] is None:
            raise OSError("Unplugged")
        return len(self.chunks[0]) if self.chunks else 0

    def read(self,n):
        if self.chunks:
            return self.chunks.pop(0)
        time.sleep(.005)
        return b""


class FeedTest(unittest.TestCase):
    def test_read_only_session(self):
        port=FakePort([packet(0),packet(1)])
        feed=Feed("fake")
        with self.assertRaises(ValueError):
            feed.snapshot()
        with patch("serial.Serial", return_value=port) as serial:
            feed.start()
            try:
                end=time.monotonic()+2
                while True:
                    try:
                        scan=feed.snapshot()
                        break
                    except ValueError:
                        if time.monotonic() > end:
                            raise
                        time.sleep(.002)
                self.assertEqual(scan.time_usec,1100000)
                self.assertTrue(port.cleared)
                self.assertEqual(serial.call_args.kwargs["baudrate"],115200)
                with self.assertRaises(ValueError):
                    feed.start()
            finally:
                feed.close()
        self.assertTrue(port.closed.is_set())
        with self.assertRaises(ValueError):
            feed.snapshot()
        with self.assertRaises(ValueError):
            feed.start()
        feed.close()

    def test_backlog_and_disconnect(self):
        for chunks,error in (([bytes(400)],"backlog"),([packet(0),packet(1),None],"unavailable")):
            port=FakePort(chunks)
            feed=Feed("fake")
            with patch("serial.Serial", return_value=port):
                feed.start()
                try:
                    self.assertTrue(port.closed.wait(2))
                    feed._thread.join(.4)
                    with self.assertRaisesRegex(ValueError,error):
                        feed.snapshot()
                finally:
                    feed.close()


if __name__=="__main__":
    unittest.main()
