"""One independent MAVLink 2 scanner on a receive-only serial stream.

Scan bins are 5 degrees clockwise from offset_deg in body FRD, with 0 degrees
straight ahead. None is unknown. A no-return bin is capped at max_m. This is
one sensor plane, with no inference about unseen space, motion or height.

Time checks compare elapsed intervals, never absolute time across clocks.
Receipt time cannot bound baseline sensor latency or prove acquisition time.
Generation changes invalidate prior permissions even if the stream recovers.
A changed source, calibration or clock fault requires a new Feed instance.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import threading
import time

from pymavlink.dialects.v20 import common as mav


MAX_AGE = 0.35
# A full MAVLink 2 OBSTACLE_DISTANCE frame takes 179 bytes without signing.
MAX_QUEUE = 256


@dataclass(frozen=True)
class Scan:
    received: float
    time_usec: int
    offset_deg: float
    ranges: tuple[float | None, ...]
    max_m: float
    min_m: float
    generation: int
    ordinal: int = 0


def _decode(m):
    if m.get_msgbuf()[0] != 0xfd or m.frame != mav.MAV_FRAME_BODY_FRD:
        raise ValueError("Scanner requires MAVLink 2 in the vehicle body FRD frame.")
    step = m.increment_f if m.increment_f != 0 else m.increment
    if step != 5 or len(m.distances) != 72:
        raise ValueError("Scanner requires 72 clockwise sectors of 5 degrees each.")
    if not math.isfinite(m.angle_offset) or abs(m.angle_offset) > 360:
        raise ValueError("Check scanner angle offset.")
    lo, hi = m.min_distance, m.max_distance
    # Reserve separate encodings for no return (hi+1) and unknown (65535).
    if not 0 <= lo < hi < 65534:
        raise ValueError("Invalid scanner measurement limits.")
    values = []
    for cm in m.distances:
        if cm == 65535:
            values.append(None)
        elif cm > hi+1:
            raise ValueError("Scanner value exceeds its declared range.")
        elif cm < lo:
            values.append(0.)
        else:
            values.append(min(cm, hi)/100.)
    return (m.angle_offset, lo, hi, m.sensor_type), tuple(values)


class _Stream:
    """Single writer. Feed holds its lock across each complete batch."""
    def __init__(self):
        self.parser = mav.MAVLink(None)
        self.parser.robust_parsing = True
        self.source = self.config = self.seq = None
        self.first = self.previous = self.latest = None
        self.last_host = None
        self.generation = 0
        self.ordinal = 0
        self.problem = "Waiting for two consecutive scanner sweeps."
        self.fatal = None

    def _gap(self, why):
        self.generation += 1
        self.latest = None
        self.problem = why

    def fail(self, why):
        if not self.fatal:
            self._gap(why)
            self.fatal = why

    def _time(self, now):
        if not math.isfinite(now) or now < 0 or (self.last_host is not None and now < self.last_host):
            self.fail("Scanner host clock error. Reconnect.")
        if self.fatal:
            raise ValueError(self.fatal)
        self.last_host = now
        if self.latest is not None and now - self.latest.received > MAX_AGE:
            self._gap("Scanner data stale. Wait for fresh sweeps.")

    def ingest(self, data, now):
        self._time(now)
        packets = self.parser.parse_buffer(data) or ()
        scanned = False
        for m in packets:
            kind = m.get_type()
            if kind == "BAD_DATA":
                self._gap("Invalid scanner packet. Check the sensor connection.")
                continue
            source = m.get_srcSystem(), m.get_srcComponent()
            if 0 in source or self.source not in (None, source):
                self.fail("Unexpected scanner source. Use one dedicated device and reconnect.")
                return
            self.source = source
            if self.seq is not None and m.get_seq() != (self.seq+1) % 256:
                self._gap("Missing scanner packets. Check serial throughput.")
            self.seq = m.get_seq()
            if kind != "OBSTACLE_DISTANCE":
                continue
            if scanned:
                self.fail("Scanner frames queued together. Check latency and reconnect.")
                return
            scanned = True
            stamp = m.time_usec
            if not stamp or (self.previous is not None and stamp <= self.previous):
                self.fail("Scanner timestamp missing, repeated or reversed. Reconnect.")
                return
            if self.first is None:
                self.first = now, stamp
            if abs((now-self.first[0]) - (stamp-self.first[1])/1e6) > MAX_AGE:
                self.fail("Scanner and host intervals diverged. Check buffering and reconnect.")
                return
            if self.previous is not None and stamp-self.previous > 350000:
                self._gap("Gap between scanner acquisitions. Wait for fresh sweeps.")
            self.previous = stamp
            try:
                config, ranges = _decode(m)
            except ValueError as exc:
                self._gap(str(exc))
                continue
            if self.config not in (None, config):
                self.fail("Scanner configuration changed. Recheck alignment and reconnect.")
                return
            self.config = config
            if self.latest is not None and any(before is not None and after is None
                                               for before, after in zip(self.latest.ranges, ranges)):
                # Latch a loss of coverage, even if another frame arrives before polling.
                self.generation += 1
            self.problem = "" if self.latest is not None else "Waiting for a second fresh scanner sweep."
            offset, lo, hi, _ = config
            self.ordinal += 1
            self.latest = Scan(now, stamp, offset, ranges, hi/100., lo/100., self.generation,self.ordinal)

    def snapshot(self, now):
        self._time(now)
        if self.problem:
            raise ValueError(self.problem)
        return self.latest


class Feed:
    """Read one scanner. No automatic reconnect, no messages sent to any device."""
    def __init__(self, device):
        if not isinstance(device, str) or not device.strip():
            raise ValueError("Choose the independent scanner serial port.")
        self.device = device
        self._stream = _Stream()
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None

    def start(self):
        with self._lock:
            if self._thread is not None or self._stop.is_set():
                raise ValueError("Open a new scanner session.")
            self._thread = threading.Thread(target=self._read, name="Range scanner", daemon=True)
            self._thread.start()

    def _read(self):
        try:
            import serial
            with serial.Serial(self.device, baudrate=115200, timeout=.02, write_timeout=0,
                               xonxoff=False, rtscts=False) as port:
                port.reset_input_buffer()
                while not self._stop.is_set():
                    available = port.in_waiting
                    if available > MAX_QUEUE:
                        with self._lock:
                            self._stream.fail("Scanner serial backlog. Check throughput and reconnect.")
                        break
                    data = port.read(max(1, available))
                    with self._lock:
                        self._stream.ingest(data, time.monotonic())
                        if self._stream.fatal:
                            break
        except Exception as exc:
            with self._lock:
                self._stream.fail(f"Scanner unavailable ({type(exc).__name__}). Check the port and reconnect.")

    def snapshot(self):
        with self._lock:
            if self._thread is None or self._stop.is_set():
                raise ValueError("Scanner is not connected.")
            return self._stream.snapshot(time.monotonic())

    def close(self):
        with self._lock:
            self._stop.set()
            thread = self._thread
        if thread is not None and thread.is_alive():
            thread.join(timeout=.5)
