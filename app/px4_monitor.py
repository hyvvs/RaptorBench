"""Receive selected PX4 messages on a local serial device. No vehicle commands.

MAVLink v1/v2 parsing comes from pymavlink's common dialect. The parser is
constructed without an output stream. No mavutil connection, heartbeat
transmission, location storage, raw packet log or change to vehicle settings.
All freshness checks use the computer's monotonic receipt clock.
"""
from __future__ import annotations

from collections import deque
import math
import threading
import time

# Display limits, not autopilot parameters.
HEARTBEAT_SECS, SPEED_SECS, ATTITUDE_SECS = 3.0, 1.0, 0.5
FIELDS = ("px4_link", "px4_system_id", "px4_heartbeat_age_ms", "px4_armed",
          "px4_roll_deg", "px4_pitch_deg", "px4_attitude_age_ms",
          "px4_hud_ground_mps", "px4_hud_air_mps", "px4_hud_age_ms")


def empty(status):
    return dict.fromkeys(FIELDS) | {"px4_link":status}


def ports():
    """Only enumerate local devices. Do not probe a device or persist its name."""
    from serial.tools import list_ports
    return sorted({item.device for item in list_ports.comports() if item.device})


def _number(x, nonnegative=False):
    if not math.isfinite(x) or (nonnegative and x < 0):
        return None
    return round(x, 4)


def _latest(q, when, limit):
    for point in reversed(q):
        if point[0] <= when:
            return point if when - point[0] <= limit else None
    return None


class Monitor:
    """One PX4 autopilot per port. A second PX4 requires a fresh session."""

    def __init__(self):
        from pymavlink.dialects.v20 import common
        self.dialect = common
        self.parser = common.MAVLink(None)
        self.parser.robust_parsing = True
        self._lock = threading.Lock()
        self._heartbeat = deque(maxlen=32)
        self._attitude = deque(maxlen=512)
        self._speed = deque(maxlen=128)
        self._system = None
        self._conflict = False
        self._last = -1.

    def ingest(self, chunk, receipt_s):
        """One reader thread only. No raw bytes survive beyond parsing partial messages."""
        if not math.isfinite(receipt_s) or receipt_s < 0 or receipt_s < self._last:
            raise ValueError("Invalid host receipt clock.")
        self._last = receipt_s
        messages = self.parser.parse_buffer(chunk) or ()
        d = self.dialect
        with self._lock:
            for packet in messages:
                what = packet.get_type()
                if what not in ("HEARTBEAT","VFR_HUD","ATTITUDE") or self._conflict:
                    continue
                system = packet.get_srcSystem()
                if packet.get_srcComponent() != d.MAV_COMP_ID_AUTOPILOT1 or not 1 <= system <= 255:
                    continue
                if what == "HEARTBEAT":
                    if packet.autopilot != d.MAV_AUTOPILOT_PX4 or packet.type == d.MAV_TYPE_GCS:
                        continue
                    if self._system is not None and system != self._system:
                        self._conflict = True
                        break
                    self._system = system
                    if not _latest(self._heartbeat, receipt_s, HEARTBEAT_SECS):
                        self._attitude.clear()
                        self._speed.clear()
                    self._heartbeat.append((receipt_s, int(bool(packet.base_mode & d.MAV_MODE_FLAG_SAFETY_ARMED))))
                    continue
                if system != self._system or not _latest(self._heartbeat,receipt_s,HEARTBEAT_SECS):
                    continue
                if what == "ATTITUDE":
                    roll = _number(math.degrees(packet.roll))
                    pitch = _number(math.degrees(packet.pitch))
                    valid = roll is not None and pitch is not None and abs(roll)<=180.01 and abs(pitch)<=90.01
                    self._attitude.append((receipt_s, roll if valid else None, pitch if valid else None))
                if what == "VFR_HUD":
                    self._speed.append((receipt_s, _number(packet.groundspeed, True),
                                        _number(packet.airspeed, True)))

    def snapshot(self, when):
        """Last available samples at or before frame receipt, never later ones."""
        if not math.isfinite(when) or when < 0:
            raise ValueError("Invalid frame time.")
        with self._lock:
            if self._conflict:
                return empty("multiple_px4")
            beat = _latest(self._heartbeat, when, HEARTBEAT_SECS)
            if beat is None:
                expired = self._heartbeat and self._heartbeat[0][0] <= when
                return empty("stale" if expired else "waiting")
            row = empty("receiving")
            row.update(px4_system_id=self._system, px4_armed=beat[1],
                       px4_heartbeat_age_ms=round((when-beat[0])*1000,2))
            angles = _latest(self._attitude, when, ATTITUDE_SECS)
            hud = _latest(self._speed, when, SPEED_SECS)
            if angles and angles[1] is not None:
                row.update(px4_roll_deg=angles[1], px4_pitch_deg=angles[2],
                           px4_attitude_age_ms=round((when-angles[0])*1000,2))
            if hud and any(x is not None for x in hud[1:]):
                row.update(px4_hud_ground_mps=hud[1], px4_hud_air_mps=hud[2],
                           px4_hud_age_ms=round((when-hud[0])*1000,2))
            return row


class Receiver:
    """A manually opened USB serial session. It never reconnects automatically."""

    def __init__(self, device):
        if not device or device not in ports():
            raise ValueError("Choose a currently listed controller port. Refresh after plugging in USB.")
        self._device = device
        self._data = Monitor()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._read, daemon=True, name="PX4 read only")
        self.problem = ""
        self._opened = False
        self._thread.start()

    @property
    def alive(self):
        return self._thread.is_alive()

    def _read(self):
        try:
            import serial
            with serial.Serial(self._device, baudrate=115200, timeout=.05,
                               write_timeout=0, xonxoff=False, rtscts=False) as port:
                port.reset_input_buffer()
                self._opened = True
                while not self._stop.is_set():
                    available = port.in_waiting
                    if available > 32768:
                        self.problem = "Serial data backed up. Reconnect before using new readings."
                        break
                    chunk = port.read(min(4096, max(1,available)))
                    if chunk:
                        self._data.ingest(chunk,time.monotonic())
        except Exception as exc:
            self.problem = ("USB disconnected or busy. Close other serial tools and reconnect. "
                            f"({type(exc).__name__})")
        finally:
            self._opened = False

    def snapshot(self, when=None):
        if self._stop.is_set():
            return empty("off")
        if self.problem:
            return empty("error")
        if not self._opened:
            return empty("opening")
        return self._data.snapshot(time.monotonic() if when is None else when)

    def close(self):
        self._stop.set()
        self._thread.join(.4)


def status_text(row, problem=""):
    """Human-readable display without claiming GPS or pitot measurements are valid."""
    state = row["px4_link"]
    if state != "receiving":
        return {"error":problem or "Check the USB cable and reconnect.",
                "off":"Optional USB monitor  ·  no controller connected",
                "opening":"Opening the selected USB port…",
                "waiting":"Listening for PX4. No heartbeat yet. Check USB streaming if this persists.",
                "stale":"Heartbeat expired. Check the controller connection.",
                "multiple_px4":"Multiple PX4 IDs. Disconnect and use one controller."}.get(state,"Telemetry unavailable")
    def fmt(field):
        x = row[field]
        return "—" if x is None else f"{x:.1f}"
    return (f"PX4 #{row['px4_system_id']}  ·  {'ARMED' if row['px4_armed'] else 'Disarmed'}"
            f"  ·  Roll {fmt('px4_roll_deg')}°   Pitch {fmt('px4_pitch_deg')}°"
            f"  ·  Reported ground / air {fmt('px4_hud_ground_mps')} / {fmt('px4_hud_air_mps')} m/s")


def run_console():
    """Interactive link check without a camera or a desktop display."""
    available = ports()
    if not available:
        print("No local serial port found. Connect a powered PX4 board by a data-capable USB cable.")
        return
    print("PX4 bench check. No battery, motors, servos or propeller connected. No commands sent.")
    for i, device in enumerate(available,1):
        print(i, device)
    raw = input("Choose the PX4 port number, or press Enter to cancel. ").strip()
    if not raw.isdecimal() or not 1 <= int(raw) <= len(available):
        return
    receiver = Receiver(available[int(raw)-1])
    try:
        print("Press Ctrl+C to finish. Speed readings are unverified.")
        previous = ""
        while True:
            status = status_text(receiver.snapshot(), receiver.problem)
            if status != previous:
                print(status, flush=True)
                previous = status
            if receiver.problem:
                break
            time.sleep(.25)
    except KeyboardInterrupt:
        pass
    finally:
        receiver.close()


if __name__ == "__main__":
    run_console()
