"""Receive-only PX4 v1.17 fixed-wing launch notifications.

MAVLink EVENT messages can be delayed, repeated or dropped. These messages
describe the launch detector, not motor speed, clearance or permission to
launch. The caller must assess boot-time freshness and sequence ordering.
No command, port or signing configuration is accessed here.

Wire references:
  mavlink/c_library_v2 common/mavlink_msg_event.h
  PX4-Autopilot v1.17.0 platforms/common/include/px4_platform_common/events.h
  src/modules/fw_mode_manager/launchdetection/LaunchDetector.cpp
  src/modules/mavlink/{mavlink_main,mavlink_events}.cpp
"""
from __future__ import annotations

from dataclasses import dataclass
import struct

from pymavlink.dialects.v20 import common


@dataclass(frozen=True)
class Event:
    state: str
    boot_ms: int
    sequence: int
    delay_s: float | None = None


# PX4 events::ID(name) uses component 1 and the low 24 bits of FNV-1a.
_STATES = {
    0x010548C7: "waiting",   # launch_detection_running_info
    0x01EA962B: "detected",  # launch_detection_wait_for_throttle
    0x01B1183A: "bypass",    # launch_detection_no_motor_delay
    0x01DC6403: "enabled",   # launch_detection_enable_motors
}
_EVENT = (410).to_bytes(3, "little")
_EXTRA = bytes([160])
_PREFIX = struct.Struct("<IIHBBB")


def read(m, system: int) -> Event | None:
    """Return a current-format launch event or None for other or invalid packets.

    pymavlink 2.4.50 treats EVENT as UNKNOWN_410. That path supplies a dummy
    header and returns before the usual CRC and signature checks. Inspect the
    original bytes and accept only the standard unsigned broadcast format.
    A CRC checks accidental corruption and does not authenticate a sender.
    """
    if type(system) is not int or not 1 <= system <= 245:
        return None
    try:
        if m.get_type() not in ("UNKNOWN_410", "EVENT"):
            return None
        raw = m.get_msgbuf()
    except (AttributeError, TypeError, ValueError):
        return None
    if not isinstance(raw, (bytes, bytearray)) or not 25 <= len(raw) <= 65:
        return None
    frame = bytes(raw)
    # MAVLink 2 header (10), event fields (13), zero-trimmed arguments
    # (0..40), and checksum (2). No signatures or other frame extensions.
    if (frame[0] != 0xFD or frame[1] + 12 != len(frame) or frame[2:4] != b"\x00\x00"
            or frame[5] != system or frame[6] != common.MAV_COMP_ID_AUTOPILOT1
            or frame[7:10] != _EVENT):
        return None
    if common.x25crc(frame[1:-2] + _EXTRA).crc != int.from_bytes(frame[-2:], "little"):
        return None
    event_id, boot_ms, seq, dest_comp, dest_sys, levels = _PREFIX.unpack_from(frame, 10)
    state = _STATES.get(event_id)
    if state is None or dest_comp or dest_sys or levels != 0x66:
        return None
    args = frame[10 + _PREFIX.size:-2]
    # Only the delayed-motor event carries an argument (one float in seconds).
    delay = None
    if state == "detected":
        delay, = struct.unpack("<f", args[:4].ljust(4, b"\x00"))
        if not 0 < delay <= 10:
            return None
        args = args[4:]
    if any(args):
        return None
    return Event(state, boot_ms, seq, delay)
