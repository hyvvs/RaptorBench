"""PX4 launch EVENT decoding against MAVLink 2 packets, without a device."""
import struct
import unittest

try:
    from pymavlink.dialects.v20 import common
except ImportError:
    common = None
else:
    if __package__:
        from . import launch_event as launch
    else:
        import launch_event as launch


class Packet:
    """Frame view for negative cases that even pymavlink would discard."""

    def __init__(self, raw, kind="UNKNOWN_410"):
        self.raw, self.kind = raw, kind

    def get_type(self):
        return self.kind

    def get_msgbuf(self):
        return self.raw


def frame(*, name="launch_detection_running_info", system=7, component=1,
          target=0, destination=0, boot=41234123, seq=65532, flags=0,
          compat=0, msg=410, args=b"", level=0x66, extra=160):
    value = 2166136261
    for ch in name.encode("ascii"):
        value = (value ^ ch) * 16777619 & 0xFFFFFFFF
    event_id = 0x01000000 | (value & 0xFFFFFF)
    payload = struct.pack("<IIHBBB", event_id, boot, seq, destination, target, level) + args
    data = bytes([len(payload), flags, compat, 18, system, component]) + msg.to_bytes(3, "little") + payload
    crc = common.x25crc(data + bytes([extra])).crc
    return b"\xfd" + data + struct.pack("<H", crc)


@unittest.skipIf(common is None, "Install requirements-px4.txt for packet tests")
class TestLaunchEvent(unittest.TestCase):
    def test_fragmented_and_concatenated_wire_events(self):
        # Independent wire fixtures. Header packet seq 18 differs from the event seq.
        packets = [
            ("waiting", "fd0d00001207019a0100c7480501cb2e7502fcff000066a9bc"),
            ("detected", "fd1100001207019a01002b96ea01cb2e7502fcff0000660000403fa2ff"),
            ("bypass", "fd0d00001207019a01003a18b101cb2e7502fcff0000661fc4"),
            ("enabled", "fd0d00001207019a01000364dc01cb2e7502fcff0000661c67"),
        ]
        wire = b"".join(bytes.fromhex(raw) for _, raw in packets)
        parser = common.MAVLink(None)
        self.assertFalse(parser.parse_buffer(wire[:8]))
        messages = parser.parse_buffer(wire[8:])
        self.assertEqual(len(messages), len(packets))
        for m, (state, _) in zip(messages, packets):
            if m.get_type() == "UNKNOWN_410":
                self.assertEqual((m.get_srcSystem(), m.get_srcComponent()), (0, 0))
            self.assertEqual(launch.read(m, 7), launch.Event(state, 41234123, 65532, .75 if state=="detected" else None))
        self.assertIsNone(parser.file)

    def test_trailing_zeroes_sequence_and_clock_wrap(self):
        for name, state, arg in (
            ("launch_detection_running_info", "waiting", b""),
            ("launch_detection_wait_for_throttle", "detected", struct.pack("<f", .75)),
            ("launch_detection_no_motor_delay", "bypass", b""),
            ("launch_detection_enable_motors", "enabled", b""),
        ):
            for boot, seq in ((0xFFFFFFFF, 0xFFFF), (0, 0)):
                raw = frame(name=name, args=arg.ljust(40, b"\0"), boot=boot, seq=seq)
                self.assertEqual(launch.read(Packet(raw, "EVENT"), 7), launch.Event(state, boot, seq, .75 if state=="detected" else None))

    def test_no_corrupt_or_unexpected_frames(self):
        raw = frame()
        damaged = bytearray(raw)
        damaged[14] ^= 0x08
        for wrong in [None, object(), Packet(None), Packet("bytes"), Packet(raw, "BAD_DATA"),
                      Packet(raw[:9]), Packet(raw[:-1]), Packet(raw + b"\0"), Packet(damaged),
                      Packet(b"\xfe" + raw[1:]), Packet(frame(flags=1) + bytes(13))]:
            self.assertIsNone(launch.read(wrong, 7))
        for patch in [dict(system=8), dict(component=2), dict(target=7), dict(destination=1),
                      dict(name="unrelated_event"), dict(msg=411), dict(extra=0),
                      dict(flags=2), dict(compat=1), dict(level=0x55),
                      dict(args=b"x"), dict(args=bytes(41))]:
            with self.subTest(patch=patch):
                self.assertIsNone(launch.read(Packet(frame(**patch)), 7))
        for system in (0, 246, 7.0, True, None):
            self.assertIsNone(launch.read(Packet(raw), system))

    def test_invalid_motor_delay_is_not_evidence(self):
        for delay in (0.0, -1.0, 11., float("nan"), float("inf")):
            raw = frame(name="launch_detection_wait_for_throttle", args=struct.pack("<f", delay))
            self.assertIsNone(launch.read(Packet(raw), 7))


if __name__ == "__main__":
    unittest.main()
