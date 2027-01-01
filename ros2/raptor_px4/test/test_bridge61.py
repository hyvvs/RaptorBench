"""Cross-language fault tests on private Unix sockets. No ROS, PX4 or device."""
import math
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
from types import SimpleNamespace
import unittest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / "app"))
from px4_bridge import Channel


class OneWrite:
    """Apply one deliberate transport failure after Python serializes the packet."""
    def __init__(self, sock, change):
        self.socket = sock
        self.change = change
        self.original = None

    def send(self, packet):
        if self.original is not None:
            return self.socket.send(packet)
        self.original = packet
        changed = self.change(packet)
        if changed is not None:
            if self.socket.send(changed) != len(changed):
                raise IOError("Incomplete test datagram")
        return len(packet)

    def __getattr__(self, key):
        return getattr(self.socket, key)


@unittest.skipUnless(sys.platform.startswith("linux"), "Linux companion socket")
class BridgeFaults(unittest.TestCase):
    command = SimpleNamespace(course=math.pi, altitude=211.75, eas=15.)

    @classmethod
    def setUpClass(cls):
        directory = tempfile.TemporaryDirectory()
        cls.addClassCleanup(directory.cleanup)
        cls.peer = Path(directory.name) / "channel_peer"
        subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Wpedantic", "-Werror",
                        str(HERE / "channel_peer.cpp"), "-o", str(cls.peer)], check=True)

    def connect(self, *, runway=False, active=False):
        child = Channel.spawn(self.peer, 7, runway=runway)
        self.addCleanup(child.close)
        deadline = time.monotonic()+4.
        while time.monotonic() < deadline:
            child.poll()
            if child.fence_ok and child.vehicle in (None, "MISSION", "SURVEY"):
                if child.active:
                    self.assertTrue(active)
                    self.assertEqual(child.vehicle, "SURVEY" if runway else None)
                    self.assertGreater(child.seq, 1)
                    return child
                child.send(self.command)
                if not active:
                    self.assertEqual(child.state, "PRIMING")
                    self.assertEqual(child.seq, 1)
                    return child
            time.sleep(.04)
        self.fail("Peer did not reach the requested test phase")

    def latched(self, child, message):
        seq = child.seq
        # The next write must see a pending rejection before publishing again.
        with self.assertRaises(ValueError) as first:
            child.send(self.command)
        self.assertEqual(str(first.exception), message)
        for action in (child.poll, child.fence_health, lambda: child.send(self.command)):
            with self.assertRaises(ValueError) as again:
                action()
            self.assertEqual(str(again.exception), message)
        self.assertEqual(child.failure, message)
        self.assertEqual(child.seq, seq)

    def stopped(self, child, reason):
        # The peer returns 0 only for the older scripted fence test. An injected
        # early stop must return 1, plus the specific protocol reason on the wire.
        self.assertEqual(child.process.wait(timeout=2.), 1)
        self.latched(child, "PX4 bridge stopped. " + reason)

    def test_automatic_active_dropped_packet_before_next_valid_packet(self):
        child = self.connect(runway=True, active=True)
        seq = child.seq
        child.socket = loss = OneWrite(child.socket, lambda _: None)
        child.send(self.command)
        self.assertEqual(int(loss.original.split()[1]), seq+1)
        child.send(self.command)
        self.assertEqual(child.seq, seq+2)
        self.stopped(child, "sequence_error")

    def test_active_shutdown_of_writing_half_preserves_stop_reason(self):
        child = self.connect(active=True)
        child.socket.shutdown(socket.SHUT_WR)
        self.stopped(child, "controller_disconnected")

    def test_delayed_timestamp_does_not_restart_the_prestream(self):
        child = self.connect(runway=True)
        def delayed(packet):
            fields = packet.split()
            fields[2] = str(int(fields[2])-1_000_000_000).encode("ascii")
            return b" ".join(fields)
        child.socket = OneWrite(child.socket, delayed)
        child.send(self.command)
        self.stopped(child, "timestamp_error")
        self.assertIsNone(child.activated)

    def test_oversized_datagram_rejected_before_activation(self):
        child = self.connect()
        child.socket = OneWrite(child.socket, lambda packet: packet.ljust(300, b" "))
        child.send(self.command)
        self.stopped(child, "bad_packet")
        self.assertIsNone(child.activated)

    def test_companion_stall_detected_independently_on_both_sides(self):
        child = self.connect()
        # Leave the producer idle. Its own deadline takes priority over
        # queued PRIMING and STOP reports on the next attempted transmission.
        self.assertEqual(child.process.wait(timeout=2.), 1)
        self.latched(child, "Guidance or bridge status timeout.")
        replies = []
        for _ in range(10):
            data = child.socket.recv(128)
            if not data:
                break
            replies.append(data)
        self.assertEqual(replies[-1:], [b"STOP guidance_timeout"])
        self.assertTrue(all(r.startswith(b"PRIMING ") for r in replies[:-1]))
        self.assertIsNone(child.activated)

    def test_automatic_peer_exit_without_stop_packet(self):
        child = self.connect(runway=True, active=True)
        child.process.terminate()
        self.assertLess(child.process.wait(timeout=2.), 0)
        self.latched(child, "PX4 bridge disconnected or truncated reply.")


if __name__ == "__main__":
    unittest.main()
