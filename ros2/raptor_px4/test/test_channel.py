"""Exercise the actual Python-to-C++ socket pair without ROS or hardware."""
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import time
from types import SimpleNamespace
import unittest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / "app"))
from px4_bridge import Channel


class ChannelRoundTrip(unittest.TestCase):
    def test_external_mode(self):
        self.round_trip(False)

    def test_runway_mode(self):
        self.round_trip(True)

    def round_trip(self, runway):
        with tempfile.TemporaryDirectory() as work:
            peer = Path(work) / "channel_peer"
            subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
                            str(HERE / "channel_peer.cpp"), "-o", str(peer)], check=True)
            child = Channel.spawn(peer, 7, runway=runway)
            seen = set()
            command = SimpleNamespace(course=math.pi, altitude=211.75, eas=15.0)
            try:
                start = time.monotonic()
                with self.assertRaisesRegex(ValueError, "fence_breach_or_stale"):
                    while time.monotonic() - start < 5:
                        child.poll()
                        seen.add((child.state, child.mode_id, child.fence_ok, child.vehicle))
                        if child.fence_ok and child.vehicle in (None, "MISSION", "SURVEY"):
                            child.send(command)
                        time.sleep(.06)
            finally:
                child.close()
            self.assertEqual(child.process.returncode, 0)
            if runway:
                self.assertIn(("PRIMING", 24, True, "GROUND"), seen)
            for state, phase in (("PRIMING", "MISSION"), ("READY", "MISSION"), ("ACTIVE", "SURVEY")):
                self.assertIn((state, 24, True, phase if runway else None), seen)
            self.assertIn("fence_breach_or_stale", child.failure)


if __name__ == "__main__":
    unittest.main()
