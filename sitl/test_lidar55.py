"""Exercise the synthetic optical geometry and the production Livox readers."""
import json
import unittest
from unittest.mock import patch

import numpy as np

if __package__:
    from . import lidar55 as replay
else:
    import lidar55 as replay


class LidarReplay(unittest.TestCase):
    def test_external_ray_entry(self):
        x = np.array([1., -1., 0.])
        y = np.array([0., 0., 1.])
        with np.errstate(divide="ignore", invalid="ignore"):
            t = replay._entry(x*x+y*y, 15.*x, 15.**2-.17**2)
        self.assertAlmostEqual(t[0], 14.83)
        self.assertTrue(np.all(np.isinf(t[1:])))

    def test_tilted_fan_recovers_level_geometry(self):
        rays, true, roll, pitch = replay._rays(np.random.default_rng(42), "ridge")
        self.assertNotEqual(0., roll*pitch)
        radius, z, bearing = replay.scan._level(rays, roll, pitch)
        az = (bearing-.5)*np.pi/36
        recovered = np.stack((radius*np.cos(az), radius*np.sin(az), z))
        np.testing.assert_allclose(recovered, true, atol=1e-12)

    def test_visibility_controls(self):
        reference, blind, weak, empty = [replay.audit(i) for i in (0, 1, 2, 9)]
        for row in (reference, blind, weak, empty):
            self.assertEqual(row["outcome"], "PASS", row)
            self.assertIsNone(row["hazard"])
        self.assertEqual(reference["evidence"]["known"], 72)
        self.assertLess(blind["evidence"]["known"], 72)
        self.assertEqual(blind["evidence"]["forward_m"], 0.)
        self.assertGreater(weak["evidence"]["tagged"], 0)
        self.assertEqual(weak["evidence"]["known"], 0)
        self.assertGreater(empty["evidence"]["nulls"], 0)
        self.assertIsNone(empty["evidence"]["contact_m"])

    def test_wire_can_be_missed_and_tagged_wire_vetoes(self):
        wire, gap = [replay.audit(i) for i in (26, 27)]
        self.assertEqual(wire["hazard"], "seen")
        self.assertGreater(wire["evidence"]["tagged"], 0)
        self.assertGreater(wire["evidence"]["intersections"], 0)
        self.assertLess(wire["evidence"]["contact_m"], 17.)
        self.assertEqual(gap["hazard"], "missed")
        self.assertEqual(gap["evidence"]["intersections"], 0)
        self.assertEqual(gap["evidence"]["forward_m"], 0.)
        self.assertIsNone(gap["evidence"]["contact_m"])
        self.assertEqual(gap["outcome"], "PASS")

    def test_timing_faults_and_obstacles(self):
        for i, event in enumerate(replay.EVENTS):
            seed = i*30 + (i % 3)*10 + (3, 4, 5, 8)[i % 4]
            row = replay.audit(seed)
            self.assertEqual(row["event"], event)
            self.assertEqual(row["outcome"], "PASS", row)
            self.assertEqual(row["hazard"], "seen")
            evidence = row["evidence"]
            self.assertTrue(evidence["startup"] and evidence["transport"])
            self.assertLess(evidence["forward_m"], evidence["contact_m"])

    def test_unexpected_error_is_reported(self):
        with patch.object(replay.scan, "evidence", side_effect=ValueError("test rejection")):
            row = replay.audit(4)
        self.assertEqual(row["outcome"], "FAIL")
        self.assertEqual(row["evidence"]["error"], "test rejection")
        with patch.object(replay, "_transport", return_value=False):
            row = replay.audit(4)
        self.assertEqual(row["outcome"], "FAIL")
        self.assertFalse(row["evidence"]["transport"])

    def test_seed_and_json(self):
        for seed in (-2, 1.4, False):
            with self.assertRaises(ValueError):
                replay.audit(seed)
        row = replay.audit(4747)
        self.assertEqual(row, replay.audit(4747))
        self.assertEqual(row, json.loads(json.dumps(row, allow_nan=False)))


if __name__ == "__main__":
    unittest.main()
