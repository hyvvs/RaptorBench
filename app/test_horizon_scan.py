"""Synthetic positive rays. No scanner, command path or flight needed."""
from dataclasses import FrozenInstanceError, replace
import math
import unittest

import numpy as np

if __package__:
    from . import horizon_scan as scan
    from .livox_input import Cloud
else:
    import horizon_scan as scan
    from livox_input import Cloud


def fixture(points, tags=None):
    points = np.array(points, float).reshape(-1, 3)
    return Cloud(points, np.zeros(len(points), np.uint8) if tags is None
                 else np.array(tags, np.uint8), 100., 1_000_000_000, .099, 1, 0)


def rays(azimuth, slopes, radius=40.):
    return [(radius * math.cos(math.radians(a)), -radius * math.sin(math.radians(a)), radius * s)
            for a in azimuth for s in slopes]


def assess(cloud, **overrides):
    args = dict(roll=0., pitch=0., now=100.010, max_m=30., half_height_m=1.,
                cell_m=2., uncertainty_m=0., start_m=10.)
    return scan.evidence(cloud, **(args | overrides))


def ring():
    return rays(np.arange(0, 360, 1.25) + .625, np.arange(-.16, .161, .01))


class Rays(unittest.TestCase):
    def test_ring_and_sectors(self):
        full = assess(fixture(ring()))
        self.assertEqual(full.known, 72)
        self.assertEqual(full.ranges, (28.,) * 72)
        self.assertAlmostEqual(full.nearest_m, 40.)
        with self.assertRaises(FrozenInstanceError):
            full.known = 12

        right = assess(fixture(rays([89., 91.], np.arange(-.16, .161, .01))))
        self.assertEqual(right.known, 1)
        self.assertEqual(right.ranges[18], 28.)
        self.assertEqual(right.ranges[54], 0.)
        self.assertIsNone(right.hits[54])
        self.assertAlmostEqual(right.hits[18], 40.)

    def test_null_missing_and_tagged(self):
        for points in [[], [(0, 0, 0)] * 100]:
            missing = assess(fixture(points))
            self.assertEqual(missing.known, 0)
            self.assertIsNone(missing.nearest_m)
            self.assertEqual(missing.hits, (None,) * 72)
        pts = ring()
        noisy = assess(fixture(pts, [1] * len(pts)))
        self.assertEqual(noisy.known, 0)
        self.assertAlmostEqual(noisy.nearest_m, 40.)

    def test_no_inference_from_a_plane_or_half_a_band(self):
        for slopes in [[0.], [.01], [-.13, .13], [0., .12], [-.12, 0.]]:
            result = assess(fixture(rays(range(360), slopes)))
            self.assertEqual(result.known, 0)
        # Sparse pitch samples at distances 10 m and 20 m cannot bridge
        # a missing height cell in the radial interval in between.
        sparse = fixture(rays([-1, 1], [-.11, 0., .11]))
        self.assertLess(assess(sparse).ranges[0], 28.)

    def test_elevation_witness_is_at_station_not_at_hit(self):
        # The vertical extent at 40 m exceeds 1 m but at 10 m the same
        # rays all lie inside the middle layer.
        far = fixture(rays(range(360), [-.04, 0., .04]))
        self.assertEqual(assess(far).known, 0)
        # Reject near-field blindness instead of extrapolating radially.
        self.assertEqual(assess(fixture(ring()), start_m=0.).known, 0)

    def test_missing_azimuth_subcell_ends_contiguous_range(self):
        one = fixture(rays([.1], np.arange(-.16, .17, .01)))
        self.assertEqual(assess(one).ranges[0], 22.)
        # At 24 m a 5 degree arc is wider than 2 m and one ray column
        # no longer establishes even sampled lateral coverage.
        many = fixture(rays([-1, 1], np.arange(-.16, .17, .01)))
        self.assertGreater(assess(many).ranges[0], 22.)

    def test_near_tagged_obstacle_and_height_independent_hits(self):
        points = ring() + [(15., 0., 8.)]
        evidence = assess(fixture(points, [0] * (len(points)-1) + [2]))
        self.assertAlmostEqual(evidence.nearest_m, 15.)
        self.assertEqual(evidence.ranges[0], 14.)
        self.assertEqual(evidence.ranges[36], 28.)
        self.assertEqual(evidence.hits[0], 15.)
        more = assess(fixture(points + [(4., 0., 0.)]))
        self.assertEqual(more.ranges[0], 0.)
        self.assertEqual(more.hits[0], 4.)
        vertical = assess(fixture(points + [(0., 0., -9.)]))
        self.assertEqual(vertical.known, 0)
        self.assertEqual(vertical.hits, (0.,) * 72)

    def test_uncertainty_neighbour_spread_and_wraparound(self):
        near = assess(fixture([(12., 0., 0.)]), uncertainty_m=.3)
        self.assertAlmostEqual(near.nearest_m, 11.7)
        for k in (71, 0, 1):
            self.assertAlmostEqual(near.hits[k], 11.7)
        self.assertIsNone(near.hits[2])
        indeterminate = assess(fixture([(0., .1, 0.)]), uncertainty_m=.3)
        self.assertEqual(indeterminate.hits, (0.,) * 72)
        self.assertEqual(indeterminate.known, 0)
        seam = assess(fixture(rays([-2.5], [0.])))
        self.assertAlmostEqual(seam.nearest_m, 40.)

    def test_roll_pitch_and_signs(self):
        # Invert the two rotations independently for a known right-hand patch.
        level = np.array(rays([89., 91.], np.arange(-.16, .17, .01)))
        roll, pitch = .17, -.12
        c, s = math.cos(roll), math.sin(roll)
        cr = np.array([[1., 0., 0.], [0., c, -s], [0., s, c]])
        c, s = math.cos(pitch), math.sin(pitch)
        cp = np.array([[c, 0., s], [0., 1., 0.], [-s, 0., c]])
        frd = np.array([1., -1., -1.])
        body = (level * frd) @ cp @ cr * frd
        result = assess(fixture(body), roll=roll, pitch=pitch)
        self.assertEqual(result.known, 1)
        self.assertEqual(result.ranges[18], 28.)
        self.assertAlmostEqual(result.hits[18], 40.)
        self.assertEqual(assess(fixture(body)).known, 0)

    def test_stale_bad_params_and_metadata(self):
        c = fixture([(12., 0., 0.)])
        for setting in (dict(roll=float('nan')), dict(pitch=math.pi),
                        dict(max_m=46.), dict(start_m=30.), dict(start_m=-1.),
                        dict(half_height_m=0.), dict(cell_m=0.), dict(uncertainty_m=-1.),
                        dict(now=99.9), dict(now=100.26), dict(max_m=True)):
            with self.subTest(setting=setting), self.assertRaises(ValueError):
                assess(c, **setting)
        for alt in (dict(delivery_s=.25), dict(span_s=0.), dict(generation=-1),
                    dict(stamp_ns=0), dict(ordinal=0), dict(sequence=-1),
                    dict(tags=np.array([1.])), dict(tags=np.zeros(0,np.uint8)),
                    dict(points=np.array([[101., 0., 0.]])),
                    dict(points=np.array([[0., np.inf, 0.]])),
                    dict(points=np.array([[0., 1.]]))):
            with self.subTest(alt=alt), self.assertRaises(ValueError):
                assess(replace(c, **alt))
        self.assertEqual(assess(c, cell_m=1e-20).known, 0)


class Continuity(unittest.TestCase):
    def test_repeated_frame_normal_progress_and_gaps(self):
        c = replace(fixture([(1, 0, 0)]), sequence=41)
        d = replace(c, ordinal=2, received=100.1, stamp_ns=1_100_000_000, sequence=42)
        scan.continuity(None, c)
        scan.continuity(c, c)
        scan.continuity(c, d)
        for bad in (replace(c), replace(d, generation=1), replace(d, ordinal=3),
                    replace(d, received=100.), replace(d, stamp_ns=1_099_000_000),
                    replace(d, stamp_ns=1_200_000_000), replace(d, sequence=43),
                    replace(d, sequence=None)):
            with self.assertRaises(ValueError):
                scan.continuity(c, bad)
