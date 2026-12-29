"""Known synthetic disparities exercise the matching path, not physical accuracy."""

from dataclasses import asdict, replace
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

if __package__:
    from .stereo import Rig
else:
    from stereo import Rig


RIG = Rig(width=192, height=96, focal_px=800, baseline_m=0.25,
          min_disparity_px=2, max_disparity_px=32, error_px=1.0,
          rectified=True, synchronized=True, layout="left_right")
BOX = (70, 18, 130, 78)


def synthetic(shift=10):
    rng = np.random.default_rng(42)
    a = rng.integers(10, 245, (RIG.height, RIG.width, 3), dtype=np.uint8)
    b = np.zeros_like(a)
    if shift:
        b[:, :-shift] = a[:, shift:]
    else:
        b[:] = a
    return a, b


class StereoTests(unittest.TestCase):
    def test_roundtrip_file_and_reject_missing_fields(self):
        with tempfile.TemporaryDirectory() as folder:
            p = Path(folder) / "rig.json"
            settings = asdict(RIG)
            p.write_text(json.dumps(settings))
            self.assertEqual(Rig.load(p), RIG)
            del settings["synchronized"]
            p.write_text(json.dumps(settings))
            with self.assertRaises(ValueError):
                Rig.load(p)

    def test_configuration_rejections(self):
        for change in (dict(rectified=False), dict(synchronized="yes"), dict(layout="right_left"),
                       dict(width=32), dict(height=10), dict(focal_px=0), dict(baseline_m=-1),
                       dict(error_px=float("nan")), dict(max_disparity_px=200),
                       dict(min_disparity_px=0), dict(error_px=0)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                replace(RIG, **change)

    def test_split_views_and_invalid_shape(self):
        left, right = synthetic()
        frame = np.hstack((left, right))
        a, b = RIG.split(frame)
        self.assertTrue(np.shares_memory(a, frame))
        self.assertTrue(np.array_equal(a, left))
        self.assertTrue(np.array_equal(b, right))
        for bad in (None, left, frame.astype(float), frame[:, :, 0], frame[:, :-1]):
            with self.assertRaises(ValueError):
                RIG.split(bad)

    def test_known_shift_and_brightness_difference(self):
        for d in [2, 5, 10, 20, 32]:
            left, right = synthetic(d)
            e = RIG.estimate(left, right + 5, BOX)
            self.assertIsNotNone(e)
            self.assertEqual(e.matches, 9)
            self.assertGreater(e.score, 0.99)
            self.assertEqual(e.disparity_px, d)
            axial_m = 200 / d
            self.assertAlmostEqual(e.range_m, axial_m, delta=0.002*axial_m)
            self.assertLess(e.near_m, axial_m)
            self.assertGreater(e.far_m, axial_m)

    def test_off_axis_slant_and_integer_floor(self):
        a, b = synthetic(10)
        rig = replace(RIG, focal_px=100, error_px=0.1)
        e = rig.estimate(a, b, (130, 20, 180, 75))
        self.assertGreater(e.range_m, rig.focal_px*rig.baseline_m/10)
        self.assertEqual(e, replace(rig, error_px=0.5).estimate(a, b, (130, 20, 180, 75)))

    def test_reject_background_when_centre_is_missing(self):
        a, b = synthetic(10)
        b[44:53, 86:95] = 0
        self.assertIsNone(RIG.estimate(a, b, BOX))

    def test_bad_image_or_detection(self):
        a, b = synthetic()
        for bad in (None, (), (0, 0, 0, 0), (0, 0, 20, 20), (1, 1, 50, 20),
                    (-1, 0, 100, 50), (100, 50, 20, 40), (1, 1, float("nan"), 80)):
            self.assertIsNone(RIG.estimate(a, b, bad))
        self.assertIsNone(RIG.estimate(a, None, BOX))
        self.assertIsNone(RIG.estimate(a[:-1], b, BOX))
        self.assertIsNone(RIG.estimate(np.zeros_like(a), np.zeros_like(b), BOX))

    def test_ambiguous_mismatched_or_out_of_bounds(self):
        for d in [0, 1, 33, 40]:
            self.assertIsNone(RIG.estimate(*synthetic(d), BOX))
        a, b = synthetic()
        self.assertIsNone(RIG.estimate(a, np.roll(b, 5, axis=0), BOX))
        self.assertIsNone(RIG.estimate(b, a, BOX))
        stripes = np.tile(a[:, :6], (1, RIG.width//6, 1))
        self.assertIsNone(RIG.estimate(stripes, np.roll(stripes, -4, axis=1), BOX))

    def test_inconsistent_depth_or_unbounded_range(self):
        a, b = synthetic(10)
        _, other = synthetic(17)
        b[:40] = other[:40]
        self.assertIsNone(RIG.estimate(a, b, BOX))
        self.assertIsNone(replace(RIG, error_px=10).estimate(*synthetic(10), BOX))

    def test_one_missing_row_and_two_missing_rows(self):
        a, b = synthetic()
        b[20:35] = 0
        e = RIG.estimate(a, b, BOX)
        self.assertEqual(e.matches, 6)
        self.assertEqual(e.disparity_px, 10)
        b[40:55] = 0
        self.assertIsNone(RIG.estimate(a, b, BOX))


if __name__ == "__main__":
    unittest.main()
