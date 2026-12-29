"""Synthetic images test the matcher and status handling, not physical accuracy."""
from dataclasses import FrozenInstanceError, replace
import unittest

import numpy as np

if __package__:
    from .scene_warning import SceneWarning
    from .stereo import Rig
    from .calibrate_pair import RectifiedRig
else:
    from scene_warning import SceneWarning
    from stereo import Rig
    from calibrate_pair import RectifiedRig


RIG = Rig(240, 144, 400., .2, 2, 48, 1., True, True, "left_right")


def planes(d=8):
    a = np.random.default_rng(42).integers(8, 225, (144, 240, 3), dtype=np.uint8)
    b = np.roll(a, -d, axis=1)
    b[:, -d:] = 0
    return a, b


class SceneWarningTests(unittest.TestCase):
    def setUp(self):
        self.monitor = SceneWarning(RIG, 5.)

    def test_far_textured_plane(self):
        a,b = planes()
        reading = self.monitor.check(a, b + 5)
        self.assertEqual(reading.state, "observed")
        self.assertIs(type(reading.nearest_m), float)
        self.assertGreater(reading.nearest_m, self.monitor.limit_m)
        self.assertAlmostEqual(reading.nearest_m, 80 / (8+1))
        with self.assertRaises(FrozenInstanceError):
            reading.state = "changed"

    def test_threshold_uses_error_envelope(self):
        # The point estimate is 5.33 m, but 1 pixel error reaches 5 m.
        self.assertEqual(self.monitor.check(*planes(15)).state, "near")
        self.assertEqual(self.monitor.check(*planes(14)).state, "observed")

    def test_near_surface_at_edges_and_middle(self):
        for x,y in [(38,0),(95,52),(194,106)]:
            with self.subTest(x=x,y=y):
                a,b = planes()
                b[y:y+36, x-25:x-25+44] = a[y:y+36,x:x+44]
                result = self.monitor.check(a,b)
                self.assertEqual(result.state, "near")
                self.assertAlmostEqual(result.nearest_m, 80/26)

    def test_near_has_priority_over_unknown(self):
        a,b = planes(26)
        a[:115] = b[:115] = 90
        self.assertEqual(self.monitor.check(a,b).state, "near")

    def test_low_texture_or_uncovered_tile(self):
        for area in [np.s_[:,:], np.s_[:40,:], np.s_[50:75,80:116]]:
            a,b = planes()
            a[area] = 99
            b[area] = 99
            self.assertEqual(self.monitor.check(a,b).state, "unknown")

    def test_texture_hole_between_sample_points(self):
        guard = SceneWarning(replace(RIG,width=1000,height=640),5.)
        a = np.random.default_rng(16).integers(0,255,(640,1000,3),dtype=np.uint8)
        b = np.roll(a,-8,axis=1)
        self.assertEqual(guard.check(a,b).state, "observed")
        x,y = guard.xs[4]+12, guard.ys[4]+12
        a[y:y+18,x:x+18] = 220
        b = np.roll(a,-8,axis=1)
        self.assertEqual(guard.check(a,b).state, "unknown")

    def test_bad_match_and_repetition(self):
        a,b = planes()
        stripes = np.tile(a[:,:6], (1,40,1))
        for pair in [(b,a), (a,a), (a,np.roll(b,5,axis=0)),
                     (stripes,np.roll(stripes,-8,axis=1)), planes(1),planes(50)]:
            result = self.monitor.check(*pair)
            self.assertEqual(result.state, "unknown")
            self.assertIsNone(result.nearest_m)

    def test_bad_input_and_no_memory(self):
        a,b = planes()
        self.assertEqual(self.monitor.check(a,b).state, "observed")
        for bad in (None, b[:-1], b.astype(float), b[:,:,0]):
            self.assertEqual(self.monitor.check(a,bad).state, "unknown")

    def test_invalid_depth(self):
        for d in (0,-1,None,"5",True,float("nan"),float("inf")):
            with self.assertRaises(ValueError):
                SceneWarning(RIG,d)

    def test_inadequate_calibration_or_range(self):
        for rig,depth in [(RIG,30), (RIG,1), (RIG,80/3), (RIG,80/47),
                          (None,5), (replace(RIG,error_px=40),5),
                          (replace(RIG,focal_px=1e6),5)]:
            result = SceneWarning(rig,depth).check(*planes())
            self.assertEqual(result.state,"unknown")

    def test_rectified_wrapper(self):
        wrapper=object.__new__(RectifiedRig)
        wrapper.rig=RIG
        result=SceneWarning(wrapper,5).check(*planes(25))
        self.assertEqual(result.state,"near")


if __name__=="__main__":
    unittest.main()
