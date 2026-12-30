"""Secondary recorder feed with synthetic timestamped stereo pairs."""
import contextlib
import io
import json
import math
import unittest

if __package__:
    from . import framing_live as fl, test_framing_live as fixtures
else:
    import framing_live as fl, test_framing_live as fixtures


class RecorderZoom(unittest.TestCase):
    setUp = fixtures.SecondaryRecorder.setUp
    send = fixtures.SecondaryRecorder.send

    def begin(self,zoom=fl.AutoZoom(10.,2.,1.)):
        self.feed = fl.Recorder(self.root,fl.Limits(30.,-20.,20.,120.),separate=True,
                                auto_zoom=zoom)
        self.addCleanup(self.feed.close)
        self.index = -1

    def frame(self,yaw=0.,distance=40.,error=1.,dt=.1,**kwargs):
        self.time += dt
        self.index += 1
        angle = math.radians(yaw)
        return self.send(self.index,position=dict(forward_m=distance*math.cos(angle),
                         right_m=distance*math.sin(angle),down_m=0.,range_m=distance,
                         near_m=distance-error,far_m=distance+error),**kwargs)

    def test_requires_alignment_and_continuity_then_rate_limits(self):
        self.begin()
        self.assertIsNone(self.frame()["zoom_x"])
        self.assertEqual(self.frame()["zoom_x"],1.)
        self.assertEqual(self.frame()["zoom_x"],1.)
        self.assertAlmostEqual(self.frame()["zoom_x"],1.1)
        self.assertAlmostEqual(self.frame()["zoom_x"],1.2)
        for _ in range(12):
            self.frame()
        self.assertAlmostEqual(self.frame()["zoom_x"],2.)
        # A clipped angle opens up. Even a strong measurement cannot
        # justify a narrower field of view while catching up to the subject.
        self.assertAlmostEqual(self.frame(yaw=40.)["zoom_x"],1.9)
        self.assertAlmostEqual(self.frame(yaw=29.)["zoom_x"],1.8)
        self.assertAlmostEqual(self.frame(yaw=29.,error=3.5)["zoom_x"],1.7)
        self.assertAlmostEqual(self.frame(yaw=29.)["zoom_x"],1.6)

    def test_conservative_range_and_target_jitter(self):
        self.begin(fl.AutoZoom(10.,4.,5.))
        for _ in range(8):
            row = self.frame(distance=21.)
        self.assertAlmostEqual(row["zoom_x"],2.)
        self.assertAlmostEqual(self.frame(distance=21.1)["zoom_x"],2.)
        self.assertAlmostEqual(self.frame(distance=9.,error=.5)["zoom_x"],1.5)
        self.assertAlmostEqual(self.frame(distance=9.,error=.5)["zoom_x"],1.)

    def test_delayed_processing_does_not_buy_zoom(self):
        self.begin()
        for _ in range(8):
            previous = self.frame()
        # Current frame is fresh but the previous suggestion already expired
        # while the feed was blocked. Do not silently resume magnification.
        current = self.frame(dt=.3,stamp=self.time+.1)
        self.assertTrue(current["valid"])
        self.assertLess(current["zoom_x"],previous["zoom_x"])
        self.assertAlmostEqual(current["zoom_x"],previous["zoom_x"]-.3)

    def test_expiry_tracking_loss_and_reconfirmation(self):
        self.begin()
        for _ in range(12):
            row = self.frame()
        self.assertAlmostEqual(row["zoom_x"],1.9)
        self.time += .3
        gap = self.feed.poll()
        self.assertEqual(gap["reason"],"no_fresh_pair")
        self.assertIsNone(gap["zoom_x"])
        self.assertIsNone(gap["yaw_deg"])
        self.assertAlmostEqual(gap["return_wide_x"],1.6)
        self.assertEqual(self.frame()["reason"],"acquiring")
        self.assertAlmostEqual(self.frame()["zoom_x"],1.4)
        self.assertAlmostEqual(self.frame(image={"decision":"minimum_crossing"})["return_wide_x"],1.3)
        self.assertAlmostEqual(self.frame()["return_wide_x"],1.2)
        self.assertAlmostEqual(self.frame(image={"encounter":4})["return_wide_x"],1.1)
        self.time += 60
        self.assertEqual(self.feed.poll()["return_wide_x"],1.)
        self.assertIsNone(self.feed.close()["zoom_x"])
        packets = [json.loads(line) for line in self.feed.path.read_text().splitlines()]
        self.assertTrue(all(p["zoom_rate_x_s"] == 1 for p in packets))
        self.assertTrue(all((p["zoom_x"] is None) != p["valid"] for p in packets))

    def test_reduced_jitter_and_filter_reset_with_legacy_output(self):
        self.begin(None)
        self.frame()
        self.frame()
        angles = [self.frame(yaw=(-1)**i,dt=.03)["yaw_deg"] for i in range(16)]
        self.assertLess(max(map(abs,angles)),.3)
        self.assertFalse(self.frame(image={"state":"ambiguous"})["valid"])
        self.assertEqual(self.frame(yaw=1.)["reason"],"acquiring")
        event = self.frame(yaw=1.)
        self.assertAlmostEqual(event["yaw_deg"],1.)
        self.assertNotIn("zoom_x",event)
        self.assertNotIn("return_wide_x",event)
        self.assertNotIn("zoom_rate_x_s",event)

    def test_invalid_settings(self):
        for inputs in ((0,3,1),(50,1,1),(50,5,1),(50,2,0),(50,math.nan,1),
                       (math.inf,2,1),(50,2,math.inf)):
            with self.assertRaises(ValueError):
                fl.AutoZoom(*inputs)
        with contextlib.redirect_stderr(io.StringIO()) as errors, self.assertRaises(SystemExit):
            fl.main([str(self.root),"--separate-recorder","--rate","1","--pitch-low","-20",
                     "--pitch-high","30","--yaw-limit","10","--zoom-max","2"])
        self.assertIn("all three",errors.getvalue())


if __name__ == "__main__":
    unittest.main()
