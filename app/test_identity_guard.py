"""Appearance, prediction and stereo guard tests. Images are synthetic."""
from dataclasses import asdict
import csv
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock,patch

import numpy as np

if __package__:
    from . import bird_stream as bs, identity_guard, perception, station
    from .capture_device import Frame
    from .model_catalog import Selection,file_digest
    from .test_scene_warning import RIG,planes
    from .test_station import FakeCapture,detection
else:
    import bird_stream as bs, identity_guard, perception, station
    from capture_device import Frame
    from model_catalog import Selection,file_digest
    from test_scene_warning import RIG,planes
    from test_station import FakeCapture,detection


def picture(x=70,seed=30):
    image = np.full((144,240,3),200,dtype=np.uint8)
    image[18:78,x:x+60] = np.random.default_rng(seed).integers(20,215,(60,60,3),dtype=np.uint8)
    return image,(x,18,x+60,78)


class ContinuityTests(unittest.TestCase):
    def setUp(self):
        self.guard = identity_guard.Guard()

    def test_motion_extrapolation_and_reconnect_under_new_id(self):
        for i in range(3):
            verdict = self.guard.check(i/10,(1,1),*picture(25+i*25))
            self.assertEqual(verdict.encounter,1)
        self.assertIsNone(self.guard.check(.3).encounter)
        image,box = picture(125)
        verdict = self.guard.check(.4,(2,7),image+4,box)
        self.assertEqual((verdict.decision,verdict.encounter),("matched",1))
        self.assertAlmostEqual(verdict.predicted_x_px,155.)
        self.assertAlmostEqual(verdict.predicted_y_px,48.)
        self.assertAlmostEqual(verdict.residual_px,0.)
        self.assertGreater(verdict.texture,.95)

    def test_rejects_different_texture_even_if_tracker_id_reused(self):
        self.guard.check(0.,(1,1),*picture())
        conflict = self.guard.check(.1,(1,1),*picture(seed=40))
        self.assertEqual(conflict.decision,"appearance_conflict")
        self.assertIsNone(conflict.encounter)
        self.assertEqual(self.guard.check(.2,(2,7),*picture()).decision,"matched")

    def test_jump_rejected_after_loss_without_refreshing_memory(self):
        self.guard.check(0.,(1,1),*picture())
        self.guard.check(.1)
        for t in (.2,.6,.8):
            verdict = self.guard.check(t,(2,8),*picture(1))
            self.assertEqual(verdict.decision,"motion_conflict")
            self.assertIsNone(verdict.encounter)
        new = self.guard.check(1.1,(2,8),*picture(1))
        self.assertEqual((new.decision,new.encounter),("new",2))
        self.assertIsNone(new.predicted_x_px)

    def test_low_information_and_clock_checks(self):
        image,box = picture()
        for i,(frame,bounds) in enumerate(((image*0,box),(image,(2,3,6,9)),(None,box))):
            self.assertEqual(self.guard.check(i,(1,1),frame,bounds).decision,"weak_image")
        for t in (2.,-1.,float("nan")):
            with self.assertRaises(ValueError):
                self.guard.check(t)

    def test_reject_abrupt_colour_change_even_with_texture_match(self):
        image,box = picture()
        first = image//3
        self.guard.check(0.,(1,1),first,box)
        second = first.copy()
        second[:,:,0] += 160
        verdict = self.guard.check(.1,(1,1),second,box)
        self.assertGreater(verdict.texture,.95)
        self.assertEqual(verdict.decision,"appearance_conflict")

    def test_station_uses_pixels_and_preserves_original_archive(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        root = Path(temp.name).resolve()
        pair = root/"pair.json"
        pair.write_text(json.dumps(asdict(RIG)))
        model = root/"example.pt"
        model.write_bytes(b"fixture")
        sel = Selection(model,file_digest(model),"detect",14,"golden_eagle")
        cfg = station.Settings(0,model,selection=sel,calibration=pair,minimum=2.,desired=6.)
        feed = bs.BirdStream(cfg,root,trusted=True)
        a,b = planes(20)
        image = np.hstack((a,b))

        class Camera(FakeCapture):
            def read(self):
                pair_or_end = next(self.images,None)
                if pair_or_end is None:
                    feed._stop.set()
                    return None
                i,array = pair_or_end
                return Frame(i,array,i/10,10+i/10)

        camera = Camera([image,image,255-image,image],feed.folder)
        detector = Mock(task="detect",names={14:"golden_eagle"},predictor=None)
        detector.track.side_effect = [detection(1),detection(None),detection(1),detection(1)]
        with patch.object(station,"Capture",return_value=camera), \
             patch.object(perception,"_load_models",return_value=(detector,None)), \
             patch.object(bs.time,"monotonic",side_effect=[10+i/10 for i in range(4) for _ in range(2)]):
            feed._record(pair)
        def rows(name):
            with (feed.folder/name).open(newline="",encoding="utf-8") as file:
                return list(csv.DictReader(file))
        association = rows("association.csv")
        self.assertEqual([r["decision"] for r in association],
                         ["new","no_measurement","appearance_conflict","matched"])
        self.assertEqual([r["encounter"] for r in association],["1","","","1"])
        raw = rows("observations.csv")
        self.assertEqual(raw[2]["state"],"tracking")
        self.assertGreater(float(raw[2]["range_m"]),0.)
        xyz = rows("stereo_positions.csv")
        self.assertEqual(xyz[2]["state"],"ambiguous")
        self.assertFalse(xyz[2]["forward_m"] or xyz[2]["track_id"] or xyz[2]["range_m"])
        self.assertGreater(int(xyz[3]["generation"]),int(xyz[0]["generation"]))
        self.assertEqual((feed.folder/"stereo.json").read_bytes(),pair.read_bytes())


if __name__ == "__main__":
    unittest.main()
