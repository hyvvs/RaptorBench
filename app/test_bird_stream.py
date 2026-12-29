"""Synthetic live stereo frames, recording, and worker lifetime. No devices."""
import csv
from dataclasses import asdict, FrozenInstanceError, replace
import json
import math
from pathlib import Path
from queue import Empty, Queue
from tempfile import TemporaryDirectory
import threading
import time
import unittest
from unittest.mock import Mock, patch

import numpy as np

if __package__:
    from . import bird_stream as bs, station, perception
    from .model_catalog import Selection, file_digest
    from .test_station import detection
    from .test_scene_warning import RIG, planes
    from .capture_device import Frame
else:
    import bird_stream as bs, station, perception
    from model_catalog import Selection, file_digest
    from test_station import detection
    from test_scene_warning import RIG, planes
    from capture_device import Frame


def rows(path):
    with path.open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


class StereoFeed(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name).resolve()
        detector = self.root / "fixture.pt"
        detector.write_bytes(b"fixture")
        sel = Selection(detector, file_digest(detector), "detect", 14, "golden_eagle")
        cal = self.root / "stereo.json"
        cal.write_text(json.dumps(asdict(RIG)), encoding="utf-8")
        self.cfg = station.Settings(0,detector=detector,selection=sel,
                                    calibration=cal,minimum=2.,desired=6.)
        self.row = dict(detector_sha256=sel.digest, detector_class_id=sel.class_id,
                        detector_label=sel.label, frame=0, state="tracking", count=1,
                        track_id=7, segment=1, detection_score=.95, x1=100, x2=160,
                        y1=42, y2=102, near_m=3.7, range_m=4., far_m=4.3,
                        disparity_px=20., stereo_matches=7, stereo_score=.99)

    def test_midpoint_ray_and_signs(self):
        a = bs.measure(self.cfg, RIG, self.row, 10., 3)
        self.assertEqual((a.frame,a.state,a.identity,a.generation),(0,"tracking",(1,7),3))
        self.assertEqual(a.ray_frd,(1.,0.,0.))
        self.assertEqual(a.xyz_frd,(4.,0.,0.))
        with self.assertRaises(FrozenInstanceError):
            a.frame = 2
        b = bs.measure(self.cfg, RIG, self.row | dict(x1=122,y2=124), 10., 3)
        self.assertAlmostEqual(math.hypot(*b.ray_frd),1.)
        self.assertAlmostEqual(math.hypot(*b.xyz_frd),4.)
        self.assertGreater(b.xyz_frd[1],0.)
        self.assertGreater(b.xyz_frd[2],0.)
        close = bs.measure(replace(self.cfg,minimum=3.8), RIG, self.row, 10., 4)
        self.assertEqual(close.near_m,3.7)
        self.assertIn("minimum",close.reason)

    def test_quality_failures_and_ambiguity_remove_geometry(self):
        for changed in [dict(count=2),dict(disparity_px=0.),dict(near_m=4.6),
                        dict(far_m=10.),dict(stereo_score=.65),dict(stereo_matches=4),
                        dict(x1=0),dict(range_m=float('nan')),dict(range_m=None),
                        dict(track_id=None),dict(detection_score=.79),dict(state="lost"),
                        dict(state="ambiguous"),dict(state="searching")]:
            with self.subTest(changed=changed):
                obs = bs.measure(self.cfg, RIG, self.row | changed, 10., 4)
                self.assertNotEqual(obs.state, "tracking")
                self.assertIsNone(obs.xyz_frd)
                self.assertIsNone(obs.range_m)
                self.assertIsNone(obs.identity)
        for key in ("detector_sha256","detector_class_id","detector_label"):
            with self.assertRaisesRegex(ValueError, "changed"):
                bs.measure(self.cfg, RIG, self.row | {key:"changed"}, 10., 3)

    def test_setup_and_trust(self):
        path = self.root / "camera.json"
        station.save_profile(path,self.cfg)
        self.assertEqual(bs.load(path),self.cfg)
        with patch.object(station,"Capture") as camera:
            with self.assertRaisesRegex(ValueError,"trust"):
                bs.BirdStream(self.cfg,self.root)
            for cfg in [replace(self.cfg,source=path),replace(self.cfg,desired=None),
                        replace(self.cfg,classifier=path),replace(self.cfg,calibration=None)]:
                with self.assertRaises(ValueError):
                    bs.BirdStream(cfg,self.root,trusted=True)
            camera.assert_not_called()

    def test_modified_model_latches_failure_on_worker(self):
        stream = bs.BirdStream(self.cfg,self.root,trusted=True)
        self.cfg.detector.write_bytes(b"changed")
        with patch.object(perception,"_load_models") as loader,patch.object(station,"Capture") as camera:
            stream.start()
            self.assertTrue(stream.done.wait(3.))
            with self.assertRaisesRegex(ValueError,"changed"):
                stream.snapshot()
            camera.assert_not_called()
            loader.assert_not_called()
        stream.close()

    def test_worker_end_to_end_and_stale_clock(self):
        feed = bs.BirdStream(self.cfg,self.root,trusted=True)
        # Replacing the profile here must not change the pinned calibration.
        self.cfg.calibration.write_bytes(b'changed')
        self.addCleanup(feed.close)
        camera = Mock()
        camera.is_live = True
        camera.__enter__ = Mock(side_effect=lambda: (feed.folder.mkdir(),camera)[1])
        camera.__exit__ = Mock(return_value=False)
        image = np.hstack(planes(20))
        ready = threading.Event()
        frames = Queue()

        def read():
            ready.set()
            while not feed._stop.is_set():
                try:
                    return frames.get(timeout=.01)
                except Empty:
                    pass
            return None

        camera.read.side_effect = read
        detector = Mock(task="detect",names={14:"golden_eagle"},predictor=None)
        detector.track.side_effect = [detection(7),detection(None),detection(7),detection(7)]

        def advance(i):
            ready.clear()
            capture = time.monotonic()
            frames.put(Frame(i,image,i*.1,capture))
            self.assertTrue(ready.wait(2.),feed.error)
            return feed.snapshot(capture+.05)

        with patch.object(station, "Capture",return_value=camera) as source, \
             patch.object(perception, "_load_models", return_value=(detector,None)):
            with self.assertRaisesRegex(ValueError,"Waiting"):
                feed.snapshot()
            feed.start()
            self.assertTrue(ready.wait(2.),feed.error)
            with self.assertRaises(ValueError):
                feed.start()
            first = advance(0)
            self.assertEqual(first.identity,(1,7))
            self.assertAlmostEqual(first.range_m,4.,delta=.05)
            self.assertLess(first.xyz_frd[1],0)
            self.assertLess(first.xyz_frd[2],0)
            with self.assertRaisesRegex(ValueError,"stale"):
                feed.snapshot(first.capture_s+.36)
            with self.assertRaisesRegex(ValueError,"clock"):
                feed.snapshot(first.capture_s-.1)
            lost = advance(1)
            self.assertEqual(lost.state,"lost")
            again = advance(2)
            self.assertGreater(again.generation,first.generation)
            self.assertEqual(again.identity,(2,7))
            gap = advance(4)
            self.assertGreater(gap.generation,again.generation)
            self.assertEqual(gap.state,"uncertain")
            feed.close()
            self.assertTrue(feed.done.is_set())
            self.assertEqual(feed.error,"")
            camera.__exit__.assert_called_once()
            self.assertEqual(source.call_args.kwargs["width"],2*RIG.width)
        with self.assertRaisesRegex(ValueError,"closed"):
            feed.snapshot()
        self.assertEqual(len(rows(feed.folder/"observations.csv")),4)
        self.assertEqual([x["segment"] for x in rows(feed.folder/"sightings.csv")],["1","2"])
        xyz = rows(feed.folder/"stereo_positions.csv")
        self.assertGreater(float(xyz[0]["forward_m"]),0.)
        self.assertEqual(xyz[1]["forward_m"],"")
        self.assertEqual(float(xyz[0]["capture_s"]),first.capture_s)
        manifest = json.loads((feed.folder/"manifest.json").read_text())
        self.assertEqual((manifest["end_reason"],manifest["sightings"]),("stopped",2))
        self.assertEqual(manifest["detector_sha256"],self.cfg.selection.digest)

    def test_clock_reversal_ends_live_stream(self):
        feed = bs.BirdStream(self.cfg,self.root,trusted=True)
        def fake(options, stop, reset, publish, *, live_sample):
            options.output.mkdir()
            t = time.monotonic()
            for i in range(2):
                live_sample(t,RIG.width,RIG.height,self.row|dict(frame=i,elapsed_s=i*.1))
        with patch.object(station,"process_stream",side_effect=fake):
            feed.start()
            self.assertTrue(feed.done.wait(2.))
        with self.assertRaisesRegex(ValueError,"clock"):
            feed.snapshot()
        info = json.loads((feed.folder/"manifest.json").read_text())
        self.assertEqual(info["end_reason"],"error")
        self.assertEqual(info["processed_frames"],1)

    def test_minimum_crossing_is_retained_between_reader_polls(self):
        feed = bs.BirdStream(replace(self.cfg, minimum=3.8),self.root,trusted=True)
        def fake(options, stop, reset, publish, *, live_sample):
            options.output.mkdir()
            t = time.monotonic()-.02
            for i,offset in enumerate((1.,0.,1.)):
                row=self.row|dict(frame=i,elapsed_s=i*.01,range_m=4.+offset,
                                  near_m=3.7+offset,far_m=4.3+offset)
                live_sample(t+.01*i,RIG.width,RIG.height,row)
        with patch.object(station,"process_stream",side_effect=fake):
            feed.start()
            self.assertTrue(feed.done.wait(2.))
        with self.assertRaisesRegex(ValueError,"minimum"):
            feed.snapshot()
        positions=rows(feed.folder/"stereo_positions.csv")
        self.assertEqual([x["frame"] for x in positions],["0","1"])
        self.assertAlmostEqual(float(positions[-1]["near_m"]),3.7)
        self.assertIn("minimum",positions[-1]["reason"])

    def test_closed_before_start(self):
        feed = bs.BirdStream(self.cfg,self.root,trusted=True)
        feed.close()
        self.assertTrue(feed.done.is_set())
        with self.assertRaises(ValueError):
            feed.start()
        self.assertFalse(feed.folder.exists())


if __name__ == "__main__":
    unittest.main()
