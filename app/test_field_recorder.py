"""Camera-only recorder tests with synthetic images and controlled detections."""
from contextlib import redirect_stdout, redirect_stderr
import csv
from dataclasses import asdict, replace
from io import StringIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
import unittest
from unittest.mock import patch, Mock

import numpy as np
if __package__:
    from . import field_recorder as fr, station, perception
    from .model_catalog import Selection,file_digest
    from .test_station import FakeCapture,detection
    from .test_scene_warning import RIG, planes
else:
    import field_recorder as fr, station, perception
    from model_catalog import Selection,file_digest
    from test_station import FakeCapture,detection
    from test_scene_warning import RIG, planes


def rows(path):
    with path.open(encoding="utf-8",newline="") as stream:
        return list(csv.DictReader(stream))


class RecorderTests(unittest.TestCase):
    def setUp(self):
        temp=TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root=Path(temp.name).resolve()
        detector=self.root/"fixture.pt"
        detector.write_bytes(b"fixture")
        sel=Selection(detector,file_digest(detector),"detect",14,"golden_eagle")
        self.cfg=station.Settings(0,detector=detector,selection=sel)
        self.image=np.zeros((96,192,3),dtype=np.uint8)
        self.detector=Mock(task="detect",names={14:"golden_eagle"},predictor=None)
        load=patch.object(perception,"_load_models",return_value=(self.detector,None))
        self.load=load.start()
        self.addCleanup(load.stop)

    def fake(self,count):
        def make(source,record_dir,**kwargs):
            self.assertEqual(source,0)
            self.camera=FakeCapture([self.image]*count,record_dir)
            return self.camera
        return patch.object(station,"Capture",side_effect=make)

    def test_loss_and_repeat_id_start_separate_sightings(self):
        self.detector.track.side_effect=[detection(None),detection(7),detection(7),detection(None),
                                         detection(7),detection(7,x=5),detection(7)]
        with self.fake(7), patch.object(station.px4_monitor,"ports",side_effect=AssertionError):
            folder,info=fr.record(self.cfg,self.root,trusted=True)
        self.assertEqual([r["state"] for r in rows(folder/"observations.csv")],
                         ["searching","tracking","tracking","lost","tracking","ambiguous","tracking"])
        summary=rows(folder/"sightings.csv")
        self.assertEqual([r["segment"] for r in summary],["1","2","3"])
        self.assertEqual([r["end_reason"] for r in summary],["lost","ambiguous","stream_ended"])
        self.assertEqual([r["tracked_frames"] for r in summary],["2","1","1"])
        self.assertEqual([r["track_id"] for r in summary],["7"]*3)
        self.assertEqual([r["min_estimate_m"] for r in summary],[""]*3)
        self.assertEqual(summary[0]["start_s"],"0.3")
        self.assertEqual(summary[0]["end_s"],"0.6")
        self.assertEqual(info["sightings"],3)
        self.assertEqual(info["processed_frames"],7)
        self.assertEqual(info["tracked_frames"],4)
        self.assertEqual(info,json.loads((folder/"manifest.json").read_text()))
        self.assertTrue(self.camera.closed)
        self.assertTrue(all(r["px4_link"]=="off" for r in rows(folder/"observations.csv")))

    def test_trust_selection_and_bounds(self):
        with self.assertRaises(ValueError):
            fr.record(self.cfg,self.root)
        for cfg in [station.Settings(0),replace(self.cfg,source=self.root/"clip.avi")]:
            with self.assertRaises(ValueError):
                fr.record(cfg,self.root,trusted=True)
        for opts in [dict(warning_m=1),dict(duration_s=float('nan')),dict(duration_s=-1)]:
            with self.assertRaises(ValueError):
                fr.record(self.cfg,self.root,trusted=True,**opts)
        self.load.assert_not_called()

    def test_modified_model_is_not_loaded(self):
        self.cfg.detector.write_bytes(b"other")
        with self.assertRaisesRegex(ValueError,"changed"):
            fr.record(self.cfg,self.root,trusted=True)
        self.load.assert_not_called()

    def test_timeout_without_detection(self):
        self.detector.track.return_value=detection(None)
        with self.fake(8):
            out,info=fr.record(self.cfg,self.root,trusted=True,duration_s=.6)
        self.assertEqual((info["processed_frames"],info["sightings"],info["end_reason"]),(3,0,"duration"))
        self.assertEqual(rows(out/"sightings.csv"),[])
        self.assertTrue(self.camera.closed)

    def test_interrupted_inference_preserves_prior_track(self):
        self.detector.track.side_effect=[detection(3),RuntimeError("test error")]
        with self.fake(3),self.assertRaisesRegex(RuntimeError,"test error"):
            fr.record(self.cfg,self.root,trusted=True)
        self.assertTrue(self.camera.closed)
        out,=self.root.glob("field_*")
        self.assertEqual(rows(out/"sightings.csv")[0]["end_reason"],"error")
        self.assertEqual(json.loads((out/"manifest.json").read_text())["end_reason"],"error")

    def test_cli_with_trust_and_timed_stop(self):
        path=self.root/"camera.json"
        station.save_profile(path,self.cfg)
        args=["--setup",str(path),"--output",str(self.root),"--duration-s",".3"]
        with redirect_stderr(StringIO()),self.assertRaises(SystemExit):
            fr.main(args)
        self.load.assert_not_called()
        self.detector.track.return_value=detection(4)
        with self.fake(5),redirect_stdout(StringIO()):
            self.assertEqual(fr.main(args+["--trust-models"]),0)
        out,=self.root.glob("field_*")
        self.assertEqual(rows(out/"sightings.csv")[0]["tracked_frames"],"2")

    def test_range_coverage(self):
        path=self.root/"sightings.csv"
        idx=fr.Sightings(path)
        for f,d in enumerate([8.,None,6.,10.]):
            idx.observe(dict(frame=f,segment=1,track_id=8,detector_label="eagle",state="tracking",
                             elapsed_s=float(f),range_m=d))
        idx.close("stopped")
        row,=rows(path)
        self.assertEqual([row[k] for k in ("ranged_frames","min_estimate_m","max_estimate_m")],
                         ["3","6.0","10.0"])

    def test_stereo_logs_both_sighting_and_forward_observations(self):
        calibration=self.root/"rig.json"
        calibration.write_text(json.dumps(asdict(RIG)), encoding="utf-8")
        settings=replace(self.cfg, calibration=calibration, minimum=4., desired=6.)
        self.image=np.hstack(planes(20))
        self.detector.track.side_effect=[detection(None), detection(2)]
        with self.fake(2):
            folder,info=fr.record(settings,self.root,trusted=True,warning_m=5.)
        self.assertEqual(info["ranged_frames"],1)
        self.assertEqual([r["state"] for r in rows(folder/"forward.csv")],["near","near"])
        measured=float(rows(folder/"sightings.csv")[0]["min_estimate_m"])
        self.assertAlmostEqual(measured,4.,delta=.05)
        self.assertEqual(float(rows(folder/"observations.csv")[1]["gap_minus_goal_m"]),measured-6.)

    def test_real_mjpeg_writer_and_cooperative_stop(self):
        try:
            import cv2
        except ImportError:
            self.skipTest("OpenCV required")
        cap=Mock()
        cap.isOpened.return_value=True
        cap.get.side_effect={cv2.CAP_PROP_FRAME_WIDTH:192,cv2.CAP_PROP_FRAME_HEIGHT:96,cv2.CAP_PROP_FPS:25}.get
        cap.read.return_value=(True,self.image)
        self.detector.track.return_value=detection(8)
        stop=Event()
        def show(_,row,n,scene):
            if row["frame"]==2:
                stop.set()
        with patch.object(cv2,"VideoCapture",return_value=cap):
            folder,info=fr.record(self.cfg,self.root,trusted=True,stop=stop,show=show)
        self.assertEqual(info["end_reason"],"stopped")
        self.assertEqual(len(rows(folder/"timestamps.csv")),3)
        cap.release.assert_called_once()
        saved=cv2.VideoCapture(str(folder/"capture.avi"))
        try:
            self.assertTrue(saved.isOpened())
            self.assertTrue(all(saved.read()[0] for _ in range(3)))
            self.assertFalse(saved.read()[0])
        finally:
            saved.release()


if __name__=="__main__":
    unittest.main()
