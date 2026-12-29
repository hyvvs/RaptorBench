"""Known shifts and unknown ranges for the camera-only test panel."""
import csv
from dataclasses import asdict
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
from threading import Event
import numpy as np
if __package__:
    from . import start, capture_device, stereo
    from .test_station import FakeCapture
else:
    import start, capture_device, stereo
    from test_station import FakeCapture


class UsbBench(unittest.TestCase):
    def setUp(self):
        temp=TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root=Path(temp.name)
        profile=self.root/"pair.json"
        rig=stereo.Rig(320,180,500,.062,2,70,1,True,True,"left_right")
        profile.write_text(json.dumps(asdict(rig)))
        self.options=dict(board_type="usb",device="0",profile=str(profile),distance="3.1",frames="8")

    def test_numeric_and_missing_measurements(self):
        left=np.random.default_rng(42).integers(0,255,(180,320,3),np.uint8)
        pair=np.hstack((left,np.roll(left,-10,axis=1)))
        black=np.zeros_like(pair)
        args=start.prepare("board",self.options,True,str(self.root))
        cam=FakeCapture([pair]*16+[black]*2,None)
        with patch.object(capture_device,"Capture",return_value=cam) as ctor:
            text=start.run_task("board",args,None,Event())
            ctor.assert_called_with(source=0,width=640,height=180)
        self.assertIn("6 of 8",text)
        metrics=json.loads((args["out"]/"report.json").read_text())
        self.assertEqual(metrics["range_m"]["coverage"],.75)
        self.assertLess(metrics["range_m"]["median_absolute_error"],.01)
        self.assertEqual(metrics["received_frames"],8)
        self.assertTrue(cam.closed)

    def test_reject_bad_device(self):
        self.options["device"]="-1"
        with self.assertRaises(ValueError):
            start.prepare("board",self.options,True,str(self.root))

    def test_legacy_recording_still_selects_zed(self):
        path=self.root/"video.svo"
        path.touch()
        args=start.prepare("board",dict(board=str(path),distance="5",frames="5"),False,str(self.root))
        self.assertEqual(args["source"],path.resolve())

    def test_cancellation(self):
        args=start.prepare("board",self.options,True,str(self.root))
        cancel=Event()
        cancel.set()
        cam=FakeCapture([],None)
        with patch.object(capture_device,"Capture",return_value=cam):
            with self.assertRaises(InterruptedError):start.run_task("board",args,None,cancel)
        self.assertTrue(cam.closed)
        self.assertFalse((args["out"]/"report.json").exists())
