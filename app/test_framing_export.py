"""Synthetic integrated archives and actual MJPEG close-up roundtrips."""
from dataclasses import asdict
import csv
from hashlib import sha256
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np
try:
    import cv2
except ImportError:
    cv2 = None

if __package__:
    from . import framing_export as fe
    from .test_scene_warning import RIG
else:
    import framing_export as fe
    from test_scene_warning import RIG


class SmoothTests(unittest.TestCase):
    def test_eased_lookahead_widens_before_gap_and_identity_change(self):
        keys=[1]*15+[None]+[2]*3+[3]*2
        rows=[(i,i/10,i/10,k,None) for i,k in enumerate(keys)]
        result=list(fe._ease(rows))
        self.assertEqual([r for r,_ in result],rows)
        weight=[w for _,w in result]
        self.assertTrue(0<weight[1]<weight[2]<weight[5])
        self.assertEqual(weight[6],1.)
        self.assertGreater(weight[11],weight[12])
        for i in [0,14,15,16,18,19,20]:
            self.assertEqual(weight[i],0.)
        self.assertEqual(fe._wide((3,4,35,38),64,64,0.),(0,0,64,64))
        for i in range(101):
            x,y,w,h=fe._wide((3,4,35,38),64,64,i/100)
            self.assertTrue(0<=x<=3 and x+w>=38 and x+w<=64)
            self.assertTrue(0<=y<=4 and y+h>=42 and y+h<=64)

    def test_smoothing_and_track_reset(self):
        f = fe.Framer(240,144,2)
        self.assertEqual(f.crop(0.,(48,58,72,86),(1,0)),(0,36,120,72))
        self.assertTrue(0 < f.crop(.1,(90,58,110,86),(1,0))[0] < 40)
        self.assertEqual(f.crop(.2,(90,58,110,86),(1,1))[0],40)
        self.assertEqual(f.crop(.3),(0,0,240,144))
        self.assertEqual(f.crop(.4,(120,58,140,86),(1,1))[0],70)

    def test_clamping_near_edges_and_variable_sizes(self):
        rng = np.random.default_rng(16)
        f = fe.Framer(240,144,3.)
        for step in range(500):
            x1,x2 = sorted(int(x) for x in rng.choice(241,2,replace=False))
            y1,y2 = sorted(int(y) for y in rng.choice(145,2,replace=False))
            x,y,w,h = f.crop(step*.05,(x1,y1,x2,y2),1)
            self.assertTrue(0 <= x <= x1 < x2 <= x+w <= 240)
            self.assertTrue(0 <= y <= y1 < y2 <= y+h <= 144)
        with self.assertRaises(ValueError):
            f.crop(100.,(10,4,270,24))
        for zoom in (.9,5.,float("nan")):
            with self.assertRaises(ValueError):
                fe.Framer(240,144,zoom)


@unittest.skipUnless(cv2 is not None,"OpenCV required for encoding test")
class ArchiveTests(unittest.TestCase):
    def test_optional_eased_export_preserves_uncertain_frames(self):
        directory=fe.export(self.root,ease=True)
        with (directory/"framing.csv").open(newline="") as file:
            rows=list(csv.DictReader(file))
        self.assertEqual([r["width_px"] for r in rows],["240"]*3)
        self.assertEqual([r["encounter"] for r in rows],["1","1",""])

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        cal = json.dumps(asdict(RIG)).encode()
        (self.root/"stereo.json").write_bytes(cal)
        meta = {"format":"RaptorBench/bird-stream-v1","processed_frames":3,
                "calibration_sha256":sha256(cal).hexdigest()}
        (self.root/"manifest.json").write_text(json.dumps(meta))
        (self.root/"timestamps.csv").write_text("frame,time_s,capture_s\n0,0,2\n1,.1,2.1\n2,.2,2.2\n")
        (self.root/"observations.csv").write_text(
            "frame,elapsed_s,segment,track_id,state,count,x1,y1,x2,y2\n"
            "0,0,1,7,tracking,1,60,62,80,82\n"
            "1,.1,1,7,tracking,1,80,62,100,82\n"
            "2,.2,1,7,tracking,1,100,62,120,82\n")
        (self.root/"association.csv").write_text(
            "frame,capture_s,segment,track_id,state,generation,encounter,decision\n"
            "0,2,1,7,tracking,0,1,new\n"
            "1,2.1,1,7,tracking,0,1,continuous\n"
            "2,2.2,1,7,ambiguous,1,,appearance_conflict\n")
        writer = cv2.VideoWriter(str(self.root/"capture.avi"),
                                 cv2.VideoWriter_fourcc(*"MJPG"),10.,(480,144))
        if not writer.isOpened():
            self.skipTest("MJPEG support unavailable")
        try:
            for x in (60,80,100):
                image = np.zeros((144,480,3),np.uint8)
                image[62:82,x:x+20,2] = 255
                image[:,240:,0] = 255
                writer.write(image)
        finally:
            writer.release()

    def test_decoded_frames_and_source_map(self):
        files = {path:path.read_bytes() for path in self.root.iterdir()}
        directory = fe.export(self.root)
        self.assertTrue(all(p.read_bytes()==content for p,content in files.items()))
        self.assertNotEqual(directory,fe.export(self.root))
        with (directory/"framing.csv").open(newline="") as file:
            rows = list(csv.DictReader(file))
        self.assertEqual([r["width_px"] for r in rows],["120","120","240"])
        self.assertEqual([r["capture_s"] for r in rows],["2.0","2.1","2.2"])
        self.assertEqual([r["encounter"] for r in rows],["1","1",""])
        capture = cv2.VideoCapture(str(directory/"framed.avi"))
        try:
            self.assertAlmostEqual(capture.get(cv2.CAP_PROP_FPS),10)
            ok,image = capture.read()
            self.assertTrue(ok)
            self.assertEqual(image.shape,(144,240,3))
            self.assertGreater(int(image[70,120,2]),200)
            self.assertLess(float(image[:,:,0].mean()),5.)
        finally:
            capture.release()

    def test_calibration_hash_and_partial_archive_rejected(self):
        cal = self.root/"stereo.json"
        original = cal.read_bytes()
        cal.write_bytes(original+b' ')
        with self.assertRaisesRegex(ValueError,"calibration"):
            fe.export(self.root)
        cal.write_bytes(original)
        (self.root/"timestamps.csv").write_text("frame,time_s,capture_s\n0,0,2\n1,.1,2.1\n")
        with self.assertRaisesRegex(ValueError,"order"):
            fe.export(self.root)
        self.assertFalse(list(self.root.glob("review_*")))

    def test_crossed_logs_rejected(self):
        path = self.root/"association.csv"
        path.write_text(path.read_text().replace("1,2.1","1,2.15"))
        with self.assertRaisesRegex(ValueError,"mismatch"):
            fe.export(self.root)
        self.assertFalse(list(self.root.glob("review_*")))


if __name__ == "__main__":
    unittest.main()
