"""Synthetic appearance, camera motion, flock logging and review checks."""
import csv
from dataclasses import asdict
from hashlib import sha256
import json
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import Mock,patch

import cv2 as cv
import numpy as np

if __package__:
    from . import encounter_review as review, flock_review, identity_guard, perception, station
    from .test_identity_guard import picture
    from .test_perception import scene, bird
    from .test_scene_warning import RIG
    from .test_station import FakeCapture
else:
    import encounter_review as review, flock_review, identity_guard, perception, station
    from test_identity_guard import picture
    from test_perception import scene, bird
    from test_scene_warning import RIG
    from test_station import FakeCapture


class AppearanceTests(unittest.TestCase):
    def setUp(self):
        self.guard = identity_guard.Guard()

    def test_partial_occlusion_and_exposure(self):
        image,box = picture()
        dim = image//2
        self.guard.check(0.,(1,7),dim,box)
        hidden = self.guard.check(.1)
        self.assertIsNone(hidden.encounter)
        self.assertIsNone(hidden.predicted_x_px)
        new = self.guard.check(.3,(2,9),dim+48,box)
        self.assertEqual(new.decision,"matched")
        self.assertAlmostEqual(new.exposure_shift,48.,delta=.1)
        self.assertGreater(new.colour,.98)
        self.assertGreater(new.contrast,7)
        self.assertGreater(new.edge_strength,2)

    def test_coloured_light_does_not_authorize_reidentification(self):
        image,box = picture()
        dim = image//2
        self.guard.check(0.,(1,3),dim,box)
        changed = dim+np.array((100,55,10),dtype=np.uint8)
        verdict = self.guard.check(.1,(2,4),changed,box)
        self.assertIsNone(verdict.encounter)
        self.assertTrue(verdict.exposure_shift==0.)

    def test_overexposure_and_blurred_gradient(self):
        image,box = picture()
        image[:]=np.arange(image.shape[1],dtype=np.uint8)[None,:,None]
        self.assertEqual(self.guard.check(0.,(1,7),image,box).decision,"weak_image")
        image[:]=255
        image[45:55,88:118]=0
        self.assertEqual(self.guard.check(.1,(1,7),image,box).decision,"weak_image")

    def test_background_compensates_a_pan(self):
        canvas=np.random.default_rng(42).integers(30,220,(240,360,3),dtype=np.uint8)
        self.guard.check(0.,(1,1),canvas,(120,84,154,118))
        self.guard.check(.1)
        second=np.roll(canvas,62,1)
        new=self.guard.check(.2,(2,1),second,(182,84,216,118))
        self.assertEqual(new.decision,'matched')
        self.assertAlmostEqual(new.compensation_px_x,62.,delta=1)
        self.assertAlmostEqual(new.compensation_px_y,0.,delta=1)
        self.assertLess(new.residual_px,1.)
        # A compatible background alone is insufficient.
        second[84:118,182:216]=255-second[84:118,182:216]
        self.assertIsNone(self.guard.check(.3,(2,1),second,(182,84,216,118)).encounter)

    def test_pan_without_background_does_not_bypass_motion_check(self):
        self.guard.check(0.,(1,5),*picture(25))
        new=self.guard.check(.1,(1,5),*picture(130))
        self.assertIsNone(new.compensation_px_x)
        self.assertEqual(new.decision,'motion_conflict')

    def test_roll_corrected_patch_after_occlusion(self):
        image=np.random.default_rng(42).integers(30,220,(240,360,3),dtype=np.uint8)
        self.guard.check(0.,(1,1),image,(250,84,284,118))
        self.guard.check(.1)
        matrix=cv.getRotationMatrix2D((180,120),9.,1.)
        rolled=cv.warpAffine(image,matrix,(360,240))
        x,y=map(round,matrix@(267,101,1))
        result=self.guard.check(.2,(2,4),rolled,(x-17,y-17,x+17,y+17))
        self.assertEqual(result.decision,"matched")
        self.assertLess(result.residual_px,1.)
        self.assertGreater(result.texture,.65)
        # A narrow silhouette cannot support the rotated crop.
        self.assertIsNone(identity_guard._describe(rolled,(80,20,92,180),.18))

    def test_staged_identity_drift(self):
        rng=np.random.default_rng(2)
        original=rng.uniform(-50,50,(144,240,3))
        other=rng.uniform(-50,50,(144,240,3))
        for i in range(10):
            angle=i*np.pi/18
            image=(110+original*np.cos(angle)+other*np.sin(angle)).astype(np.uint8)
            answer=self.guard.check(i/20,(1,7),image,(60,35,125,98))
            if answer.encounter is None:
                break
        self.assertEqual(answer.decision,'appearance_conflict')
        self.assertGreater(answer.texture,.8)


class FlockTests(unittest.TestCase):
    def item(self,x,seed=30,track=None):
        features=identity_guard._describe(*picture(seed=seed))
        return flock_review.Item((x,10,x+30,40),features,track,.95)

    def test_fragment_numbers_independent_of_tracker_resets(self):
        state=flock_review.Fragments()
        a=[self.item(12,30,1),self.item(64,31,2)]
        b=[self.item(63,31,1),self.item(14,30,2)]
        self.assertEqual(state.observe(0,.1,a),[(1,"new"),(2,"new")])
        self.assertEqual(state.observe(1,.2,b),[(2,"continued"),(1,"continued")])
        self.assertEqual(state.observe(3,.4,b),[(3,"new"),(4,"new")])
        self.assertEqual(state.observe(4,.9,b),[(5,"new"),(6,"new")])

    def test_lookalikes_and_crossings_abstain(self):
        state=flock_review.Fragments()
        a=[self.item(10),self.item(42)]
        state.observe(0,.1,a)
        self.assertEqual(state.observe(1,.2,a),[(None,"ambiguous")]*2)
        state.observe(2,.3,[self.item(10),self.item(42,33)])
        self.assertEqual(state.observe(3,.4,[self.item(42),self.item(10,33)]),
                         [(None,"crossing")]*2)
        for items in ([self.item(10),self.item(24)], [self.item(10,30,1),self.item(80,40,1)]):
            self.assertEqual(state.observe(5,.6,items),[(None,"overlap or duplicate")]*2)
        crowded=[self.item(24)]*17
        self.assertEqual(state.observe(6,.7,crowded),[(None,"crowded")]*17)

    def test_one_detector_pass_distinguishes_crossing_and_halt(self):
        images=[np.zeros((140,240,3),np.uint8)]*3
        with tempfile.TemporaryDirectory() as work:
            folder=Path(work)/'session'
            detector=Mock(task="detect",names={14:"bird",9:"other"},predictor=None)
            detector.track.side_effect=[scene(bird(1,x=20),bird(2,x=145),bird(8,cls=9)),
                                        scene(bird(1,x=45),bird(2,x=55))]
            camera=FakeCapture(images,folder)
            saved=[]
            with patch.object(station,'Capture',return_value=camera), \
                 patch.object(perception,'_load_models',return_value=(detector,None)):
                station.process_stream(station.Settings(0,Path("bird.pt"),output=folder),
                                       threading.Event(),threading.Event(),
                                       lambda _,row:saved.append(row))
            self.assertEqual(detector.track.call_count,2)
            self.assertEqual([x['state'] for x in saved],['tracking','ambiguous','ambiguous'])
            self.assertEqual([x['count'] for x in saved],[2,2,0])
            with (folder/'detections.csv').open() as stream:
                raw=list(csv.DictReader(stream))
            self.assertEqual([r['frame'] for r in raw],['0','0','1','1'])
            self.assertEqual([r['track_id'] for r in raw],['1','2','1','2'])
            self.assertTrue(all(r['count']=='2' and r['detector_class_id']=='14' for r in raw))


def readcsv(folder):
    with (folder/'review.csv').open() as stream:
        return list(csv.DictReader(stream))


class ReviewTests(unittest.TestCase):
    def setUp(self):
        temp=tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root=Path(temp.name)
        self.a=self.archive('A')

    def archive(self,name,patterns=(0,0,0),label='eagle'):
        folder=self.root/name
        folder.mkdir()
        calibration=json.dumps(asdict(RIG)).encode()
        (folder/'stereo.json').write_bytes(calibration)
        data=dict(format="RaptorBench/bird-stream-v1",end_reason="stopped",
                  detector_sha256='a'*64, class_id=3,label=label,
                  calibration_sha256=sha256(calibration).hexdigest(),
                  processed_frames=len(patterns))
        (folder/"manifest.json").write_text(json.dumps(data))
        writer=cv.VideoWriter(str(folder/"capture.avi"),cv.VideoWriter_fourcc(*"MJPG"),
                              5.,(2*RIG.width,RIG.height))
        if not writer.isOpened():
            self.skipTest("MJPEG encoding unavailable")
        try:
            with (folder/"timestamps.csv").open("w") as timestamps, \
                 (folder/"observations.csv").open("w") as records, \
                 (folder/"association.csv").open("w") as evidence:
                timestamps.write("frame,time_s,capture_s\n")
                records.write("frame,elapsed_s,segment,track_id,state,count,x1,y1,x2,y2\n")
                evidence.write("frame,capture_s,segment,track_id,state,generation,encounter,decision\n")
                for i,pattern in enumerate(patterns):
                    image=picture(seed=30+pattern)[0]
                    writer.write(np.hstack((image,image)))
                    timestamps.write(f"{i},{i*.2},{2+i*.2}\n")
                    records.write(f"{i},{i*.2},1,7,tracking,1,70,18,130,78\n")
                    evidence.write(f"{i},{2+i*.2},1,7,tracking,0,{i//3+1},continuous\n")
        finally:
            writer.release()
        return folder

    def test_same_pattern_produces_unverified_candidate(self):
        b=self.archive('B')
        original={p:p.read_bytes() for d in (self.a,b) for p in d.iterdir()}
        output=review.export(self.a,b,self.root)
        html=(output/'review.html').read_text()
        self.assertIn("data:image/jpeg;base64,",html)
        row,=readcsv(output)
        self.assertEqual(row["review_status"],"unverified")
        self.assertEqual(row["verified_individual_id"],"")
        self.assertEqual(row["frames_a"],"0 1 2")
        self.assertTrue(all(p.read_bytes()==content for p,content in original.items()))

    def test_passive_group_export_roundtrip_and_bad_count(self):
        with (self.a/"detections.csv").open("w") as data,(self.a/"observations.csv").open("w") as obs:
            detections=csv.writer(data)
            detections.writerow(station.DETECTION_FIELDS)
            obs.write("frame,elapsed_s,segment,count,detector_class_id,detector_label\n")
            for i in range(3):
                obs.write(f"{i},{i*.2},1,2,3,eagle\n")
                for j,x in enumerate((72,103)):
                    detections.writerow((i,i*.2,1,j,2,.95,x,23,x+24,70,3,"eagle"))
        with flock_review.export(self.a).open() as saved:
            rows=list(csv.DictReader(saved))
        self.assertEqual(len(rows),6)
        self.assertEqual([r["fragment"] for r in rows],["1","2"]*3)
        (self.a/"detections.csv").write_text(",".join(station.DETECTION_FIELDS))
        with self.assertRaisesRegex(ValueError,"do not match"):
            flock_review.export(self.a)
        self.assertEqual(len(list(self.a.glob("flock_*.csv"))),1)

    def test_lookalikes_are_all_ambiguous(self):
        b=self.archive('B',patterns=(0,)*6)
        results=readcsv(review.export(self.a,b))
        self.assertEqual({r['encounter_b'] for r in results},{'1','2'})
        self.assertTrue(all(r['review_status']=='ambiguous' for r in results))

    def test_single_pair_and_mismatches_withheld(self):
        for i,patterns in enumerate([(0,1,1),(1,1,1),(0,)]):
            b=self.archive(str(i),patterns=patterns)
            row,=readcsv(review.export(self.a,b))
            self.assertEqual(row['review_status'],'no supported comparison')
            self.assertEqual(row['encounter_b'],'')

    def test_reject_same_recording_other_class_and_unfinished(self):
        b=self.archive('B',label="kite")
        with self.assertRaisesRegex(ValueError,"two different"):
            review.export(self.a,self.a)
        with self.assertRaisesRegex(ValueError,"same model"):
            review.export(self.a,b)
        c=self.archive('C')
        path=c/'manifest.json'
        path.write_text(path.read_text().replace('stopped','error'))
        with self.assertRaisesRegex(ValueError,"completed"):
            review.export(self.a,c)

    def test_malformed_logs_and_escaped_html(self):
        a,b=[self.archive(name,label='<img onerror=alert()>') for name in ('C','D')]
        output=review.export(a,b)
        self.assertIn("&lt;img onerror",(output/'review.html').read_text())
        (a/'association.csv').write_text('invalid')
        with self.assertRaisesRegex(ValueError,"Missing or out-of-order"):
            review.export(a,b)


if __name__=="__main__":
    unittest.main()
