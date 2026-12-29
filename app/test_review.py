import csv
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
from types import SimpleNamespace as Obj
import unittest
from unittest.mock import Mock
import numpy as np
if __package__:
    from .review import Flock, review_stream
    from .vision_support import _Bird
    from .bench import board_report
    from .measurements import describe
else:
    from review import Flock, review_stream
    from vision_support import _Bird
    from bench import board_report
    from measurements import describe


def sample(i=0,stereo=True):
    image=np.zeros((80,160,3),dtype=np.uint8)
    image[20:50,10:40,2]=210
    xyz=np.zeros_like(image,dtype=np.float32)
    xyz[:,:,:]=[0,0,22]
    xyz[20:50,10:40,:]=[0,0,10-i*0.25]
    xyz[20:50,110:140,:]=[0,0,17+i*0.25]
    return Obj(index=i,time_s=i*0.25,bgr=image,xyz=xyz if stereo else None)


def mask(i):
    m=np.zeros((80,160))
    x=10+100*i
    m[20:50,x:x+30]=1
    return m


class TestFlock(unittest.TestCase):
    a=_Bird(1,.95,(4,15,50,54),0)
    b=_Bird(2,.96,(100,13,145,54),1)

    def test_independent_range_and_rate(self):
        session=Flock()
        for i in range(4):
            rows=session.process(sample(i),[self.b,self.a],mask)
        self.assertEqual([r["range_m"] for r in rows],[17.75,9.25])
        self.assertEqual([r["relative_range_rate_mps"] for r in rows],[1,-1])
        self.assertNotEqual(rows[0]["segment"],rows[1]["segment"])

    def test_abstain_without_depth_or_mask(self):
        s=Flock()
        self.assertIsNone(s.process(sample(0,False),[self.a],mask)[0]["range_m"])
        self.assertIsNone(s.process(sample(1),[self.a])[0]["range_m"])
        self.assertIsNone(s.process(sample(2),[self.a],lambda i:mask(0)[:50])[0]["range_m"])

    def test_invalid_depth_never_reused(self):
        s=Flock()
        for i in range(3):s.process(sample(i),[self.a],mask)
        fourth=sample(3)
        fourth.xyz[:]=np.nan
        self.assertIsNone(s.process(fourth,[self.a],mask)[0]["range_m"])
        self.assertIsNone(s.process(sample(4),[self.a],mask)[0]["relative_range_rate_mps"])

    def test_reject_mixed_surfaces_and_minimum_pixels(self):
        self.assertIsNone(describe(np.ones((29,3))))
        self.assertIsNone(describe(np.array([[0,0,1.0]]*20+[[0,0,4.0]]*20)))

    def test_identity_loss_requires_a_new_segment(self):
        s=Flock()
        start=s.process(sample(0),[self.a,self.b],mask)
        s.process(sample(1),[self.b],mask)
        rows=s.process(sample(2),[self.a,self.b],mask)
        self.assertNotEqual(rows[0]["segment"],start[0]["segment"])
        self.assertEqual(rows[1]["segment"],start[1]["segment"])
        self.assertIsNone(rows[0]["relative_range_rate_mps"])
        self.assertEqual(rows[1]["relative_range_rate_mps"],1.)

    def test_overlap_withholds_measurements(self):
        s=Flock()
        first=s.process(sample(),[self.a],mask)
        collision=_Bird(2,.91,(10,20,45,55),1)
        rows=s.process(sample(1),[self.a,collision],mask)
        self.assertTrue(all(r["state"]=="ambiguous" and r["range_m"] is None for r in rows))
        next_rows=s.process(sample(2),[self.a],mask)
        self.assertNotEqual(first[0]["segment"],next_rows[0]["segment"])

    def test_separate_species_histories(self):
        def classify(img,**kwargs):
            label="A" if img[:,:,2].max()>0 else "B"
            return [Obj(probs=Obj(top1=0,top1conf=.93),names={0:label})]
        s=Flock(classify)
        for i in range(3):
            rows=s.process(sample(i),[self.a,self.b],mask)
            if i<2:self.assertEqual([r["species_suggestion"] for r in rows],["unknown","unknown"])
        self.assertEqual([r["species_suggestion"] for r in rows],["A","B"])

    def test_timing(self):
        s=Flock()
        s.process(sample(),[self.a],mask)
        with self.assertRaises(ValueError):s.process(sample(),[self.a],mask)

    def test_full_mock_review_filter_preserves_mask_index(self):
        class Boxes:
            xyxy=np.array([[0,0,6,6],[4,15,50,54],[100,13,145,54]])
            id=np.array([9,1,2])
            conf=np.array([.88,.97,.99])
            cls=np.array([0,14,14])
            def __len__(self):return 3
        masks=[Obj(cpu=lambda n=n:Obj(numpy=lambda:mask(n))) for n in (1,0,1)]
        model=Mock(task="segment",names={0:"person",14:"bird"})
        model.track.return_value=[Obj(boxes=Boxes(),masks=Obj(data=masks))]
        with TemporaryDirectory() as work:
            folder=Path(work)/"birds"
            stats=review_stream([sample(i) for i in range(3)],model,None,folder)
            self.assertEqual((stats["segments"],stats["sightings"],stats["ranged"]),(2,6,6))
            self.assertEqual(len(list((folder/"crops").glob("*.jpg"))),2)
            with (folder/"birds.csv").open() as f:
                rows=list(csv.DictReader(f))
            self.assertEqual([float(r["range_m"]) for r in rows[:2]],[10.,17.])
            with self.assertRaises(FileExistsError):review_stream([],model,None,folder)

    def test_measured_board_coverage(self):
        frames=[sample(0),sample(1),sample(2),sample(3)]
        frames[-1].xyz[:]=np.nan
        with TemporaryDirectory() as work:
            result=board_report(frames,21.5,4,Path(work)/"bench")
            self.assertEqual(result["range_m"]["coverage"],.75)
            self.assertEqual(result["range_m"]["p95_absolute_error"],.5)
            self.assertEqual(result["relative_rate_mps"]["scored_frames"],1)
            cancelled=Event()
            cancelled.set()
            with self.assertRaises(InterruptedError):
                board_report(frames,21.5,4,Path(work)/"cancel",cancel=cancelled)
            self.assertFalse((Path(work)/"cancel"/"report.json").exists())


if __name__=="__main__":unittest.main()
