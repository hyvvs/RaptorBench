"""Research proposals use synthetic observations only."""
from dataclasses import replace
from types import SimpleNamespace
import csv
import json
import math
from pathlib import Path
import tempfile
import unittest

import numpy as np

if __package__:
    from . import behaviour, example_study, science_motion as motion, study_report
else:
    import behaviour, example_study, science_motion as motion, study_report


class Suggestions(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.log, _ = example_study.make_example(tmp.name,video=False)
        self.book = behaviour.Journal(self.log)
        self.first = motion.interval(self.book,1,0,47)

    def test_journal_drafts_are_inert_until_edited_and_saved(self):
        results,_ = motion.suggest(self.book,self.first)
        self.assertEqual([r.label for r in results],["Straight motion (image)"])
        entry = behaviour.Entry(1,0,47,"","", "High","original note")
        draft = behaviour.draft(entry,results[0])
        self.assertEqual((draft.confidence,draft.species),("Unrated",""))
        self.assertIn("original note",draft.notes)
        self.assertIn("frames 0–47",draft.notes)
        self.assertFalse(self.book.output.exists())
        self.book.save(replace(draft,behaviour="Reviewed motion",confidence="Moderate"))
        report = study_report.export(self.book.output)
        self.assertIn("Reviewed motion",report.read_text(encoding="utf-8"))
        self.assertNotIn("Straight motion (image)",report.read_text(encoding="utf-8"))

    def test_practice_turn_and_abstention(self):
        second = motion.interval(self.book,2,60,107)
        proposals,_ = motion.suggest(self.book,second)
        self.assertEqual(proposals[0].label,"Turn (image)")
        for short in (motion.interval(self.book,1,0,8), replace(second,boxes={}),
                      replace(second,samples=second.samples[:8]+second.samples[24:])):
            proposals,note = motion.suggest(self.book,short)
            self.assertFalse(proposals)
            self.assertTrue(note)

    def test_abstain_on_invalid_frames_or_changed_detection_file(self):
        with self.assertRaises(ValueError):
            motion.interval(self.book,1,47,60)
        with self.assertRaises(ValueError):
            motion.interval(self.book,1,8,7)
        with self.log.open("a") as f:
            f.write("\n")
        with self.assertRaises(ValueError):
            motion.interval(self.book,1,0,47)

    def test_clear_and_uncertain_relative_range(self):
        samples = [s|dict(range_m=10+s["t"],near_m=9.95+s["t"]) for s in self.first.samples]
        result = motion.suggest(self.book,replace(self.first,samples=samples))[0]
        self.assertIn("Increasing separation",[r.label for r in result])
        for bad in ([s|dict(near_m=4) for s in samples],samples[:-1]+[self.first.samples[-1]]):
            result = motion.suggest(self.book,replace(self.first,samples=bad))[0]
            self.assertEqual([r.label for r in result],["Straight motion (image)"])

    def test_tied_poses_and_positions_only(self):
        positions = self.log.with_name("stereo_positions.csv")
        guidance = self.log.with_name("guidance.jsonl")
        samples = [s|dict(range_m=10.,near_m=9.9) for s in self.first.samples]
        with positions.open("x",newline="") as file, guidance.open("x") as guide:
            out = csv.writer(file)
            out.writerow("frame capture_s generation state segment track_id forward_m right_m down_m range_m near_m far_m".split())
            print(json.dumps(dict(model_sha256=self.book.model,class_id=0)),file=guide)
            for s in samples:
                t = s["t"]
                out.writerow((s["frame"],100+t,2,"tracking",1,1,10,0,0,10,9.9,10.1))
                pose = dict(stamp=100+t,east=0,north=t*5,alt=120-2*t,roll=0,pitch=0,yaw=0)
                print(json.dumps(dict(frame=s["frame"],capture_s=100+t,generation=2,
                                      vision="tracking",pose=pose)),file=guide)
        def labels():
            results,_ = motion.suggest(self.book,replace(self.first,samples=samples,boxes={}))
            return [r.label for r in results]
        self.assertEqual(labels(),["Straight motion (estimated ground track)","Estimated descent"])
        original = guidance.read_text()
        for bad in (original.replace(self.book.model,"b"*64),
                    original.replace('"generation": 2','"generation": 3'),
                    original.replace('"stamp": 10','"stamp": 11'), "invalid"):
            guidance.write_text(bad)
            self.assertEqual(labels(),[])

    def test_sustained_ground_candidates_and_abstention(self):
        def line(t,dz):
            return (t*10,0,100+t*dz)
        def circle(t,dz):
            a=t*math.tau/8
            return (16*math.cos(a),16*math.sin(a),100+t*dz)
        def review(path,dz,scale=1.,indices=range(81)):
            return motion._sustained([(i*.1,path(i*.1,dz)) for i in indices],scale)
        self.assertIn("thermal",review(circle,1.)[0].evidence)
        self.assertIn("Sustained circling",review(circle,0.)[0].label)
        self.assertIn("Glide-like",review(line,-1.)[0].label)
        self.assertIn("dive candidate",review(line,-8.)[0].label)
        accelerating=lambda t,d:(t*10,0,100-.5*t*t)
        self.assertIn("Accelerating descent",review(accelerating,0.)[0].label)
        self.assertFalse(review(accelerating,0.,scale=3.))
        self.assertFalse(review(line,0.))
        self.assertFalse(review(line,-3.))
        self.assertFalse(review(line,-1.,scale=3.))
        self.assertFalse(review(circle,1.,scale=12.))
        self.assertFalse(review(circle,1.,indices=range(50)))
        self.assertFalse(review(line,-8.,indices=[i for i in range(81) if i not in range(30,40)]))
        self.assertFalse(review(lambda t,d:circle(abs(4-t),d),0.))
        self.assertFalse(review(lambda t,d:line(t if t<4 else 4+2*(t-4),d),-1.))

    def test_long_survey_requires_paired_log_evidence(self):
        samples=[s|dict(t=i*.2,range_m=10.,near_m=9.9) for i,s in enumerate(self.first.samples)]
        data=replace(self.first,samples=samples,boxes={})
        positions=self.log.with_name("stereo_positions.csv")
        guidance=self.log.with_name("guidance.jsonl")
        self.assertFalse(motion.suggest(self.book,data)[0])
        with positions.open("x",newline="") as file, guidance.open("x") as guide:
            out=csv.writer(file)
            out.writerow("frame capture_s generation state segment track_id forward_m right_m down_m range_m near_m far_m".split())
            print(json.dumps(dict(model_sha256=self.book.model,class_id=0)),file=guide)
            for s in samples:
                t=s["t"]
                out.writerow((s["frame"],100+t,2,"tracking",1,1,10,0,0,10,9.9,10.1))
                pose=dict(stamp=100+t,east=0,north=t*10,alt=120-t,roll=0,pitch=0,yaw=0)
                print(json.dumps(dict(frame=s["frame"],capture_s=100+t,generation=2,
                                      vision="tracking",pose=pose)),file=guide)
        labels=[r.label for r in motion.suggest(self.book,data)[0]]
        self.assertIn("Glide-like trajectory",labels)
        guidance.write_text(guidance.read_text().replace('"generation": 2','"generation": 3',1))
        self.assertFalse(motion.suggest(self.book,data)[0])

    def test_camera_manifest(self):
        with self.assertRaises(ValueError):
            motion.review_rig(self.book,lambda:None)
        path = self.log.with_name("manifest.json")
        manifest = dict(detector_sha256=self.book.model,class_id=0,format="RaptorBench/field-v1",calibration=None)
        path.write_text(json.dumps(manifest))
        self.assertIsNone(motion.review_rig(self.book,lambda:None))
        path.write_text(json.dumps(manifest|dict(format="RaptorBench/bird-stream-v1",calibration_sha256="b"*64)))
        with self.assertRaisesRegex(ValueError,"calibration"):
            motion.review_rig(self.book,lambda:self.log)

    def test_survey_association_gap_blocks_inference(self):
        path = self.log.with_name("association.csv")
        with path.open("x",newline="") as f:
            out = csv.writer(f)
            out.writerow("frame generation encounter state segment track_id".split())
            for frame in range(48):
                out.writerow([frame,0,1 if frame<24 else 2,"tracking",1,1])
        self.assertTrue(motion.interval(self.book,1,1,20).complete)
        with self.assertRaisesRegex(ValueError,"one visual encounter"):
            motion.interval(self.book,1,0,47)

    def test_behaviour_classifier_and_abstention(self):
        def read(frame):
            return np.zeros((300,560,3),dtype=np.uint8)
        def run(votes,score):
            def predict(crops,**kwargs):
                self.assertEqual(len(crops),15)
                self.assertEqual(crops[0].shape,(29,29,3))
                return [SimpleNamespace(probs=SimpleNamespace(top1=int(i>=votes),top1conf=score))
                        for i in range(len(crops))]
            fake = SimpleNamespace(task="classify",names=["Feeding","Gliding"],predict=predict)
            return motion.classify(self.first,read,None,fake,"b"*64)
        suggestions,_ = run(12,.81)
        self.assertEqual(suggestions[0].label,"Feeding")
        self.assertIn("12/15",suggestions[0].evidence)
        self.assertIn("b"*64,suggestions[0].evidence)
        self.assertFalse(run(11,.99)[0])
        self.assertFalse(run(15,.79)[0])
        with self.assertRaises(ValueError):
            run(15,float("nan"))


if __name__=="__main__":
    unittest.main()
