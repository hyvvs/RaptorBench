"""Frame-level observation, event and video review on synthetic recordings."""
import csv
import json
from pathlib import Path
import tempfile
import unittest

if __package__:
    from . import example_study, session_dashboard as sd, behaviour
else:
    import example_study, session_dashboard as sd, behaviour


def rows(path):
    with path.open(encoding="utf-8-sig",newline="") as src:
        return list(csv.DictReader(src))


def write(path,values):
    with path.open("w",encoding="utf-8",newline="") as dst:
        writer=csv.DictWriter(dst,fieldnames=values[0].keys())
        writer.writeheader()
        writer.writerows(values)


class DashboardTests(unittest.TestCase):
    def setUp(self):
        tmp=tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.log,_=example_study.make_example(tmp.name,video=False)
        self.folder=self.log.parent

    def test_synthetic_movements_and_marker_times(self):
        original=self.log.read_bytes()
        page=sd.export(self.folder)
        markers=rows(page.with_name("events.csv"))
        self.assertEqual([r["event"] for r in markers],["Straight motion (image)","Lost visual contact","Turn (image)"])
        self.assertEqual(markers[1]["start_frame"],"48")
        self.assertEqual(markers[1]["end_frame"],"59")
        self.assertEqual(float(markers[1]["start_s"]),4.)
        self.assertEqual(self.log.read_bytes(),original)
        self.assertFalse(self.log.with_suffix(".behaviour.csv").exists())
        self.assertNotEqual(sd.export(self.log),page)
        contents=page.read_text(encoding="utf-8")
        self.assertIn("No distance measurements",contents)
        self.assertNotIn(str(self.folder),contents)
        self.assertNotIn("data:image",contents)
        self.assertNotIn("https:",contents)
        checks=rows(page.with_name("frame_checks.csv"))
        self.assertEqual(len(checks),108)
        self.assertEqual(checks[50]["status"],"No detection")

    def test_notes_private_and_annotations_protected(self):
        book=behaviour.Journal(self.log)
        book.save(behaviour.Entry(1,1,7,"Species X","=1+1 <svg onload='x'>","High","Private lab note"))
        page=sd.export(self.log)
        contents=page.read_text(encoding="utf-8")
        self.assertNotIn("Private lab note",contents)
        self.assertNotIn("Species X",contents)
        self.assertNotIn("<svg onload",contents)
        self.assertIn("&lt;svg",contents)
        entry=next(r for r in rows(page.with_name("events.csv")) if r["source"]=="Observed")
        self.assertTrue(entry["event"].startswith("'="))
        self.assertIn("High",entry["evidence"])
        self.log.write_bytes(self.log.read_bytes()+b"\n")
        with self.assertRaisesRegex(ValueError,"Journal belongs"):
            sd.export(self.log)

    def test_recording_without_tracks(self):
        values=rows(self.log)
        for r in values:
            r.update(state="searching",count=0,track_id="")
        write(self.log,values)
        page=sd.export(self.log)
        self.assertIn("No confirmed tracks",page.read_text(encoding="utf-8"))
        self.assertFalse(rows(page.with_name("events.csv")))

    def test_multiple_individual_boxes(self):
        values=rows(self.log)
        boxes=[]
        for r in values:
            if 12<=int(r["frame"])<=14:
                r["count"]="2"
            boxes.extend(dict(frame=r["frame"],elapsed_s=r["elapsed_s"],count=r["count"]) for _ in range(int(r["count"])))
        write(self.log,values)
        side=self.folder/"detections.csv"
        write(side,boxes)
        page=sd.export(self.log)
        markers=rows(page.with_name("events.csv"))
        groups=[r for r in markers if r["source"]=="Group"]
        self.assertEqual(len(groups),1)
        self.assertEqual((groups[0]["start_frame"],groups[0]["end_frame"]),("12","14"))
        self.assertIn("Peak count 2",page.read_text(encoding="utf-8"))
        write(side,boxes[:-1])
        with self.assertRaisesRegex(ValueError,"Missing frames"):
            sd.export(self.log)

    def test_stereo_goal_crossing_and_wide_uncertainty(self):
        values=rows(self.log)
        for i,r in enumerate(values):
            r.update(desired_m=50,processing_ms=12)
            if i<48:
                d=62-i*.5
                r.update(near_m=d-.25,far_m=d+.25,range_m=d)
        write(self.log,values)
        def events():
            return [r for r in rows(sd.export(self.log).with_name("events.csv")) if r["source"]=="Proximity"]
        marks=events()
        self.assertEqual(len(marks),1)
        self.assertEqual(marks[0]["start_frame"],"25")
        self.assertEqual(marks[0]["evidence"].count("Straight motion"),2)
        for r in values[:48]:
            r["near_m"]="20"
        write(self.log,values)
        self.assertEqual(events(),[])

    def test_appearance_veto_motion_and_quality(self):
        values=rows(self.log)
        data=[]
        for i,r in enumerate(values):
            data.append(dict(frame=i,capture_s=100+float(r["elapsed_s"]),state=r["state"],segment=r["segment"],
                             track_id=r["track_id"],generation=0,encounter=r["track_id"],
                             decision="continuous" if r["track_id"] else "no_measurement",
                             compensation_px_x=3,compensation_px_y=4,edge_strength=24,contrast=13))
        data[8].update(state="ambiguous",encounter="",decision="appearance_conflict")
        data[30].update(encounter="",decision="minimum_crossing")
        side=self.folder/"association.csv"
        write(side,data)
        page=sd.export(self.log)
        records=rows(page.with_name("frame_checks.csv"))
        self.assertEqual(records[8]["status"],"Uncertain")
        self.assertEqual(records[8]["camera_shift_px"],"5.0")
        self.assertEqual(records[8]["edge_strength"],"24.0")
        self.assertIn("Minimum distance alert",page.read_text(encoding="utf-8"))
        data[72].update(capture_s=72000)
        write(side,data)
        with self.assertRaisesRegex(ValueError,"camera times"):
            sd.export(self.log)

    def test_reject_bad_timing_and_alignment(self):
        values=rows(self.log)
        values[18]["elapsed_s"]=values[17]["elapsed_s"]
        write(self.log,values)
        with self.assertRaises(ValueError):
            sd.export(self.log)
        self.assertFalse(list(self.folder.glob("session_review_*")))

    def test_validate_timestamp_companion(self):
        data=[dict(frame=i,time_s=r["elapsed_s"]) for i,r in enumerate(rows(self.log))]
        path=self.folder/"timestamps.csv"
        write(path,data)
        self.assertTrue(sd.export(self.log).is_file())
        data[23]["time_s"]=20
        write(path,data)
        with self.assertRaisesRegex(ValueError,"timestamps"):
            sd.export(self.log)

    def test_large_frame_gap(self):
        values=rows(self.log)
        for r in values[12:]:
            r["elapsed_s"]=float(r["elapsed_s"])+.6
        write(self.log,values)
        page=sd.export(self.log)
        markers=rows(page.with_name("events.csv"))
        self.assertEqual(sum(r["source"]=="Timing" for r in markers),1)
        self.assertFalse(any(int(r["start_frame"])<12<=int(r["end_frame"]) for r in markers if r["source"]=="Movement"))

    def test_recording_review_counts_empty_frames(self):
        from_keys=("frame","elapsed_s","state","segment","track_id","range_m","detector_class_id",
                   "detector_sha256","detector_label","relative_range_rate_mps")
        bird=self.folder/"birds.csv"
        frame=self.folder/"frames.csv"
        values=rows(self.log)
        values[0]["count"]=2
        data=[{k:r[k] for k in from_keys} for r in values if r["count"]!="0"]
        write(bird,[data[0]|dict(segment="3",track_id="5")]+data)
        write(frame,[dict(frame=r["frame"],elapsed_s=r["elapsed_s"],detections=r["count"]) for r in values])
        page=sd.export(bird)
        checks=rows(page.with_name("frame_checks.csv"))
        self.assertEqual(len(checks),108)
        self.assertEqual(checks[0]["status"],"Multiple")
        self.assertEqual(checks[48]["status"],"No detection")
        with self.assertRaisesRegex(ValueError,"exactly one"):
            sd.export(self.folder)

    def test_bad_manifest_and_partial_archive(self):
        path=self.folder/"manifest.json"
        m=dict(processed_frames=1,detector_sha256=example_study.PATTERN_ID,class_id=0,end_reason="error")
        path.write_text(json.dumps(m))
        with self.assertRaisesRegex(ValueError,"manifest"):
            sd.export(self.log)
        m["processed_frames"]=108
        path.write_text(json.dumps(m))
        self.assertIn("Partial session",sd.export(self.log).read_text(encoding="utf-8"))

    def test_video_quality_and_reel_round_trip(self):
        try:
            import cv2
        except ImportError:
            self.skipTest("Requires OpenCV")
        example_study._video(behaviour.Journal(self.log))
        raw=self.folder/"capture.avi"
        original=raw.read_bytes()
        page=sd.export(self.log,True,highlights=True)
        self.assertIn("data:image/jpeg;base64,",page.read_text(encoding="utf-8"))
        checks=rows(page.with_name("frame_checks.csv"))
        self.assertEqual(len([r for r in checks if r["sample_edge_score"]]),36)
        selected=rows(page.with_name("highlight_frames.csv"))
        self.assertTrue(1<len(selected)<=len(checks))
        self.assertEqual([int(r["clip_frame"]) for r in selected],list(range(len(selected))))
        self.assertEqual([int(r["source_frame"]) for r in selected],sorted({int(r["source_frame"]) for r in selected}))
        self.assertTrue(page.with_name("highlights.avi").is_file())
        self.assertEqual(original,raw.read_bytes())

    def test_reel_cleanup_on_error(self):
        try:
            import cv2
        except ImportError:
            self.skipTest("Requires OpenCV")
        with self.assertRaisesRegex(ValueError,"original camera"):
            sd.export(self.log,highlights=True)
        self.assertFalse(list(self.folder.glob("session_review_*")))


if __name__=="__main__":
    unittest.main()
