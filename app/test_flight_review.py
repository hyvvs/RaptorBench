"""Cross-check recorded camera data, desktop launcher and PX4 speed export using fixtures."""
from pathlib import Path
from tempfile import TemporaryDirectory
import csv
import json
from threading import Event
from types import SimpleNamespace as Obj
import unittest
from unittest.mock import patch, Mock

if __package__:
    from . import station, review, flight_review as fr, start, flight_log, perception
    from .test_review import sample
    from .test_postflight import ground, air
    from .test_review_selection import model_for
    from .model_catalog import Selection, file_digest
else:
    import station, review, flight_review as fr, start, flight_log, perception
    from test_review import sample
    from test_postflight import ground, air
    from test_review_selection import model_for
    from model_catalog import Selection, file_digest


class Session(unittest.TestCase):
    def setUp(self):
        work = TemporaryDirectory()
        self.addCleanup(work.cleanup)
        self.root = Path(work.name).resolve()
        self.csv = self.root / "observations.csv"
        self.speeds = self.root / "speeds.csv"
        self.page = self.root / "report"
        self.detector = self.root / "custom.pt"
        self.detector.write_bytes(b"synthetic test only")
        self.sel = Selection(self.detector,file_digest(self.detector),"segment",2,"golden_eagle")
        self.rows = [self.row(i) for i in range(5)]
        self.write()

    def row(self,i):
        depth = Obj(range_m=30+i,near_m=28+i,far_m=32+i,disparity_px=12,matches=7,score=.9)
        return station.measurement(Obj(index=i,time_s=i/4), 1, perception.Observation("tracking",4),
                                   depth, 24, 5., detector_info=("custom.pt",self.sel.digest,2,self.sel.label),
                                   desired=33)
    def write(self):
        with self.csv.open("w",encoding="utf-8",newline="") as stream:
            out=csv.DictWriter(stream,fieldnames=station.FIELDS)
            out.writeheader()
            out.writerows(self.rows)

    def test_goal_signed_difference_and_profile_roundtrip(self):
        self.assertEqual(self.rows[0]["gap_minus_goal_m"],-3)
        self.assertEqual(self.rows[4]["gap_minus_goal_m"],1)
        cfg=station.Settings(0, minimum=24, desired=30)
        path=self.root/"profile.json"
        station.save_profile(path,cfg)
        self.assertEqual(station.read_profile(path),cfg)
        logged=fr.read_tracks(self.csv)
        self.assertEqual((logged["desired_m"],logged["minimum_m"]),(33,24))
        self.assertEqual(logged["tracks"][0]["samples"][0]["near_m"],28)

    def test_goal_validation(self):
        for goal in [float("inf"),float("nan"),-1,0,9,10]:
            with self.assertRaises(ValueError):
                station.Settings(0,minimum=10,desired=goal)

    def test_no_depth_no_goal_difference(self):
        row=station.measurement(Obj(index=0,time_s=0),1,perception.Observation("tracking",1),
                                None,10,5.,desired=24)
        self.assertIsNone(row["gap_minus_goal_m"])
        self.assertEqual(row["distance_check"],"Range unknown")

    def test_review_selection_integrates_both_ground_and_air(self):
        review.review_stream([sample(i) for i in range(4)],model_for("segment"),None,
                             self.root/"review",selection=self.sel)
        times=[10_000_000+i*250000 for i in range(4)]
        flight_log.export(Obj(data_list=[ground(times),air(times)]),self.speeds)
        rows=self.root/"review"/"birds.csv"
        payload=fr.read_tracks(rows,self.speeds,10)
        self.assertEqual(payload["matched"],4)
        self.assertEqual(payload["label"],self.sel.label)
        self.assertEqual(payload["class_id"],2)
        samples=payload["tracks"][0]["samples"]
        self.assertEqual([r["ground_mps"] for r in samples],[0,1,2,3])
        self.assertEqual([r["air_mps"] for r in samples],[11,12,13,14])
        self.assertTrue(all(r["air_publication_only"] for r in samples))
        self.assertEqual([r["range_m"] for r in samples],[17,17.25,17.5,17.75])
        fields=dict(observations=str(rows),speeds_csv=str(self.speeds),clock="10,0")
        args=start.prepare("timeline",fields,False,str(self.root))
        msg=start.run_task("timeline",args,lambda n:None,Event())
        self.assertIn("4 with speed data",msg)
        self.assertTrue((args["out"]/"Flight_review.html").is_file())
        with (args["out"]/"aligned.csv").open(newline="",encoding="utf8") as file:
            table=list(csv.DictReader(file))
        self.assertEqual(table[3]["air_mps"],"14.0")

    def test_older_station_file_no_goal_fields(self):
        for r in self.rows:
            del r["gap_minus_goal_m"], r["desired_m"]
        with self.csv.open("w",newline="",encoding="utf8") as f:
            w=csv.DictWriter(f, fieldnames=self.rows[0])
            w.writeheader()
            w.writerows(self.rows)
        self.assertIsNone(fr.read_tracks(self.csv)["desired_m"])

    def test_alignment_optional_and_explicit(self):
        for speed,clock in [("","5"),(str(self.speeds),""),(str(self.speeds),"nan")]:
            fields=dict(observations=str(self.csv),speeds_csv=speed,clock=clock)
            with self.assertRaises(ValueError):
                start.prepare("timeline",fields,False,str(self.root))
        with self.assertRaises(ValueError):
            fr.read_tracks(self.csv,self.speeds,None)
        self.assertEqual(fr.read_tracks(self.csv)["matched"],0)

    def test_no_overlap_raises(self):
        flight_log.export(Obj(data_list=[air([2000000])]),self.speeds)
        with self.assertRaisesRegex(ValueError,"No matching"):
            fr.build_report(self.csv,self.page,self.speeds,10)
        self.assertFalse(self.page.exists())

    def test_multiple_sightings_missing_depth_and_rejected_rows(self):
        for r in self.rows[3:]:
            r["segment"]=2
        self.rows[2]["state"]="ambiguous"
        self.rows[3].update(range_m="",near_m="",relative_range_rate_mps=-2.)
        self.write()
        data=fr.read_tracks(self.csv)
        self.assertEqual((data["rows"],data["ranged"],data["skipped"]),(4,3,1))
        self.assertEqual([t["segment"] for t in data["tracks"]],[1,2])
        self.assertIsNone(data["tracks"][1]["samples"][0]["rate"])

    def test_bad_rows_do_not_get_joined(self):
        for bad in [dict(state="lost"),dict(near_m=60),dict(track_id=8),
                    dict(elapsed_s=0),dict(range_m="nan"),dict(frame=1),dict(detector_class_id=7),
                    dict(detector_sha256="b"*64),dict(desired_m=25)]:
            self.rows[2]=dict(self.row(2),**bad)
            self.write()
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                fr.read_tracks(self.csv)

    def test_html_safe_labels_and_no_paths(self):
        label='</script><script>alert("&")</script>'
        for r in self.rows:r["detector_label"]=label
        self.write()
        fr.build_report(self.csv,self.page)
        raw=(self.page/"Flight_review.html").read_text(encoding="utf8")
        self.assertNotIn(label,raw)
        self.assertNotIn(str(self.root),raw)
        payload=json.loads(raw.split('type="application/json">')[1].split('</script>')[0])
        self.assertEqual(payload["label"],label)
        with self.assertRaises(FileExistsError):fr.build_report(self.csv,self.page)

    def test_no_valid_track(self):
        for r in self.rows:r["state"]="lost"
        self.write()
        with self.assertRaisesRegex(ValueError,"No uninterrupted"):
            fr.read_tracks(self.csv)

    def test_cancel_before_output(self):
        event=Event()
        event.set()
        with self.assertRaises(InterruptedError):fr.build_report(self.csv,self.page,cancel=event)
        self.assertFalse(self.page.exists())

    def test_clip_launcher_selects_segment(self):
        video=self.root/"clip.mp4"
        video.touch()
        fields=dict(original=str(video),birds=str(self.csv),segment="2")
        args=start.prepare("clip",fields,False,str(self.root))
        self.assertEqual(args["segment"],2)
        self.assertEqual(args["source"],video)
        fields["segment"]="0"
        with self.assertRaises(ValueError):
            start.prepare("clip",fields,False,str(self.root))


if __name__=="__main__":
    unittest.main()
