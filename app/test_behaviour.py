"""Saved sightings and journal integrity with an optional real local AVI round trip."""
import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

if __package__:
    from . import behaviour as b
else:
    import behaviour as b


class JournalTests(unittest.TestCase):
    def setUp(self):
        tmp=TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root=Path(tmp.name)
        self.log=self.root/"observations.csv"
        self.header=["frame","elapsed_s","segment","state","track_id","detector_sha256",
                     "detector_label","detector_class_id","range_m","relative_range_rate_mps"]
        self.rows=[[i,t,seg,state,5,"a"*64,"eagle",0,"",""] for i,(t,seg,state) in enumerate(
            [(0.,1,"tracking"),(.3,1,"tracking"),(.51,1,"tracking"),(.65,1,"lost"),(1.,2,"tracking")])]
        self.write(self.log,self.header+["near_m"],[r+[""] for r in self.rows])
        self.entry=b.Entry(1,1,2,"Aquila chrysaetos","Gliding","High","Checked by observer")

    def write(self,path,header,rows):
        with path.open("w",encoding="utf-8",newline="") as stream:
            out=csv.writer(stream)
            out.writerow(header)
            out.writerows(rows)

    def test_roundtrip_multisegment_and_edit(self):
        before=self.log.read_bytes()
        journal=b.Journal(self.log)
        self.assertEqual(list(journal.groups),[1,2])
        journal.save(self.entry)
        journal.save(b.Entry(2,4,4,"","Unclear"))
        with journal.output.open(encoding="utf-8-sig",newline="") as stream:
            first,second=csv.DictReader(stream)
        self.assertEqual(journal.output.name,"observations.behaviour.csv")
        self.assertEqual(first["observed_span_s"],"0.21")
        self.assertEqual(first["detector_label"],"eagle")
        self.assertEqual(second["confirmed_species"],"")
        self.assertEqual(float(second["observed_span_s"]),0)
        restored=b.Journal(self.log)
        self.assertEqual(restored.entries,journal.entries)
        edited=b.Entry(1,0,1,"","Flapping","Low")
        restored.save(edited,0)
        restored.save(None,1)
        self.assertEqual(b.Journal(self.log).entries,[edited])
        self.assertEqual(self.log.read_bytes(),before)

    def test_csv_quotes_formulas_and_unicode(self):
        item=b.Entry(1,0,2," @species","=SUM(1,2)","Unrated","'Éagle\nsecond line")
        journal=b.Journal(self.log)
        journal.save(item)
        self.assertEqual(b.Journal(self.log).entries,[item])
        with journal.output.open(encoding="utf-8-sig",newline="") as stream:
            record=next(csv.DictReader(stream))
        self.assertTrue(record["behaviour"].startswith("'="))
        self.assertTrue(record["confirmed_species"].startswith("' "))

    def test_invalid_span_or_missing_label(self):
        journal=b.Journal(self.log)
        for seg,i,j,label,confidence in [(1,0,4,"Gliding","High"),(1,2,1,"Gliding","High"),
                (3,0,2,"Gliding","High"),(1,0,2,"","High"),(1,0,2,"Soaring","Invented")]:
            with self.assertRaises(ValueError):
                journal.save(b.Entry(seg,i,j,"",label,confidence))
        self.assertFalse(journal.output.exists())

    def test_concurrent_change_and_duplicate_entry(self):
        first,second=b.Journal(self.log),b.Journal(self.log)
        first.save(self.entry)
        with self.assertRaises(ValueError):
            second.save(self.entry)
        with self.assertRaises(ValueError):
            first.save(self.entry)
        self.assertEqual(b.Journal(self.log).entries,[self.entry])

    def test_failed_write_preserves_previous(self):
        journal=b.Journal(self.log)
        journal.save(self.entry)
        with patch.object(b.os,"replace",side_effect=OSError("test")):
            with self.assertRaises(OSError):
                journal.save(None,0)
        self.assertEqual(journal.entries,[self.entry])
        self.assertEqual(b.Journal(self.log).entries,[self.entry])
        self.assertFalse(journal.output.with_suffix(".csv.lock").exists())

    def test_changed_source_and_changed_journal_metadata_rejected(self):
        journal=b.Journal(self.log)
        journal.save(self.entry)
        original=self.log.read_bytes()
        self.log.write_bytes(original.replace(b"eagle",b"hawk"))
        with self.assertRaises(ValueError):
            journal.save(None,0)
        with self.assertRaises(ValueError):
            b.Journal(self.log)
        self.log.write_bytes(original)
        journal.output.write_bytes(journal.output.read_bytes().replace(b"0.51",b"0.71"))
        with self.assertRaises(ValueError):
            b.Journal(self.log)

    def test_simultaneous_review_tracks(self):
        other=list(self.rows[1])
        other[2]=3
        other[4]=6
        path=self.root/"birds.csv"
        self.write(path,self.header,self.rows[:2]+[other]+self.rows[2:])
        journal=b.Journal(path)
        self.assertFalse(journal.camera)
        self.assertEqual(journal.groups[3]["track"],6)
        journal.save(b.Entry(3,1,1,"","Investigating perch"))
        self.assertEqual(journal.output.name,"birds.behaviour.csv")
        (self.root/"summary.json").write_text("{}")
        with self.assertRaises(ValueError):
            b.Journal(path)

    def test_camera_and_fingerprinted_review_preview(self):
        try:
            import cv2, numpy as np
        except ImportError:
            self.skipTest("OpenCV and NumPy required")
        path=self.root/"capture.avi"
        writer=cv2.VideoWriter(str(path),cv2.VideoWriter_fourcc(*"MJPG"),10,(96,64))
        if not writer.isOpened():
            self.skipTest("No MJPEG encoder")
        try:
            for i in range(5):
                writer.write(np.full((64,96,3),i*40,dtype=np.uint8))
        finally:
            writer.release()
        preview=b.Preview(b.Journal(self.log),path)
        try:
            for n in (1,4,0):
                self.assertAlmostEqual(preview.read(1,n).getpixel((5,5))[0],n*40,delta=4)
        finally:
            preview.close()
        sibling=self.root/"other.avi"
        sibling.write_bytes(b"not the source")
        with self.assertRaises(ValueError):
            b.Preview(b.Journal(self.log),sibling)
        review=self.root/"birds.csv"
        self.write(review,self.header+["left","top","right","bottom"],[r+[10,10,40,40] for r in self.rows])
        (self.root/"summary.json").write_text(json.dumps(dict(sightings=5,frames=5,detector_sha256="a"*64,
            detector_class_id=0,source_sha256=b.file_digest(path))))
        saved=b.Journal(review)
        with self.assertRaises(ValueError):
            b.Preview(saved,sibling)
        preview=b.Preview(saved,path)
        try:
            self.assertEqual(preview.read(1,1).getpixel((10,10)),(100,255,206))
        finally:
            preview.close()


if __name__=="__main__":
    unittest.main()
