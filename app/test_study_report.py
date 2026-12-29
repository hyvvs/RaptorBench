"""Small original detection logs validate the offline summary and its exports."""
from contextlib import redirect_stdout
import csv
from io import StringIO
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

if __package__:
    from . import study_report as study, behaviour as b
else:
    import study_report as study, behaviour as b


class ReportTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)

    def inputs(self, review=False, n=5, label="eagle"):
        log = self.root / ("birds.csv" if review else "observations.csv")
        with log.open("x", encoding="utf-8", newline="") as stream:
            out = csv.writer(stream)
            out.writerow(["frame","elapsed_s","segment","state","track_id","detector_sha256",
                          "detector_label","detector_class_id","range_m","relative_range_rate_mps"]
                         + ([] if review else ["near_m"]))
            for frame in range(n):
                for seg in ([1,2] if review else [1]):
                    out.writerow([frame,.25*frame,seg,"tracking",seg+8,"a"*64,label,0,"",""]
                                 + ([] if review else [""]))
        return log

    def read(self, page):
        with (page.parent / "study_summary.csv").open(encoding="utf-8-sig", newline="") as stream:
            return list(csv.DictReader(stream))

    def test_overlap_nested_case_concurrency_and_point(self):
        book = b.Journal(self.inputs())
        for entry in [b.Entry(1,1,3,"Hawk","Gliding"), b.Entry(1,0,2,"HAWK","gliding"),
                      b.Entry(1,1,2,"Hawk","GLIDING"), b.Entry(1,2,4,"Hawk","Diving"),
                      b.Entry(1,4,4,"Hawk","Unclear")]:
            book.save(entry)
        page = study.export(book.output)
        rows = self.read(page)
        self.assertEqual({r["behaviour"]:float(r["reviewed_s"]) for r in rows if r["level"]=="behaviour"},
                         {"Gliding":.75,"Diving":.5,"Unclear":0.})
        for row in rows:
            if row["level"] in ("species", "segment", "overall", "footage"):
                self.assertEqual(row["reviewed_s"],"1.0")
                self.assertEqual(row["annotations"],"5")
            self.assertEqual(row["detection_log_sha256"],book.digest)
        html = page.read_text(encoding="utf-8")
        self.assertIn("Concurrent behaviours", html)
        self.assertIn("75.0%", html)

    def test_simultaneous_reuse_of_tracker_id_is_flagged(self):
        path = self.inputs(review=True)
        path.write_bytes(path.read_bytes().replace(b"tracking,10,",b"tracking,9,"))
        book = b.Journal(path)
        book.save(b.Entry(1,0,2,"Hawk","Gliding"))
        page = study.export(book.output)
        self.assertIn("Overlapping segments use the same track ID",page.read_text(encoding="utf-8"))

    def test_two_simultaneous_tracks_and_conflicting_species(self):
        book = b.Journal(self.inputs(review=True))
        book.save(b.Entry(1,0,4,"Eagle","Gliding"))
        book.save(b.Entry(2,0,4,"Hawk","Gliding"))
        book.save(b.Entry(2,2,4,"Eagle","Gliding"))
        page = study.export(book.output)
        rows = self.read(page)
        counts = {r["level"]:float(r["reviewed_s"]) for r in rows}
        self.assertEqual(counts["overall"],2.)
        self.assertEqual(counts["footage"],1.)
        self.assertEqual(counts["behaviour"],2.)
        self.assertEqual([(r["id_status"],r["species"],r["reviewed_s"]) for r in rows if r["level"]=="species"],
                         [("conflict","","1.0"), ("reported","Eagle","1.0")])
        self.assertIn("Conflicting IDs · Eagle, Hawk",page.read_text(encoding="utf-8"))

    def test_incomplete_and_unconfirmed_ids(self):
        book = b.Journal(self.inputs(review=True))
        book.save(b.Entry(1,0,2,"","Diving"))
        book.save(b.Entry(1,2,3,"Hawk","Gliding"))
        book.save(b.Entry(2,1,3,"","Diving"))
        rows = self.read(study.export(book.output))
        self.assertEqual({r["id_status"] for r in rows if r["level"]=="species"},{"incomplete","unidentified"})
        self.assertTrue(all(not r["species"] for r in rows))

    def test_empty_annotation_file_with_and_without_tracks(self):
        for review,n in ((False,5),(True,0)):
            log = self.inputs(review=review,n=n)
            journal = log.with_suffix(".behaviour.csv")
            with journal.open("x", encoding="utf-8",newline="") as stream:
                csv.writer(stream).writerow(b.COLUMNS)
            page = study.export(journal)
            self.assertIn("No saved annotations",page.read_text(encoding="utf-8"))
            rows = self.read(page)
            self.assertEqual([r["sightings"] for r in rows if r["level"]=="overall"],["0"])
            self.assertEqual([r["id_status"] for r in rows if r["level"]=="segment"],
                             ["unreviewed"] if n else [])

    def test_no_html_or_formula_execution(self):
        book = b.Journal(self.inputs(label="<script>x</script>"))
        book.save(b.Entry(1,0,4," @owl<img>","=1+1","Low","Private notes"))
        page = study.export(book.output)
        html = page.read_text(encoding="utf-8")
        self.assertNotIn("<script>",html)
        self.assertNotIn("<img>",html)
        self.assertNotIn("Private notes",html)
        self.assertIn("&lt;img&gt;",html)
        rows = self.read(page)
        self.assertIn("'@owl<img>",[r["species"] for r in rows])
        self.assertIn("'=1+1",[r["behaviour"] for r in rows])

    def test_changed_source_timing_and_missing_journal_are_rejected(self):
        book = b.Journal(self.inputs())
        with self.assertRaises(ValueError):
            study.export(book.output)
        book.save(b.Entry(1,0,2,"Hawk","Gliding"))
        original = book.path.read_bytes()
        book.path.write_bytes(original.replace(b"eagle",b"hawk"))
        with self.assertRaises(ValueError):
            study.export(book.output)
        book.path.write_bytes(original)
        book.output.write_bytes(book.output.read_bytes().replace(b"0.5", b"0.9"))
        with self.assertRaises(ValueError):
            study.export(book.output)
        self.assertFalse(list(self.root.glob("study_*")))

    def test_explicit_folder_and_cli_preserve_prior_results(self):
        book = b.Journal(self.inputs())
        book.save(b.Entry(1,0,2,"Hawk","Gliding"))
        output = self.root / "study_results"
        with redirect_stdout(StringIO()):
            self.assertEqual(study.main([str(book.output),"--output",str(output)]),0)
        page = output / "Study_report.html"
        self.assertTrue(page.is_file())
        earlier = page.read_bytes()
        with self.assertRaises(FileExistsError):
            study.export(book.output, output)
        self.assertEqual(earlier,page.read_bytes())
        self.assertNotEqual(study.export(book.output),study.export(book.output))


if __name__=="__main__":
    unittest.main()
