"""Invented local field geometry and survey observations. No device I/O."""
import csv
from dataclasses import asdict
from hashlib import sha256
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

if __package__:
    from . import corridor_review as c, test_field_plan as sample
    from .test_local_guidance import limits
    from .test_runway_plan import coordinate
else:
    import corridor_review as c, test_field_plan as sample
    from test_local_guidance import limits
    from test_runway_plan import coordinate


def reading(north=0,east=0,z=50,kind="terrain",radius=0,xy=0,vertical=0):
    return [kind,*coordinate(north,east,z),radius,xy,vertical]


class CorridorReview(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.station = self.root/"station.json"
        self.plan = self.root/"field.plan"
        self.survey = self.root/"survey.csv"
        self.dest = self.root/"review.html"
        self.mission = sample.document()
        self.save()
        self.write(reading())

    def save(self):
        self.plan.write_text(json.dumps(self.mission))
        self.info = dict(format="RaptorBench/station-v2",field=asdict(sample.site()),limits=asdict(limits()),
                         files=dict(fence=sha256(self.plan.read_bytes()).hexdigest()),
                         settings=dict(bridge="/nonexistent/no-bridge",camera="/nonexistent/no-camera"))
        self.station.write_text(json.dumps(self.info))

    def write(self,*rows):
        with self.survey.open("w",newline="",encoding="utf-8-sig") as file:
            csv.writer(file).writerows([c.HEADER,*rows])

    def report(self):
        return c.review(self.station,self.plan,self.survey)

    def evaluate(self,*rows):
        self.write(*rows)
        return {p["name"]:p for p in self.report()["phases"]}

    def test_optional_glide_choice_preserves_corridor(self):
        self.info['field'].pop('terrain_glide')
        self.station.write_text(json.dumps(self.info))
        before=self.report()['phases']
        self.info['field']['terrain_glide']=True
        self.station.write_text(json.dumps(self.info))
        self.assertEqual(before,self.report()['phases'])
        self.info['field']['terrain_glide']=1
        self.station.write_text(json.dumps(self.info))
        with self.assertRaises(ValueError):
            self.report()

    def test_points_are_not_coverage_and_no_hardware_files_opened(self):
        with patch.object(c.station_preset,"load",side_effect=AssertionError):
            data = self.report()
        self.assertEqual(len(data["phases"]),7)
        for p in data["phases"]:
            self.assertGreater(p["area_m2"],0.)
            self.assertEqual(p["unknown_m2"],p["area_m2"])
            self.assertIsNotNone(p["example_unknown_xy"])

    def test_cover_only_declared_survey_discs_and_shrink_with_error(self):
        def unknown(kind,err):
            r = self.evaluate(reading(10,0,50,kind,30,err))
            return r["Release"]["unknown_m2"]
        baseline = unknown("terrain",0)
        self.assertEqual(baseline,unknown("obstacle",0))
        self.assertEqual(0,unknown("survey",0))
        self.assertGreater(unknown("survey",10),0)
        self.assertLess(unknown("survey",10),baseline)
        self.assertEqual(unknown("survey",30),baseline)

    def test_overlap_area_counted_once_and_flags_persist(self):
        cell = reading(0,0,50,"survey",8,1)
        single = self.evaluate(cell)["Release"]
        repeat = self.evaluate(cell,cell,reading(5,0,55,"obstacle"))["Release"]
        self.assertAlmostEqual(single["unknown_m2"],repeat["unknown_m2"])
        self.assertEqual(repeat["flags"][0]["row"],4)

    def test_horizontal_and_vertical_error_expand_impact(self):
        self.assertFalse(self.evaluate(reading(200,20,110,"obstacle"))["Climb"]["flags"])
        self.assertTrue(self.evaluate(reading(200,20,110,"obstacle",2,6))["Climb"]["flags"])
        self.assertFalse(self.evaluate(reading(200,0,60,"terrain"))["Climb"]["flags"])
        self.assertTrue(self.evaluate(reading(200,0,60,"terrain",0,0,12))["Climb"]["flags"])

    def test_different_ground_elevations_and_axes(self):
        rows = self.evaluate(reading(10,0,50),reading(-250,200,55),reading(-250,229,55,"obstacle"),
                             reading(-250,-120,92,"obstacle"),reading(-250,198,52))
        self.assertEqual(rows["Release"]["flags"],[])
        patch_flags = rows["Touchdown and slide"]["flags"]
        self.assertEqual([x["row"] for x in patch_flags],[4,6])
        self.assertEqual(patch_flags[0]["reference"],55)
        self.assertIn("depression",patch_flags[1]["reason"])
        self.assertIn(5,[x["row"] for x in rows["Final approach"]["flags"]])

    def test_orbits_are_full_discs_and_include_lowest_height(self):
        rows = self.evaluate(reading(660,0,98),reading(-305,-280,73),reading(535,0,111))
        self.assertEqual(rows["Hold orbit"]["flags"][0]["reference"],98)
        self.assertEqual(rows["Approach orbit"]["flags"][0]["reference"],73)
        self.assertIn(4,[x["row"] for x in rows["Hold entry"]["flags"]])

    def test_reversed_orbit_preserves_final_tangent(self):
        item = self.mission["mission"]["items"][3]["params"]
        item[1] = -55.
        item[4:] = coordinate(-195,-280,25.)
        self.save()
        rows = self.evaluate(reading(-195,-280,100),reading(-250,-100,100))
        self.assertEqual(rows["Approach orbit"]["flags"][0]["row"],2)
        self.assertIn(3,[x["row"] for x in rows["Final approach"]["flags"]])

    def test_unknowns_and_conflicts_both_visible_in_html(self):
        self.write(reading(10,0,52,"obstacle"))
        before = self.survey.read_bytes()
        self.assertEqual(c.export(self.station,self.plan,self.survey,self.dest),self.dest)
        page = self.dest.read_text(encoding="utf-8")
        for text in ("Unknown","Object overlaps","No flight clearance",sha256(before).hexdigest()):
            self.assertIn(text,page)
        self.assertEqual(page.count("<svg "),7)
        self.assertIn("<circle ",page)
        self.assertNotIn("/nonexistent",page)
        with self.assertRaises(FileExistsError):
            c.export(self.station,self.plan,self.survey,self.dest)
        self.assertEqual(before,self.survey.read_bytes())

    def test_mismatch_and_invalid_station(self):
        self.plan.write_text(self.plan.read_text()+" ")
        with self.assertRaisesRegex(ValueError,"fingerprint"):
            self.report()
        self.save()
        for change in (dict(format="RaptorBench/station-v1"),dict(field={}),dict(limits=None)):
            self.station.write_text(json.dumps(self.info|change))
            with self.assertRaises(ValueError):
                self.report()

    def test_malformed_measurements_rejected(self):
        for row in (reading(kind="guess"),reading(radius=-1),reading(xy=-1),reading(vertical=-1),
                    reading(z="NaN"),reading(east=11000),reading(north=9000000),reading()[:-1]):
            with self.subTest(row=row),self.assertRaises(ValueError):
                self.evaluate(row)
        self.write()
        with self.assertRaises(ValueError):
            self.report()
        with self.assertRaises(ValueError):
            c.measurements(b"wrong,header")

    def test_no_arguments_chooses_desktop(self):
        with patch.object(c,"desktop") as desktop:
            c.main([])
            desktop.assert_called_once_with()


if __name__=="__main__":
    unittest.main()
