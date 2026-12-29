"""Synthetic ground survey fixtures only."""
from dataclasses import FrozenInstanceError
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

if __package__:
    from . import livox_map as mapping, search_plan
    from .field_area import load_area
    from .test_livox_guard import cloud
    from .test_search_plan import sample, pattern, SETTINGS
    from .transects import _inverse
else:
    import livox_map as mapping, search_plan
    from field_area import load_area
    from test_livox_guard import cloud
    from test_search_plan import sample, pattern, SETTINGS
    from transects import _inverse


class GroundMap(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.source = Path(tmp.name)/"before.plan"
        self.output = Path(tmp.name)/"after.plan"
        self.source.write_text(json.dumps(sample()), encoding="utf-8")
        # 12 m north of this instrument lies a leg of the original search.
        lat,lon = _inverse((41.,2.))(90,338)
        self.args = dict(lat=lat,lon=lon,heading_deg=0,min_z_m=1,padding_m=8)
        self.scan = cloud([(12,0,2)])

    def propose(self, **kw):
        return mapping.propose(self.scan, self.source, **(self.args | kw))

    def test_existing_search_generator_routes_around_measured_hit(self):
        original = search_plan.make(self.source, **SETTINGS)
        proposal = self.propose()
        self.assertEqual(self.output, proposal.save(self.output))
        revised = search_plan.make(self.output, **SETTINGS)
        with self.assertRaisesRegex(ValueError, "exclusion"):
            revised.area.check_route(original.route.points, 0)
        self.assertNotEqual(original.route.points, revised.route.points)
        revised.area.check_route((revised.home,revised.takeoff,*revised.route.points,revised.home),
                                 SETTINGS["margin_m"])
        doc = json.loads(self.output.read_text(encoding="utf-8"))
        circle = doc["geoFence"]["circles"].pop()
        self.assertFalse(circle["inclusion"])
        self.assertEqual(doc, sample())  # No cloud, route or other edits.

    def test_true_heading_and_left_axis(self):
        self.scan = cloud([(12,3,1)])
        area = load_area(self.source)
        scanner = area._project((self.args["lat"], self.args["lon"]), "Scanner")
        for heading,expected in [(0,(-3,12)),(90,(12,3)),(180,(3,-12)),(270,(-12,-3))]:
            proposal = self.propose(heading_deg=heading)
            center = area._project(proposal.center, "Centre")
            delta = tuple(a-b for a,b in zip(center,scanner))
            self.assertLess(math.dist(delta,expected), .01)
            self.assertGreaterEqual(proposal.radius_m, 8 + math.dist(delta,expected))

    def test_no_decimation_tagged_extreme_nulls_gate_and_vertical_hit(self):
        self.scan = cloud([(2,1,1)]*10000 + [(0,0,0),(0,0,1),(55,-8,2),(80,0,-1)],
                          [0]*10002 + [255,0])
        proposal = self.propose(min_z_m=0)
        self.assertEqual(proposal.count, 10002)
        self.assertIn("1 tagged", proposal.message)
        self.assertIn("Review", proposal.message)
        proposal.save(self.output)
        area = load_area(self.output)
        to_ll = _inverse((self.args["lat"], self.args["lon"]))
        for x,y in [(2,1),(0,0),(55,-8)]:
            self.assertLessEqual(area.clearance(to_ll(-y,x)), -8)

    def test_reject_bad_inputs_and_invalid_even_if_below_gate(self):
        for kw in [dict(heading_deg=360),dict(heading_deg=-1),dict(heading_deg=True),
                   dict(min_z_m=3),dict(min_z_m=math.nan),dict(padding_m=0),
                   dict(padding_m=math.inf),dict(lat=0,lon=0),dict(lat=45)]:
            with self.subTest(kw=kw), self.assertRaises(ValueError):
                self.propose(**kw)
        for pts in [[(0,0,0)],[(1,0,2),(0,0,-110)],[(1,0,2),(math.nan,0,-2)]]:
            self.scan = cloud(pts)
            with self.assertRaises(ValueError):
                self.propose(min_z_m=-1)

    def test_home_edge_and_overlap_rejected(self):
        with self.assertRaisesRegex(ValueError,"home"):
            self.propose(lat=41.,lon=2.,padding_m=13)
        with self.assertRaisesRegex(ValueError,"inside"):
            self.propose(padding_m=600)
        self.propose().save(self.output)
        with self.assertRaisesRegex(ValueError,"separate"):
            mapping.propose(self.scan,self.output,**self.args)

    def test_ambiguous_template_or_active_mission(self):
        doc = sample()
        for edits in [dict(items=[pattern()]),dict(items=[{"command":16}]),
                      dict(plannedHomePosition=[0,0,0]),dict(waypoints=[1])]:
            doc["mission"] = sample()["mission"] | edits
            self.source.write_text(json.dumps(doc), encoding="utf-8")
            with self.assertRaises(ValueError):
                self.propose()
        self.source.write_text('{"mission": {},' + json.dumps(sample())[1:], encoding="utf-8")
        with self.assertRaises(ValueError):
            self.propose()

    def test_review_immutable_exclusive_and_bound_to_source(self):
        proposal = self.propose()
        with self.assertRaises(FrozenInstanceError):
            proposal.radius_m = 0
        with self.assertRaises(FileExistsError):
            proposal.save(self.source)
        with self.assertRaises(ValueError):
            proposal.save(self.output.with_suffix(".json"))
        self.source.write_bytes(self.source.read_bytes() + b" ")
        with self.assertRaisesRegex(ValueError, "changed"):
            proposal.save(self.output)
        self.assertFalse(self.output.exists())
