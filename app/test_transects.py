import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

if __package__:
    from . import transects as t
    from . import test_field_area as fixture
    from .test_area_preview import RecordingCanvas
else:
    import transects as t
    import test_field_area as fixture
    from test_area_preview import RecordingCanvas

class Samples(unittest.TestCase):
    def setUp(self):
        self.area = fixture.parse_area(json.dumps(fixture.plan()).encode())

    def test_exclusion_splits_both_directions(self):
        for direction in ("E–W","N–S"):
            output = t.plan(self.area,90,8,direction)
            self.assertEqual(len(output.lines),6)
            for pair in output.lines:
                self.area.check_route(pair,8.)
                p,q = (self.area._project(x,"p") for x in pair)
                axis=int(direction=="E–W")
                self.assertAlmostEqual(p[axis],q[axis],6)
            self.assertGreater(output.length_m,1800)
            self.assertLess(output.length_m,2150)

    def test_irregular_polygon_and_hole(self):
        a = fixture.Area((fixture.polygon([(0,0),(.01,0),(.01,.004),(.006,.004),(.006,.008),(0,.008)]),
                          fixture.polygon([(.004,.002),(.005,.004),(.003,.004)],False)))
        output = t.plan(a,25,11)
        for pair in output.lines:
            a.check_route(pair,11)
        self.assertGreater(len(output.lines),40)

    def test_date_line(self):
        area = fixture.Area((fixture.circle(500,(63,179.999)),))
        result = t.plan(area,150,15)
        self.assertGreater(len(result.lines),1)
        with self.assertRaisesRegex(ValueError,"date line"):
            result.geojson()

    def test_failure_messages(self):
        for spacing,margin in ((0,1),(.1,2),(1,0),(55,450),(math.inf,1),(55,math.nan),(5,-1)):
            with self.assertRaises(ValueError):
                t.plan(self.area,spacing,margin)
        with self.assertRaises(ValueError):
            t.plan(self.area,10,5,"bad")

    def test_export_is_independent_and_no_overwrite(self):
        output=t.plan(self.area,80,10)
        with TemporaryDirectory() as work:
            fn=Path(work)/"layout.geojson"
            output.save(fn)
            d=json.loads(fn.read_text())
            self.assertEqual(len(d["features"]),len(output.lines))
            self.assertEqual(d["features"][0]["geometry"]["coordinates"][0],list(reversed(output.lines[0][0])))
            with self.assertRaises(FileExistsError):
                output.save(fn)
            with self.assertRaises(ValueError):
                output.save(fn.with_suffix(".plan"))
        pane=RecordingCanvas()
        t.area_preview.draw(pane,self.area,passes=output.lines)
        self.assertIn("Survey lines",pane.text)
        self.assertNotIn("Aircraft",pane.text)

    def test_inverse(self):
        for origin,point in [((0,0),(.002,.003)),((79,1),(79.02,1.1)),((-50,179.99),(-49.99,-179.99))]:
            a = fixture.Area((fixture.circle(7000,origin),))
            result=t._inverse(origin)(*a._project(point,"point"))
            for left,right in zip(result,point):
                self.assertAlmostEqual(left,right,9)
