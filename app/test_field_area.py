"""Offline geometry fixtures only. Coordinates have no operational meaning."""
from dataclasses import FrozenInstanceError
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

if __package__:
    from .field_area import Area, Shape, load_area, parse_area
else:
    from field_area import Area, Shape, load_area, parse_area


def plan():
    return {
        "fileType": "Plan", "version": 1, "groundStation": "QGroundControl",
        "mission": {"items": [], "version": 2}, "rallyPoints": {"points": [], "version": 2},
        "geoFence": {"version": 2, "polygons": [
            {"version": 1, "inclusion": True,
             "polygon": [[0.,0.],[.004,0.],[.004,.004],[0.,.004]]}],
            "circles": [{"version": 1, "inclusion": False,
                         "circle": {"center": [.002,.002], "radius": 30.}}]}
    }


def polygon(points, inside=True):
    return Shape(inside, points)


def circle(radius, centre=(0., 0.), inside=True):
    return Shape(inside, (centre,), radius)


BOX = [(0.,0.),(.004,0.),(.004,.004),(0.,.004)]
C = (.002,.002)


class AreaTest(unittest.TestCase):
    def test_import_mixed_and_local_file(self):
        src = json.dumps(plan()).encode()
        accepted = parse_area(src)
        self.assertEqual(len(accepted.shapes),2)
        self.assertAlmostEqual(accepted.clearance(C),-30.,places=6)
        self.assertLess(accepted.clearance((.008,0.)),0)
        self.assertEqual(accepted.clearance(BOX[2]),0.)
        self.assertGreater(accepted.clearance((.001,.001)),100.)
        self.assertNotIn(".004",accepted.describe())
        with TemporaryDirectory() as work:
            f = Path(work)/"sample.plan"
            f.write_bytes(b"\xef\xbb\xbf"+src)
            self.assertEqual(load_area(f),accepted)
            f.write_bytes(b" "*(1024*1024+1))
            with self.assertRaises(ValueError):
                load_area(f)
            with self.assertRaises(ValueError):
                load_area(work)

    def test_ignores_mission(self):
        data = plan()
        data["mission"] = {"unrecognized":True}
        data["groundStation"] = "Example"
        self.assertEqual(parse_area(json.dumps(data).encode()),parse_area(json.dumps(plan()).encode()))

    def test_signed_distances(self):
        area = Area([circle(500.),circle(20.,inside=False)])
        self.assertEqual(area.clearance((0.,0.)),-20.)
        self.assertAlmostEqual(area.clearance((0.,.001)),91.319,places=3)
        self.assertAlmostEqual(area.clearance((0.,.005)),-56.597,places=3)
        self.assertIn('500 m',area.describe())
        self.assertIsNone(area.check_route([(0.,.001),(0.,.002)],90.))
        with self.assertRaises(ValueError):
            area.check_route([(0.,.001),(0.,.002)],area.clearance((0.,.001)))

    def test_exclusion_tunnel_and_near_miss(self):
        area = Area([circle(500.),circle(20.,inside=False)])
        with self.assertRaises(ValueError):
            area.check_route([(0.,-.001),(0.,.001)],0)
        # 0.0002 degrees latitude is about 22.1 m from a central exclusion.
        chord = [(.0002,-.001),(.0002,.001)]
        self.assertIsNone(area.check_route(chord,2))
        with self.assertRaises(ValueError):
            area.check_route(chord,3)

    def test_concavity_blocks_chord(self):
        pts = [(0.,0.),(.004,0.),(.004,.001),(.001,.001),
               (.001,.003),(.004,.003),(.004,.004),(0.,.004)]
        for ring in [pts, list(reversed(pts))]:
            area = Area([polygon(ring)])
            route = [(.003,.0005),(.003,.0035)]
            for p in route:
                self.assertGreater(area.clearance(p),25.)
            self.assertLess(area.clearance((.002,.002)),0.)
            with self.assertRaises(ValueError):
                area.check_route(route,0)
            self.assertIsNone(area.check_route([(.0005,.0005),(.0005,.0035)],30))

    def test_polygon_and_circle_holes(self):
        square = polygon([(.001,.001),(.001,.002),(.002,.002),(.002,.001)],False)
        area = Area([polygon(BOX),square,circle(20.,(.003,.003),False)])
        self.assertEqual(area.clearance(C),0)
        self.assertLess(area.clearance((.0015,.0015)),0)
        for chord in [[(.0003,.0015),(.003,.0015)],[(.0003,.002),(.003,.002)],
                      [(.003,.0005),(.003,.0035)]]:
            with self.assertRaises(ValueError):
                area.check_route(chord,0)
        self.assertIsNone(area.check_route([(.0005,.0005)]*2,30))

    def test_frozen(self):
        coords = [[0,0],[.001,.001],[0,.001]]
        shapes = [polygon(coords)]
        a = Area(shapes)
        shapes.clear()
        coords[0][0] = 45
        self.assertEqual(a.shapes[0].points[0],(0.,0.))
        with self.assertRaises(FrozenInstanceError):
            a.shapes = ()
        with self.assertRaises(TypeError):
            a.shapes[0].points[0][0] = 0

    def test_dateline(self):
        pts = [(-.002,179.999),(.002,179.999),(.002,-179.999),(-.002,-179.999)]
        a = Area([polygon(pts)])
        self.assertGreater(a.clearance((0.,180.)),100.)
        self.assertAlmostEqual(a.clearance((0.,180.)),a.clearance((0.,-180.)),places=6)
        a.check_route([(0.,179.9997),(0.,-179.9997)],20)
        with self.assertRaises(ValueError):
            a.clearance((0.,0.))

    def test_reject_ambiguous_shapes(self):
        bad = [
            [], [circle(500),polygon(BOX)], [circle(30,inside=False)],
            [circle(500),circle(501,inside=False)],
            [polygon(BOX),circle(50,BOX[0],False)],
            [circle(50),polygon(BOX,False)],
            [circle(500),circle(20,inside=False),circle(10,inside=False)],
            [circle(500),circle(60,inside=False),circle(60,(0.,.001),False)],
            [circle(500,C),polygon(BOX,False),circle(20,C,False)],
            [circle(500,C),polygon(BOX,False),polygon(BOX,False)],
            [circle(500,C),polygon(BOX,False),polygon([(.002,.002),(.002,.003),(.003,.002)],False)],
            [polygon([BOX[0],BOX[2],BOX[1],BOX[3]])],
            [polygon(BOX+[BOX[0]])],
            [polygon([BOX[0],BOX[1],(.001,0.),BOX[2],BOX[3]])],
            [polygon([(0.,0.),(.001,0.),(.002,0.)])],
            [polygon([(0.,0.),(0.,5.),(1.,1.)])],
            [circle(10000),circle(6000,(0.,.05),False)],
            [circle(250)] + [circle(1,inside=False)]*256,
        ]
        for i, shapes in enumerate(bad):
            with self.subTest(case=i), self.assertRaises(ValueError):
                Area(shapes)

    def test_invalid_inputs(self):
        for value in (0,-1,None,"5",float("nan"),float("inf"),True,10**600):
            with self.subTest(value=value), self.assertRaises(ValueError):
                circle(value)
        for point in [(0,181),(81,0),(False,.1),[1,2,3],(0,float("inf")),None]:
            with self.subTest(point=point), self.assertRaises(ValueError):
                circle(50.,point)
        for margin in (-1,True,float("nan"),"1"):
            with self.assertRaises(ValueError):
                Area([circle(500)]).check_route([(0.,0.),(.001,.001)],margin)
        with self.assertRaises(ValueError):
            Area([circle(100)]).check_route([C],1)
        with self.assertRaises(ValueError):
            Shape(1,((1,2),),5.)

    def test_unsupported_json(self):
        for data in (b"{}",b"[]", b'{"a":1,"a":2}',b'{"k":NaN}',b"\xff",b"[",b" "*(2**20+1)):
            with self.assertRaises(ValueError):
                parse_area(data)
        for selector, value in [
            (["version"],True),(["fileType"],"Wrong"),(["geoFence","version"],1),
            (["geoFence","breachReturn"],[1,2,3]),(["geoFence","circles"],None),
            (["geoFence","circles",0,"homeCentered"],True),
            (["geoFence","circles",0,"version"],2),
            (["geoFence","circles",0,"circle","radius"],None),
            (["geoFence","circles",0,"inclusion"],1),
            (["geoFence","polygons",0,"polygon"],[[0,0],[1,1]]),
            (["geoFence","polygons",0,"version"],1.5),
        ]:
            root = x = plan()
            for k in selector[:-1]:
                x = x[k]
            x[selector[-1]]=value
            with self.subTest(selector=selector), self.assertRaises(ValueError):
                parse_area(json.dumps(root).encode())


if __name__ == "__main__":
    unittest.main()
