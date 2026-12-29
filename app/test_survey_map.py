import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

if __package__:
    from .survey_map import check_map
else:
    from survey_map import check_map


class MapTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / "survey.json"
        self.route = [(0, 0), (0, .002), (.002, .002)]
        self.circle = dict(lat=.001, lon=0, radius_m=10)
        self.data = dict(margin_m=5, exclusions=[self.circle])
        self.write(self.data)

    def write(self, data):
        self.path.write_text(json.dumps(data), encoding="utf-8")

    def test_limitations_and_empty_map(self):
        report = check_map(self.route, self.path)
        for word in ("1 mapped circle", "5.0 m", "horizontal", "live"):
            self.assertIn(word, report)
        self.write(dict(margin_m=8, exclusions=[]))
        self.assertIn("Empty map", check_map(self.route, str(self.path)))

    def test_crossing_second_leg_and_circle(self):
        self.data["exclusions"].append(dict(lat=.001, lon=.002, radius_m=2))
        self.write(self.data)
        with self.assertRaisesRegex(ValueError, "Leg 2 conflicts with exclusion 2"):
            check_map(self.route, self.path)

    def test_inflated_radius(self):
        # A centre approximately 11 m north of leg 1 falls in the 5 m buffer.
        self.circle.update(lat=.0001, lon=.001)
        self.write(self.data)
        with self.assertRaisesRegex(ValueError, "Leg 1"):
            check_map(self.route, self.path)
        self.write(dict(margin_m=.5, exclusions=[self.circle]))
        check_map(self.route, self.path)

    def test_endpoints_and_repeated_points(self):
        for route in ([self.route[0]] * 2, self.route, self.route[::-1]):
            self.circle.update(lat=0, lon=-.0002)
            self.write(self.data)
            check_map(route, self.path)
            self.circle.update(lon=-.0001)
            self.write(self.data)
            with self.assertRaisesRegex(ValueError, "conflicts"):
                check_map(route, self.path)

    def test_no_implicit_return(self):
        self.circle.update(lon=.001)
        self.write(self.data)
        check_map(self.route, self.path)
        with self.assertRaisesRegex(ValueError, "Leg 3"):
            check_map(self.route + self.route[:1], self.path)

    def test_antimeridian_crossing(self):
        self.circle.update(lat=0, lon=180)
        self.write(self.data)
        with self.assertRaisesRegex(ValueError, "conflicts"):
            check_map([(0, 179.999), (0, -179.999)], self.path)

    def test_bad_positions_and_extent_even_if_empty(self):
        self.write(dict(margin_m=6, exclusions=[]))
        for bad in (None, (), (0, 1, 2), (True, 1), (80.01, 0), (0, -181),
                    (0, 180), (0, .1), (float("nan"), 1), (1, float("inf"))):
            with self.subTest(point=bad), self.assertRaises(ValueError):
                check_map([(0, 0), bad], self.path)
        for route in (None, [], self.route[:1], self.route * 334):
            with self.assertRaises(ValueError):
                check_map(route, self.path)

    def test_bad_exclusions_and_unknown_fields(self):
        for bad in (None, [], {"lat": 0, "lon": 0}, dict(self.circle, alt=5),
                    dict(self.circle, lat=82), dict(self.circle, lon=180),
                    dict(self.circle, radius_m=0), dict(self.circle, lat="0")):
            self.write(dict(margin_m=6, exclusions=[bad]))
            with self.subTest(circle=bad), self.assertRaises(ValueError):
                check_map(self.route, self.path)
        for bad in ({}, [], dict(self.data, extra=5), dict(self.data, exclusions=None),
                    dict(self.data, exclusions=[self.circle] * 1001)):
            self.write(bad)
            with self.assertRaises(ValueError):
                check_map(self.route, self.path)

    def test_both_distances_strict(self):
        for bad in (None, 0, -3, False, "3", float("nan"), float("inf"), 10**400):
            for data in (dict(self.data, margin_m=bad),
                         dict(self.data, exclusions=[dict(self.circle, radius_m=bad)])):
                self.write(data)
                with self.assertRaises(ValueError):
                    check_map(self.route, self.path)

    def test_bad_files(self):
        for path in (None, self.path.parent, self.path.with_suffix(".missing")):
            with self.assertRaises(ValueError):
                check_map(self.route, path)
        for raw in (b"\xff", b"[] {}", b" " * 1_048_577,
                    b'{"exclusions":[{}],"margin_m":2,"exclusions":[]}'):
            self.path.write_bytes(raw)
            with self.assertRaises(ValueError):
                check_map(self.route, self.path)


if __name__ == "__main__":
    unittest.main()
