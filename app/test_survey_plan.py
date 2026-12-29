"""Offline survey shape, approach screening and review signatures."""
from math import nan
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

try:
    from pymavlink.dialects.v20 import common as c
except ImportError:
    c = None

if c:
    if __package__:
        from . import survey_link as sl
    else:
        import survey_link as sl


@unittest.skipIf(c is None, "Install requirements-px4.txt for plan tests")
class SurveyPlanTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / "map.json"
        self.path.write_text('{"margin_m":5,"exclusions":[]}', encoding="utf-8")
        self.origin = (1., 2.)
        self.speeds = (10., 15., 20.)

    def items(self, rtl=True, pattern=True):
        items = []

        def append(command, lat=0, lon=0, alt=0, p1=0, p2=0, p3=0, p4=nan):
            frame = c.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT if lat else c.MAV_FRAME_MISSION
            items.append(c.MAVLink_mission_item_int_message(
                246, 190, len(items), frame, command, int(not items), 1,
                p1, p2, p3, p4, round(lat * 1e7), round(lon * 1e7), alt))

        append(c.MAV_CMD_NAV_TAKEOFF, 1.001, 2., 80.)
        append(c.MAV_CMD_NAV_WAYPOINT, 1.002, 2., 80.)
        append(c.MAV_CMD_NAV_WAYPOINT, 1.003, 2., 80.)
        if rtl:
            append(c.MAV_CMD_NAV_RETURN_TO_LAUNCH)
        if pattern:
            append(c.MAV_CMD_DO_LAND_START)
            append(c.MAV_CMD_NAV_LOITER_TO_ALT, 1.003, 2.003, 50., 1, -60, nan, 1)
            append(c.MAV_CMD_NAV_LAND, 1., 2.003, 0., 0, 0, nan)
        return items

    def review(self, items):
        return sl.review(items, self.speeds, self.origin, self.path)

    def test_return_only(self):
        plan = self.review(self.items(pattern=False))
        self.assertIn("Return by PX4 settings", plan.summary())
        self.assertNotIn("Landing start", plan.summary())
        self.assertEqual(len(plan.legs), 3)

    def test_with_and_without_return(self):
        for rtl in (True, False):
            plan = self.review(self.items(rtl=rtl))
            self.assertEqual(plan.legs, ((1.001, 2., 80.), (1.002, 2., 80.), (1.003, 2., 80.)))
            self.assertEqual("Return by PX4 settings" in plan.summary(), rtl)
            for entry in ("Landing start", "Loiter", "60 m counterclockwise", "2.003000", "0.0 m",
                          "actual approach unchecked"):
                self.assertIn(entry, plan.summary())

    def test_all_fields_signed(self):
        items = self.items()
        first = self.review(items)
        items[-2].param2 *= -1
        second = self.review(items)
        self.assertIn("60 m clockwise", second.summary())
        self.assertNotEqual(first.signature, second.signature)
        items[-1].x += 10
        self.assertNotEqual(second.signature, self.review(items).signature)
        items[-1].z = 1.
        items[-2].param2 = 0.
        items[-2].param4 = nan
        items[-2].param3 = items[-1].param3 = 0.
        self.assertIn("PX4 default radius", self.review(items).summary())

    def test_screen_approach_chords(self):
        for lat, lon, leg in ((1.003, 2.0015, 4), (1.0015, 2.003, 5)):
            self.path.write_text(
                f'{{"margin_m":5,"exclusions":[{{"lat":{lat},"lon":{lon},"radius_m":5}}]}}')
            self.review(self.items(pattern=False))
            for rtl in (True, False):
                with self.assertRaisesRegex(ValueError, f"Leg {leg} conflicts"):
                    self.review(self.items(rtl=rtl))

    def test_reject_incomplete_and_incorrect_order(self):
        for remove in (0, 1, 2, 4, 5, 6):
            items = self.items()
            items.pop(remove)
            for i, item in enumerate(items):
                item.seq = i
            with self.assertRaises(ValueError):
                self.review(items)
        items = self.items()
        items[3].command, items[4].command = items[4].command, items[3].command
        with self.assertRaises(ValueError):
            self.review(items)

    def test_reject_invalid_items(self):
        for i, field, value in ((-1, "z", -1), (-1, "z", 50), (-2, "z", 0), (1, "z", 0),
                                (-1, "frame", c.MAV_FRAME_LOCAL_NED), (-2, "param1", 2),
                                (-2, "param4", 2), (-2, "param3", 1), (-2, "param2", nan),
                                (-1, "param1", -1), (-1, "param2", 1), (-1, "param4", float("inf")),
                                (-3, "autocontinue", 0), (1, "param1", 2), (2, "seq", 12)):
            with self.subTest(i=i, field=field, value=value), self.assertRaises(ValueError):
                items = self.items()
                setattr(items[i], field, value)
                self.review(items)

    def test_oversize_map_rejected_before_open(self):
        self.path.write_bytes(b" " * 1_048_577)
        with patch.object(Path, "open", side_effect=AssertionError("unexpected file read")):
            with self.assertRaisesRegex(ValueError, "1 MiB"):
                self.review(self.items())

    def test_map_change_detected(self):
        def change(points, path):
            path.write_text('{"margin_m":9,"exclusions":[]}')
            return "Updated"
        with patch.object(sl, "check_map", side_effect=change):
            with self.assertRaisesRegex(ValueError, "changed"):
                self.review(self.items())


if __name__ == "__main__":
    unittest.main()
