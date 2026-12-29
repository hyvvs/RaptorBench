"""Offline fixtures for the camera station's optional USB HUD columns."""
import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

if __package__:
    from . import flight_review as fr, flight_log
    from .test_postflight import ground
else:
    import flight_review as fr, flight_log
    from test_postflight import ground


class USBReviewTests(unittest.TestCase):
    def setUp(self):
        work = TemporaryDirectory()
        self.addCleanup(work.cleanup)
        self.root = Path(work.name)
        self.path = self.root / "observations.csv"
        self.speeds = self.root / "speeds.csv"
        self.out = self.root / "review"

    def write(self, *changes, station=True, usb=True):
        base = dict(state="tracking", segment=1, track_id=12, detector_sha256="a"*64,
                    detector_label="golden_eagle", detector_class_id=5, range_m=9,
                    relative_range_rate_mps="")
        if station:
            base.update(near_m=8, distance_check="No minimum set")
        if usb:
            base.update(px4_link="receiving", px4_system_id=4, px4_hud_age_ms=30,
                        px4_hud_ground_mps=12.5, px4_hud_air_mps=14)
        with self.path.open("w", newline="", encoding="utf-8") as file:
            writer = csv.DictWriter(file, fieldnames=["frame", "elapsed_s", *base])
            writer.writeheader()
            for i, patch in enumerate(changes):
                writer.writerow(dict(base, frame=i, elapsed_s=i/4, **patch))

    def test_receipt_limits_and_optional_channels(self):
        self.write(dict(px4_hud_age_ms=0, px4_hud_air_mps="", px4_hud_ground_mps=0),
                   dict(px4_hud_age_ms=1000, px4_hud_ground_mps=""),
                   dict(px4_hud_age_ms=1000.0001), dict(px4_hud_ground_mps="", px4_hud_air_mps=""))
        data = fr.read_tracks(self.path)
        self.assertEqual(data["matched"], 2)
        self.assertEqual(data["speed_source"], "usb_hud_unverified")
        self.assertIsNone(data["boot_at_zero_s"])
        samples = data["tracks"][0]["samples"]
        self.assertEqual([(s["ground_mps"],s["air_mps"]) for s in samples],
                         [(0,None), (None,14), (None,None), (None,None)])
        self.assertEqual([s["px4_hud_age_ms"] for s in samples], [0,1000,None,None])
        self.assertTrue(all(s["ground_skew_ms"] is None and s["air_skew_ms"] is None for s in samples))

    def test_bad_metadata_never_reuses_previous_value(self):
        bad = [dict(px4_link="disconnected"), dict(px4_link=""), dict(px4_link="Receiving")]
        for value in ("", "nan", "inf", "no", -1):
            bad.extend([dict(px4_hud_age_ms=value),dict(px4_system_id=value)])
        bad.extend([dict(px4_system_id=0),dict(px4_system_id=256),dict(px4_system_id=1.5)])
        self.write({}, *bad)
        data = fr.read_tracks(self.path)
        self.assertEqual(data["matched"], 1)
        samples = data["tracks"][0]["samples"]
        self.assertTrue(all(all(s[k] is None for k in (*fr.USB_INFO, *fr.SPEED)) for s in samples[1:]))

    def test_invalid_speed_does_not_invalidate_other_channel(self):
        self.write(dict(px4_hud_air_mps="nan"), dict(px4_hud_ground_mps="-2"),
                   dict(px4_hud_air_mps="Inf", px4_hud_ground_mps="-Inf"))
        rows = fr.read_tracks(self.path)["tracks"][0]["samples"]
        self.assertEqual([(row["air_mps"], row["ground_mps"]) for row in rows],
                         [(None,12.5), (14,None), (None,None)])

    def test_non_station_and_older_files_have_no_usb_speed(self):
        for station, usb in ((True,False), (False,True)):
            self.write({}, station=station, usb=usb)
            data = fr.read_tracks(self.path)
            self.assertEqual(data["speed_source"], "none")
            self.assertEqual(data["matched"], 0)

    def test_different_system_rejected(self):
        self.write(dict(px4_system_id=1), dict(px4_system_id=255))
        with self.assertRaisesRegex(ValueError, "system changed"):
            fr.read_tracks(self.path)

    def test_log_never_falls_back_to_usb(self):
        self.write(dict(px4_system_id=1), dict(px4_system_id=255), dict(px4_system_id=255))
        flight_log.export(SimpleNamespace(data_list=[ground([1000000,1500000])]), self.speeds)
        data = fr.read_tracks(self.path, self.speeds, 1)
        self.assertEqual(data["speed_source"], "ulog")
        samples = data["tracks"][0]["samples"]
        self.assertEqual([s["ground_mps"] for s in samples], [0,None,1])
        self.assertTrue(all(s["air_mps"] is None and s["px4_hud_age_ms"] is None and
                            s["px4_system_id"] is None for s in samples))
        with self.assertRaisesRegex(ValueError, "No matching speed"):
            fr.read_tracks(self.path, self.speeds, 8)

    def test_usb_export_and_untrusted_fields(self):
        self.write(dict(px4_system_id=255), dict(px4_system_id="=bad"))
        stats = fr.build_report(self.path, self.out)
        self.assertEqual(stats["speed_source"], "usb_hud_unverified")
        with (self.out / "aligned.csv").open(newline="", encoding="utf-8") as f:
            a,b = list(csv.DictReader(f))
        self.assertEqual(a["speed_source"], stats["speed_source"])
        self.assertEqual(a["px4_system_id"],"255")
        self.assertEqual(float(a["px4_hud_age_ms"]),30)
        self.assertEqual(a["air_mps"],"14.0")
        self.assertEqual(b["px4_system_id"],"")
        self.assertEqual(b["air_mps"],"")
        page = (self.out / "Flight_review.html").read_text(encoding="utf-8")
        payload = json.loads(page.split('type="application/json">')[1].split('</script>')[0])
        self.assertEqual(payload["speed_source"], stats["speed_source"])
        self.assertEqual(payload["tracks"][0]["samples"][0]["px4_hud_age_ms"],30)
        self.assertNotIn("=bad", page)
        self.assertIn("Sensor delay and airspeed calibration are unknown", page)


if __name__ == "__main__":
    unittest.main()
