"""Synthetic log data only. No flight controller, video or ULog required."""
import csv
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

if __package__:
    from . import flight_log as fl
    from .postflight import SpeedTimeline
else:
    import flight_log as fl
    from postflight import SpeedTimeline


def ground(times, instance=0):
    n = len(times)
    return SimpleNamespace(name=fl.POSITION, multi_id=instance,
                           data=dict(timestamp=[t+10_000 for t in times],
                                     timestamp_sample=times, vx=list(range(n)),
                                     vy=[0]*n, v_xy_valid=[1]*n, vz=[2]*n, v_z_valid=[1]*n))


def air(times, measured=False):
    n = len(times)
    data = dict(timestamp=times, airspeed_source=[1]*n,
                calibrated_airspeed_m_s=list(range(11, 11+n)),
                true_airspeed_m_s=[25]*n, indicated_airspeed_m_s=[22]*n)
    if measured:
        data["timestamp_sample"] = [t-20_000 for t in times]
    return SimpleNamespace(name=fl.AIR, multi_id=2, data=data)


BLANK = dict(ground_mps=None, air_mps=None, air_publication_only=False,
             ground_skew_ms=None, air_skew_ms=None)


class PostflightTests(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / "speeds.csv"

    def export(self, *datasets, **options):
        fl.export(SimpleNamespace(data_list=datasets), self.path, **options)

    def test_explicit_offset_separate_streams_and_signed_skew(self):
        self.export(ground([11_000_000, 11_100_000]), air([11_030_000, 11_130_000]))
        original = self.path.read_bytes()
        timeline = SpeedTimeline(self.path)
        self.assertEqual(timeline.at(1.07, 10), dict(ground_mps=1, air_mps=11,
                         air_publication_only=True, ground_skew_ms=30, air_skew_ms=-40))
        self.assertEqual(timeline.at(1.07, 0), BLANK)
        self.assertEqual(timeline.at(1.07, 10), timeline.at(0.07, 11))
        self.assertEqual(self.path.read_bytes(), original)

    def test_elapsed_and_offset_are_required(self):
        self.export(ground([100_000]))
        timeline = SpeedTimeline(self.path)
        for invalid in (None, float("nan"), "", float("inf"), -0.5, True, 1e70):
            with self.assertRaises(ValueError):
                timeline.at(0, invalid)
            with self.assertRaises(ValueError):
                timeline.at(invalid, 0)

    def test_air_only_uses_measured_time_where_available(self):
        self.export(air([3_120_000], measured=True))
        timeline = SpeedTimeline(self.path)
        self.assertEqual(timeline.at(0.1, 3), dict(BLANK, air_mps=11, air_skew_ms=0))
        self.assertEqual(timeline.at(0.12, 3), BLANK)

    def test_tie_uses_earlier_sample_zero_speed_valid_no_extrapolation(self):
        self.export(ground([100_000, 300_000, 600_000]))
        timeline = SpeedTimeline(self.path)
        self.assertEqual(timeline.at(0.2, 0), dict(BLANK, ground_mps=0, ground_skew_ms=-100))
        self.assertEqual(timeline.at(0.3, 0), dict(BLANK, ground_mps=1, ground_skew_ms=0))
        for elapsed in (0.099999, 0.600001, 0.400001, 0.499999):
            self.assertEqual(timeline.at(elapsed, 0), BLANK)

    def test_gap_flag_overrides_proximity(self):
        self.export(ground([1_000_000, 1_100_000]), gap_ms=50)
        timeline = SpeedTimeline(self.path)
        self.assertEqual(timeline.at(0.099, 1), BLANK)
        self.assertEqual(timeline.at(0.1, 1)["ground_mps"], 1)

    def test_unflagged_long_gap(self):
        self.export(air([1_000_000, 2_500_000]), gap_ms=5000)
        timeline = SpeedTimeline(self.path)
        self.assertEqual(timeline.at(0.001, 1), BLANK)
        self.assertEqual(timeline.at(1.499, 1), BLANK)

    def test_missing_speed_does_not_borrow_adjacent_value(self):
        times = [1_000_000, 1_050_000, 1_100_000]
        pos = ground(times)
        pos.data["v_xy_valid"][1] = 0
        sensor = air(times)
        sensor.data["calibrated_airspeed_m_s"][1] = float("nan")
        self.export(sensor, pos)
        timeline = SpeedTimeline(self.path)
        self.assertEqual(timeline.at(0.05, 1), BLANK)
        self.assertEqual(timeline.at(0.06, 1), BLANK)

    def test_multiple_instances_refused(self):
        self.export(ground([100_000]), ground([150_000], instance=1))
        with self.assertRaisesRegex(ValueError, "Multiple instances"):
            SpeedTimeline(self.path)

    def test_malformed_rows_and_timestamps_rejected(self):
        self.export(ground([100_000, 200_000]), air([100_000]))
        with self.path.open(encoding="utf-8", newline="") as src:
            data = list(csv.DictReader(src))
        for i, change in (
            (0, {"timestamp_us":"NaN"}), (0, {"ground_speed_m_s":"-1"}),
            (0, {"ground_speed_m_s":"inf"}), (0, {"sample_us":"120000"}),
            (1, {"sample_us":"100000", "age_ms":"110"}), (1, {"gap_before":"true"}),
            (1, {"timestamp_us":"110000"}), (1, {"sample_us":"90000", "age_ms":"120"}),
            (2, {"airspeed_sensor":"4"}), (2, {"topic":"another"}),
            (2, {"timing":"age_checked"}), (2, {"timing":"other"})
        ):
            with self.subTest(change=change):
                rows = data.copy()
                rows[i] = dict(rows[i], **change)
                with self.path.open("w", encoding="utf-8", newline="") as dest:
                    writer = csv.DictWriter(dest, fieldnames=fl.FIELDS)
                    writer.writeheader()
                    writer.writerows(rows)
                with self.assertRaises(ValueError):
                    SpeedTimeline(self.path)

    def test_header_or_truncated_data_rejected(self):
        header = ",".join(fl.FIELDS)
        for text in ("", "frame,elapsed_s", header, header + "\nvehicle_local_position,0,1"):
            self.path.write_text(text, encoding="utf-8")
            with self.assertRaises(ValueError):
                SpeedTimeline(self.path)

    def test_no_usable_metric(self):
        sensor = air([100_000])
        sensor.data.pop("calibrated_airspeed_m_s")
        self.export(sensor)
        with self.assertRaisesRegex(ValueError, "No horizontal"):
            SpeedTimeline(self.path)


if __name__ == "__main__":
    unittest.main()
