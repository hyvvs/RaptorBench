"""Offline ULog export tests using fake datasets. No vehicle or pyulog required."""

from contextlib import redirect_stdout
import csv
from io import StringIO
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

if __package__:
    from . import flight_log as fl
else:
    import flight_log as fl


def stream(name, **data):
    return SimpleNamespace(name=name, multi_id=0, data=data)


def log(*datasets):
    return SimpleNamespace(data_list=datasets, file_corruption=False)


class FlightLogTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.dest = self.root / "speeds.csv"

    def read_rows(self, *datasets, **kwargs):
        self.counts = fl.export(log(*datasets), self.dest, **kwargs)
        with self.dest.open(encoding="utf-8", newline="") as src:
            return list(csv.DictReader(src))

    def test_validity_independent_axes_and_no_locations(self):
        pos = stream(fl.POSITION, timestamp=[100, 200, 300, 400, 500],
                     timestamp_sample=[90, 190, 290, 390, 490],
                     v_xy_valid=[1, 0, 1, 1, 1], v_z_valid=[True, 1, 0, 1, 1],
                     vx=[-3, 10, 0, float("nan"), 6], vy=[4, 1, 0, 1, 8],
                     vz=[-2, 1, 1, float("nan"), float("inf")],
                     ref_lat=[47.123456]*5, x=[456.78]*5)
        rows = self.read_rows(pos)
        self.assertEqual([r["ground_speed_m_s"] for r in rows], ["5.0", "", "0.0", "10.0"])
        self.assertEqual([r["climb_rate_m_s"] for r in rows], ["2.0", "-1.0", "", ""])
        self.assertTrue(all(not r["true_airspeed_m_s"] for r in rows))
        self.assertEqual(self.counts["ground_speed_m_s"], 3)
        text = self.dest.read_text()
        for value in ("47.123456", "ref_lat", "456.78", "vx,", "vy,"):
            self.assertNotIn(value, text)

    def test_sensor_sources_and_publication_only(self):
        air = stream(fl.AIR, timestamp=list(range(1, 8)), airspeed_source=[-1, 0, 1, 2, 3, 4, 5],
                     indicated_airspeed_m_s=[10]*7, calibrated_airspeed_m_s=[11]*7,
                     true_airspeed_m_s=[12, 12, 12, -1, float("nan"), 12, 12],
                     calibrated_airspeed_synth_m_s=[77]*7)
        rows = self.read_rows(air)
        self.assertEqual([r["airspeed_sensor"] for r in rows], ["1", "2", "3"])
        self.assertEqual([r["true_airspeed_m_s"] for r in rows], ["12.0", "", ""])
        self.assertTrue(all(r["timing"] == "publication_only" and r["age_ms"] == "" for r in rows))
        self.assertTrue(all(r["ground_speed_m_s"] == "" and r["climb_rate_m_s"] == "" for r in rows))
        self.assertEqual(rows[0]["indicated_airspeed_m_s"], "10.0")
        self.assertEqual(rows[0]["calibrated_airspeed_m_s"], "11.0")

    def test_legacy_validated_only(self):
        old = stream(fl.AIR, timestamp=[100, 200, 300, 400], selected_airspeed_index=[1, 0, 2, 1],
                     airspeed_sensor_measurement_valid=[0, 1, 1, 1],
                     calibrated_airspeed_m_s=[5, 6, 7, float("nan")])
        missing_flag = stream(fl.AIR, timestamp=[80], selected_airspeed_index=[1],
                              indicated_airspeed_m_s=[3])
        raw = stream("airspeed", timestamp=[11], indicated_airspeed_m_s=[1])
        rows = self.read_rows(old, missing_flag, raw)
        self.assertEqual(len(rows), 1)
        self.assertEqual(rows[0]["calibrated_airspeed_m_s"], "7.0")
        self.assertEqual(rows[0]["indicated_airspeed_m_s"], "")

    def test_time_checks_and_gap_no_interpolation(self):
        pos = stream(fl.POSITION,
                     timestamp=[0, 100000, 110000, 110000, 150000, 900000, 1500000, 1400000],
                     timestamp_sample=[0, 99000, 99000, 101000, 151000, 130000, 1499000, 1399000],
                     v_z_valid=[1]*8, vz=[-1]*8)
        rows = self.read_rows(pos, max_age_ms=100, gap_ms=500)
        self.assertEqual([r["timestamp_us"] for r in rows], ["100000", "1500000"])
        self.assertEqual([r["age_ms"] for r in rows], ["1.0", "1.0"])
        self.assertEqual([r["gap_before"] for r in rows], ["0", "1"])
        self.assertEqual(rows[1]["interval_ms"], "1400.0")
        self.assertEqual(self.counts["gaps"], 1)

    def test_air_age_when_present_and_independent_streams(self):
        a = stream(fl.AIR, timestamp=[1000000, 1600000], timestamp_sample=[10, 1590000],
                   airspeed_source=[1, 1], true_airspeed_m_s=[8, 9])
        b = stream(fl.AIR, timestamp=[200], airspeed_source=[1], true_airspeed_m_s=[3])
        b.multi_id = 1
        rows = self.read_rows(a, b)
        self.assertEqual([r["instance"] for r in rows], ["0", "1"])
        self.assertEqual([r["true_airspeed_m_s"] for r in rows], ["9.0", "3.0"])
        self.assertEqual([r["interval_ms"] for r in rows], ["", ""])
        self.assertEqual(rows[0]["timing"], "age_checked")

    def test_no_data_errors_and_no_overwrite(self):
        no_age = stream(fl.POSITION, timestamp=[100], v_z_valid=[1], vz=[3])
        valid = stream(fl.AIR, timestamp=[100], airspeed_source=[1], true_airspeed_m_s=[5])
        corrupt = log(valid)
        corrupt.file_corruption = True
        for rejected in (log(), log(no_age), corrupt):
            with self.assertRaises(ValueError):
                fl.export(rejected, self.dest)
        for limit in (0, -1, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                fl.export(log(valid), self.dest, max_age_ms=limit)
        self.assertFalse(self.dest.exists())
        self.dest.write_text("test")
        with self.assertRaises(FileExistsError):
            fl.export(log(valid), self.dest)
        self.assertEqual(self.dest.read_text(), "test")

    def test_cli_uses_read_only_filtered_parser(self):
        source = self.root / "log.ulg"
        source.write_bytes(b"synthetic stand-in")

        def parser(file, message_name_filter_list):
            self.assertEqual(file.mode, "rb")
            self.assertEqual(message_name_filter_list, list(fl.TOPICS))
            return log(stream(fl.AIR, timestamp=[100], airspeed_source=[1], true_airspeed_m_s=[12]))

        output = StringIO()
        with patch.dict("sys.modules", {"pyulog": SimpleNamespace(ULog=parser)}), \
                patch("sys.argv", ["flight_log.py", str(source), str(self.dest)]), redirect_stdout(output):
            fl.main()
        self.assertIn("publication time only", output.getvalue())
        self.assertEqual(source.read_bytes(), b"synthetic stand-in")
        self.assertTrue(self.dest.is_file())


if __name__ == "__main__":
    unittest.main()
