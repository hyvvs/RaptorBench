"""Offline unit tests for accuracy.py. All distances are synthetic test values."""
from contextlib import redirect_stderr, redirect_stdout
import csv
from io import StringIO
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

if __package__:
    from . import accuracy
else:
    import accuracy


def obs(i, distance=12, **changes):
    row = dict(frame=i, elapsed_s=i/4, segment=1, track_id=7, state="tracking",
               range_m=distance, near_m=distance-1, far_m=distance+1, user_minimum_m=10,
               relative_range_rate_mps="", behaviour_notes="private notes")
    row.update(changes)
    return row


class BenchmarkTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name)
        self.log = self.folder / "obs.csv"
        self.ref = self.folder / "ref.csv"

    def run_case(self, rows, refs, minimum=None):
        with self.log.open("w", encoding="utf-8-sig", newline="") as file:
            writer = csv.DictWriter(file, fieldnames=list(obs(0)))
            writer.writeheader()
            writer.writerows(rows)
        self.ref.write_text(refs, encoding="utf-8")
        return accuracy.benchmark(self.log, self.ref, minimum)

    def test_bias_error_and_warning_matrix(self):
        rows = [obs(0, 10), obs(1, 13), obs(2, 11), obs(3, 13)]
        refs = "frame,true_range_m\n0,10\n1,9\n2,12\n3,13\n"
        report = self.run_case(rows, refs)
        m = report["range_m"]
        self.assertEqual(m["bias"], 0.75)
        self.assertEqual(m["median_absolute_error"], 0.5)
        self.assertEqual(m["p95_absolute_error"], 4)
        self.assertEqual(m["coverage"], 1)
        self.assertEqual(report["interval_hit_fraction"], 0.75)
        self.assertEqual(report["warnings"], {
            "correct_warning": 1, "correct_clear": 1, "missed": 1, "false_warning": 1,
            "unknown_inside": 0, "unknown_outside": 0, "no_minimum": 0,
            "missed_or_unavailable": 1})
        self.assertIsNone(report["relative_rate_mps"]["coverage"])

    def test_p95_nearest_rank(self):
        rows = [obs(i, 10+i) for i in range(20)]
        refs = "frame,true_range_m\n" + "".join(f"{i},10\n" for i in range(20))
        self.assertEqual(self.run_case(rows, refs)["range_m"]["p95_absolute_error"], 18)

    def test_reference_denominator_includes_abstentions(self):
        rows = [obs(0), obs(1, state="lost"), obs(2, track_id=""), obs(3, near_m=""),
                obs(4, far_m=1), obs(5, segment=2), obs(7, track_id=9), obs(8)]
        refs = "frame,true_range_m,segment,track_id\n" + "".join(f"{i},9,1,7\n" for i in range(8))
        r = self.run_case(rows, refs, 9.5)
        self.assertEqual(r["range_m"]["coverage"], 1/8)
        self.assertEqual(r["range_m"]["failures"], {
            "missing_observation": 1, "missing_identity": 1, "not_tracking": 1,
            "invalid_interval": 1, "missing_range": 1, "identity_mismatch": 2})
        self.assertEqual(r["warnings"]["unknown_inside"], 7)
        self.assertEqual(r["warnings"]["missed_or_unavailable"], 8)

    def test_rate_is_only_as_logged_and_same_identity(self):
        rows = [obs(0, 13), obs(1, 11), obs(2, 9, relative_range_rate_mps=-8),
                obs(3, 11, segment=2, relative_range_rate_mps=8),
                obs(4, 12, segment=2), obs(5, 14, segment=2, relative_range_rate_mps=6)]
        refs = ("frame,true_range_m,true_rate_mps\n2,9,-7\n3,11,0\n"
                "4,12,4\n5,14,5\n6,17,5\n")
        rate = self.run_case(rows, refs)["relative_rate_mps"]
        self.assertEqual(rate["coverage"], 2/5)
        self.assertEqual(rate["failures"], {"rate_unavailable": 1,
                                             "insufficient_continuity": 1, "missing_observation": 1})
        self.assertEqual(rate["bias"], 0)
        self.assertEqual(rate["median_absolute_error"], 1)

    def test_rate_requires_matching_unbroken_history(self):
        for middle in (None, obs(1, state="ambiguous"), obs(1, track_id=8),
                       obs(1, track_id=""), obs(1, range_m="")):
            rows = [obs(0)] + ([middle] if middle else []) + [obs(2, relative_range_rate_mps=7)]
            m = self.run_case(rows, "frame,true_range_m,true_rate_mps\n2,4,8\n")
            self.assertEqual(m["relative_rate_mps"]["coverage"], 0)
            self.assertIsNone(m["relative_rate_mps"]["bias"])

    def test_rate_rejects_long_clock_gap(self):
        rows = [obs(0), obs(1), obs(2, elapsed_s=0.9, relative_range_rate_mps=7)]
        m = self.run_case(rows, "frame,true_range_m,true_rate_mps\n2,4,8\n")
        self.assertEqual(m["relative_rate_mps"]["coverage"], 0)

    def test_unknown_boundary_and_override(self):
        rows = [obs(0, user_minimum_m=""), obs(1, near_m="")]
        refs = "frame,true_range_m\n0,15\n1,15\n2,15\n"
        normal = self.run_case(rows, refs)
        self.assertEqual(normal["warnings"]["no_minimum"], 2)
        self.assertEqual(normal["warnings"]["unknown_outside"], 1)
        override = self.run_case(rows, refs, 15)
        self.assertEqual(override["warnings"]["correct_warning"], 1)
        self.assertEqual(override["warnings"]["unknown_inside"], 2)

    def test_invalid_inputs(self):
        good = "frame,true_range_m\n0,10\n"
        for rows, refs, m in (([obs(0), obs(0)], good, None),
                              ([obs(0), obs(1, elapsed_s=0)], good, None),
                              ([obs(0, near_m="inf")], good, None),
                              ([obs(0)], good + "0,10\n", None),
                              ([obs(0)], good + "1,nan\n", None),
                              ([obs(0)], "frame,true_range_m\n", None),
                              ([obs(0)], "frame,range_m\n0,3\n", None),
                              ([obs(0)], good, 0), ([obs(0)], good, float("nan"))):
            with self.assertRaises(ValueError):
                self.run_case(rows, refs, m)

    def test_cli_writes_new_json_and_no_private_text(self):
        self.run_case([obs(0)], "frame,true_range_m\n0,12\n")
        new = self.folder / "report.json"
        argv = ["accuracy.py", str(self.log), str(self.ref), "--minimum-m", "7.5"]
        with patch("sys.argv", argv), redirect_stdout(StringIO()) as out:
            accuracy.main()
        cli = json.loads(out.getvalue())
        self.assertEqual(cli["minimum_override_m"], 7.5)
        self.assertNotIn("private notes", out.getvalue())
        with patch("sys.argv", argv + ["--out", str(new)]):
            accuracy.main()
            with self.assertRaises(SystemExit), redirect_stderr(StringIO()):
                accuracy.main()
        self.assertEqual(json.loads(new.read_text()), cli)


if __name__ == "__main__":
    unittest.main()
