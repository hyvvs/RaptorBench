"""Integration tests for the practice study, with no camera or detector."""
import csv
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

if __package__:
    from . import example_study as example
    from . import behaviour
else:
    import example_study as example
    import behaviour


class PracticeTests(unittest.TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.parent = Path(folder.name)

    def test_synthetic_study_and_journal(self):
        log, warning = example.make_example(self.parent, video=False)
        self.assertEqual(warning, "")
        self.assertEqual(log, self.parent/"Raptor_Practice"/"observations.csv")
        with log.open(encoding="utf-8", newline="") as stream:
            records = list(csv.DictReader(stream))
        self.assertEqual(len(records), 108)
        self.assertTrue(all(r["detector_label"].startswith("SYNTHETIC") for r in records))
        self.assertTrue(all(not r["range_m"] and r["px4_link"] == "off" for r in records))
        self.assertTrue(all(r["state"] == "lost" for r in records[48:60]))
        book = behaviour.Journal(log)
        self.assertEqual(list(book.groups), [1, 2])
        self.assertEqual([len(g["samples"]) for g in book.groups.values()], [48, 48])
        self.assertEqual(book.groups[2]["samples"][0]["t"], 5.)
        book.save(behaviour.Entry(1, 0, 47, "", "Straight motion"))
        book.save(behaviour.Entry(2, 79, 87, "", "Turn", "High", "Synthetic triangle"))
        self.assertEqual(behaviour.Journal(log).entries, book.entries)
        self.assertEqual(book.output.name, "observations.behaviour.csv")
        with self.assertRaises(ValueError):
            book.save(behaviour.Entry(1, 2, 60, "", "Crosses gap"))

    def test_new_copy_does_not_replace_anything(self):
        (self.parent/"Raptor_Practice").write_bytes(b"keep")
        first, _ = example.make_example(self.parent, video=False)
        second, _ = example.make_example(self.parent, video=False)
        self.assertEqual(first.parent.name, "Raptor_Practice_2")
        self.assertEqual(second.parent.name, "Raptor_Practice_3")
        self.assertEqual(first.read_bytes(), second.read_bytes())
        self.assertEqual((self.parent/"Raptor_Practice").read_bytes(), b"keep")

    def test_without_video_dependencies(self):
        with patch.object(example, "_video", side_effect=ImportError("Missing video library")):
            log, warning = example.make_example(self.parent)
        self.assertIn("Missing video library", warning)
        self.assertFalse((log.parent/"capture.avi").exists())
        self.assertEqual(len(behaviour.Journal(log).groups), 2)

    def test_real_video_shape_positions_and_reopened_annotation(self):
        try:
            import cv2, numpy, PIL
        except ImportError:
            self.skipTest("Practice video requires OpenCV, NumPy and Pillow")
        log, warning = example.make_example(self.parent)
        self.assertEqual(warning, "")
        book = behaviour.Journal(log)
        preview = behaviour.Preview(book, log.parent/"capture.avi")
        try:
            for segment, frame, expected in [(1, 0, (96,237,191)), (1, 47, (96,237,191)),
                                               (2, 83, (255,197,90)), (2, 107, (255,197,90))]:
                _, x, y = example._point(frame)
                colour = preview.read(segment, frame).getpixel((x, y))
                self.assertLess(max(abs(a-b) for a,b in zip(colour, expected)), 15)
        finally:
            preview.close()
        entry = behaviour.Entry(2, 80, 90, "", "Turn")
        book.save(entry)
        self.assertEqual(behaviour.Journal(log).entries, [entry])

    def test_launch_opens_viewer_then_cancel_creates_nothing(self):
        with patch("tkinter.Tk"), patch("tkinter.messagebox.showinfo"), \
                patch("tkinter.filedialog.askdirectory", side_effect=[str(self.parent), ""]), \
                patch.object(example, "_video", side_effect=ImportError("No OpenCV")), \
                patch.object(behaviour, "main") as viewer:
            example.main()
            example.main()
        viewer.assert_called_once_with(self.parent/"Raptor_Practice"/"observations.csv")
        self.assertEqual(len(list(self.parent.iterdir())), 1)


if __name__ == "__main__":
    unittest.main()
