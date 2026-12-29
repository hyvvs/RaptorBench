"""Integration tests for the camera worker, image preview and observation log.

Use synthetic BGR arrays and fake detector responses. Neither a device, trained
weights, a graphical display, nor OpenCV is needed. NumPy and Pillow are required.
"""

import csv
import json
from pathlib import Path
import tempfile
from threading import Event
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

if __package__:
    from . import station, perception
    from .capture_device import Frame
else:
    import station
    import perception
    from capture_device import Frame


def detection(track, x=70):
    if track is None:
        return [SimpleNamespace(boxes=None)]
    boxes = SimpleNamespace(xyxy=np.array([[x, 18, x+60, 78]]),
                            cls=np.array([14]), conf=np.array([0.96]), id=np.array([track]))
    return [SimpleNamespace(boxes=boxes)]


class FakeCapture:
    is_live = True
    fps = 30

    def __init__(self, images, record_dir):
        self.images = iter(enumerate(images))
        self.output = record_dir
        self.closed = False

    def __enter__(self):
        if self.output is not None:
            self.output.mkdir()
        return self

    def __exit__(self, *exc):
        self.closed = True

    def read(self):
        item = next(self.images, None)
        if item is None:
            return None
        index, bgr = item
        return Frame(index, bgr, 0.3*index, time.monotonic())


class StationTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.out = self.root / "session"
        self.stop, self.reset = Event(), Event()
        self.image = np.full((96, 192, 3), [10, 40, 220], dtype=np.uint8)
        self.detector = Mock(task="detect", names={14: "bird"}, predictor=None)
        self.published = []

    def stream(self, opts, images, responses=(), classifier=None, callback=None):
        camera = FakeCapture(images, opts.output)
        self.detector.track.side_effect = responses

        def publish(image, row):
            self.published.append((image, row))
            if callback:
                callback(row)
        with patch.object(station, "Capture", return_value=camera) as source, \
                patch.object(perception, "_load_models", return_value=(self.detector, classifier)):
            count = station.process_stream(opts, self.stop, self.reset, publish)
        self.assertTrue(camera.closed)
        self.assertEqual(count, len(self.published))
        self.source_kwargs = source.call_args.kwargs
        return [row for _, row in self.published]

    def read_log(self):
        with (self.out / "observations.csv").open(newline="", encoding="utf-8") as file:
            csv_reader = csv.DictReader(file)
            self.assertEqual(tuple(csv_reader.fieldnames), station.FIELDS)
            return list(csv_reader)

    def test_preview_only_rgb_copy_and_no_disk_writes(self):
        rows = self.stream(station.Settings(3, minimum=12.3), [self.image])
        self.assertEqual(rows[0]["state"], "preview")
        self.assertEqual(rows[0]["distance_check"], "Range unknown")
        self.assertIsNone(rows[0]["range_m"])
        self.assertEqual(self.source_kwargs, {"source": 3, "record_dir": None})
        self.detector.track.assert_not_called()
        self.assertFalse(any(self.root.iterdir()))
        rendered = station.preview(*self.published[0])
        self.image[:] = 0
        self.assertEqual(rendered.mode, "RGB")
        self.assertEqual(rendered.getpixel((0, 0)), (220, 40, 10))

    def test_marked_preview_preserves_input_and_scales(self):
        image = np.zeros((1320, 2112, 3), dtype=np.uint8)
        output = station.preview(image, dict(x1=100, y1=120, x2=400, y2=500))
        self.assertEqual(output.size, (1056, 660))
        self.assertEqual(output.getpixel((50, 60)), (101, 255, 217))
        self.assertEqual(output.getpixel((100, 100)), (0, 0, 0))
        self.assertFalse(image.any())

    def test_log_loss_stays_latched_until_new_segment(self):
        opts = station.Settings(0, detector=Path("detector.pt"), output=self.out, minimum=31.5)
        rows = self.stream(opts, [self.image] * 6,
                           [detection(None), detection(1), detection(1, x=76), detection(2), detection(2)],
                           callback=lambda r: self.reset.set() if r["frame"] == 4 else None)
        self.assertEqual([r["state"] for r in rows],
                         ["searching", "tracking", "tracking", "lost", "lost", "tracking"])
        self.assertEqual(self.detector.track.call_count, 5)
        self.assertFalse(self.reset.is_set())
        saved = self.read_log()
        self.assertEqual([r["segment"] for r in saved], ["1"]*5 + ["2"])
        self.assertEqual([r["track_id"] for r in saved], ["", "1", "1", "1", "1", "2"])
        self.assertEqual(saved[2]["image_direction"], "right")
        self.assertAlmostEqual(float(saved[2]["vx_px_s"]), 20.)
        self.assertEqual(saved[2]["x1"], "76")
        self.assertEqual(saved[2]["user_minimum_m"], "31.5")
        self.assertEqual(saved[3]["distance_check"], "Review identity")
        self.assertEqual(saved[3]["x1"], "")
        self.assertEqual(saved[5]["vx_px_s"], "")
        self.assertTrue(all(r["range_m"] == r["verified_species"] == r["behaviour_notes"] == "" for r in saved))

    def test_classifier_review_and_formula_escaping_in_log(self):
        suggestion = SimpleNamespace(probs=SimpleNamespace(top1=0, top1conf=0.93), names={0: "=sample"})
        classifier = Mock(task="classify", return_value=[suggestion])
        opts = station.Settings(0, Path("detector.pt"), Path("species.pt"), output=self.out)
        self.stream(opts, [self.image]*3, [detection(1)]*3, classifier)
        saved = self.read_log()
        self.assertEqual([r["species_suggestion"] for r in saved], ["unknown", "unknown", "'=sample"])
        self.assertAlmostEqual(float(saved[-1]["species_score"]), 0.93)
        self.assertEqual(saved[-1]["user_minimum_m"], "")

    def test_actual_stereo_matching_then_unmeasurable_and_lost(self):
        config = self.root / "calibration.json"
        config.write_text(json.dumps(dict(width=192, height=96, focal_px=800,
            baseline_m=0.25, min_disparity_px=2, max_disparity_px=32, error_px=1.0,
            rectified=True, synchronized=True, layout="left_right")), encoding="utf-8")
        left = np.random.default_rng(42).integers(10, 245, self.image.shape, dtype=np.uint8)
        right = np.zeros_like(left)
        right[:, :-10] = left[:, 10:]
        pair = np.hstack((left, right))
        opts = station.Settings(1, Path("detector.pt"), calibration=config, minimum=19, output=self.out)
        rows = self.stream(opts, [pair, np.hstack((left, self.image)), pair],
                           [detection(1), detection(1), detection(None)])
        self.assertEqual(self.source_kwargs["width"], 384)
        self.assertEqual(self.source_kwargs["height"], 96)
        np.testing.assert_array_equal(self.published[0][0], left)
        self.assertAlmostEqual(rows[0]["range_m"], 20., delta=0.05)
        # Compare against the near bound, not only the central estimate.
        self.assertLess(rows[0]["near_m"], 19.)
        self.assertEqual(rows[0]["distance_check"], "At or inside minimum")
        self.assertEqual(rows[1]["distance_check"], "Range unknown")
        self.assertEqual(rows[2]["distance_check"], "Review identity")
        saved = self.read_log()
        self.assertEqual(float(saved[0]["disparity_px"]), 10)
        self.assertGreaterEqual(int(saved[0]["stereo_matches"]), 4)
        for row in saved[1:]:
            self.assertEqual(row["range_m"], "")
            self.assertEqual(row["near_m"], "")
            self.assertEqual(row["far_m"], "")

    def test_explicit_stop_and_pre_cancel(self):
        opts = station.Settings(0)
        rows = self.stream(opts, [self.image]*4, callback=lambda _: self.stop.set())
        self.assertEqual(len(rows), 1)
        with patch.object(station, "Capture") as source:
            self.assertEqual(station.process_stream(opts, self.stop, self.reset, Mock()), 0)
            source.assert_not_called()

    def test_bad_settings_and_distance_status(self):
        for minimum in (float("inf"), float("nan"), 0, -0.5):
            with self.assertRaises(ValueError):
                station.Settings(0, minimum=minimum)
        with self.assertRaises(ValueError):
            station.Settings(0, classifier=Path("species.pt"))
        measurement = SimpleNamespace(near_m=11.2)
        obs = perception.Observation("tracking")
        self.assertEqual(station.status(obs, measurement, None), "No minimum set")
        self.assertEqual(station.status(obs, measurement, 11.2), "At or inside minimum")
        self.assertEqual(station.status(obs, measurement, 10), "Above minimum estimate")


if __name__ == "__main__":
    unittest.main()
