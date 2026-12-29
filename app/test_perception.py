"""Perception logic tests. No weights, GPU, camera or external packages required."""
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, Mock, patch

if __package__:
    from . import perception
else:
    import perception


def tensors(values):
    return SimpleNamespace(tolist=lambda: values)


def scene(*detections):
    # A detection has the form (track, confidence, class, bbox).
    if not detections:
        return [SimpleNamespace(boxes=None)]
    ids, scores, classes, rects = map(list, zip(*detections))
    boxes = SimpleNamespace(
        id=None if all(i is None for i in ids) else tensors(ids),
        conf=tensors(scores), cls=tensors(classes), xyxy=tensors(rects))
    return [SimpleNamespace(boxes=boxes)]


def prediction(label, confidence):
    probs = SimpleNamespace(top1=0, top1conf=confidence)
    return [SimpleNamespace(probs=probs, names={0: label})]


def bird(track=7, score=0.93, cls=14, x=50, y=50):
    return track, score, cls, [x, y, x+40, y+40]


def build(frames, predictions=None, names=None, bird_class=None):
    detector = Mock(task="detect", names=names or {14: "bird", 0: "person"}, predictor=None)
    detector.track.side_effect = frames
    classifier = None if predictions is None else Mock(task="classify", side_effect=predictions)
    with patch.object(perception, "_load_models", return_value=(detector, classifier)):
        analyzer = perception.Analyzer("model.pt", "species.pt" if predictions else None, bird_class)
    return analyzer, detector, classifier


class PerceptionTests(unittest.TestCase):
    def setUp(self):
        self.frame = MagicMock()
        self.frame.shape = (480, 640, 3)

    def test_preview_and_time_validation(self):
        a = perception.Analyzer()
        self.assertEqual(a.process(self.frame, 0), perception.Observation("preview"))
        for bad in (0, -0.5, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                a.process(self.frame, bad)
        with self.assertRaises(ValueError):
            a.process(SimpleNamespace(shape=(10, 10)), 1)

    def test_never_download_missing_model(self):
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaises(ValueError):
                perception.Analyzer(Path(d) / "missing.pt")
        with self.assertRaises(ValueError):
            perception.Analyzer(classifier="species.pt")

    def test_class_mapping(self):
        with self.assertRaises(ValueError):
            build([], bird_class=0)
        with self.assertRaises(ValueError):
            build([], names={0: "eagle"})
        a, detector, _ = build([scene(bird(cls=0))], names={0: "eagle"}, bird_class=0)
        self.assertEqual(a.process(self.frame, 0).track_id, 7)
        self.assertEqual(detector.track.call_args.kwargs["classes"], [0])

    def test_coordinates_and_confidence(self):
        a, detector, _ = build([scene(), scene(bird(score=0.2), bird(cls=0), bird(track=None)),
                                 scene(bird(track=2, x=-3, y=-4), bird(track=3, score=0.8, x=250)),
                                 scene(bird(track=3, score=0.99, x=205), bird(track=2, x=3, y=0))])
        self.assertEqual(a.process(self.frame, 0).state, "searching")
        self.assertEqual(a.process(self.frame, 0.1).state, "searching")
        first = a.process(self.frame, 0.2)
        self.assertEqual(first.bbox, (0, 0, 37, 36))
        self.assertEqual(first.confidence, 0.93)
        self.assertEqual(first.bird_count, 2)
        self.assertEqual(a.process(self.frame, 0.3).track_id, 2)
        self.assertTrue(detector.track.call_args.kwargs["persist"])

    def test_cardinal_motion_sign_and_units(self):
        a, _, _ = build([scene(bird()), scene(bird(x=62, y=38)), scene(bird(x=74, y=26))])
        self.assertIsNone(a.process(self.frame, 1).vx_px_s)
        a.process(self.frame, 1.1)
        item = a.process(self.frame, 1.2)
        self.assertAlmostEqual(item.vx_px_s, 120)
        self.assertAlmostEqual(item.vy_px_s, -120)
        self.assertEqual(item.direction, "up-right")
        self.assertEqual(item.species, "unknown")

    def test_lost_never_jumps_to_next_track(self):
        a, detector, _ = build([scene(bird()), scene(bird(track=9)), scene(bird(track=9))])
        a.process(self.frame, 0)
        lost = a.process(self.frame, 0.1)
        self.assertEqual(lost.state, "lost")
        self.assertEqual(lost.track_id, 7)
        self.assertIsNone(lost.bbox)
        self.assertEqual(a.process(self.frame, 0.2), lost)
        self.assertEqual(detector.track.call_count, 2)
        a.reset()
        self.assertEqual(a.process(self.frame, 0).track_id, 9)

    def test_ambiguity_latches(self):
        for disputed in (scene(bird(), bird(track=3, x=60)), scene(bird(), bird(x=140)),
                         scene(bird(x=450))):
            a, _, _ = build([scene(bird()), disputed])
            a.process(self.frame, 0)
            item = a.process(self.frame, 0.1)
            self.assertEqual(item.state, "ambiguous")
            self.assertEqual(a.process(self.frame, 0.2), item)
            self.assertIsNone(item.bbox)

    def test_geometry_or_long_gap_discards_identity(self):
        for t, shape in ((1.2, (480, 640, 3)), (0.1, (640, 640, 3))):
            a, _, _ = build([scene(bird())])
            a.process(self.frame, 0)
            self.assertEqual(a.process(SimpleNamespace(shape=shape), t).state, "lost")

    def test_interpolated_crossing_between_frames(self):
        a, _, _ = build([scene(bird(x=30), bird(track=3, x=140)),
                         scene(bird(x=140), bird(track=3, x=30))])
        self.assertEqual(a.process(self.frame, 0).state, "tracking")
        self.assertEqual(a.process(self.frame, 0.1).state, "ambiguous")

    def test_confident_species_consensus_then_unknown(self):
        predictions = [prediction(name, value) for name, value in
                       [("hawk", 0.98), ("eagle", 0.92), ("eagle", 0.94),
                        ("eagle", 0.96), ("eagle", 0.7)]]
        a, _, classifier = build([scene(bird())]*6, predictions)
        items = [a.process(self.frame, t) for t in (0, 0.1, 0.25, 0.5, 0.75, 1)]
        self.assertEqual([x.species for x in items], ["unknown"]*4 + ["eagle", "unknown"])
        self.assertAlmostEqual(items[4].species_score, 0.94)
        self.assertIsNone(items[5].species_score)
        self.assertEqual(classifier.call_count, 5)

    def test_small_crop_and_reset_clear_evidence(self):
        tiny = (7, 0.95, 14, [50, 50, 60, 60])
        a, _, classifier = build([scene(bird()), scene(bird()), scene(tiny),
                                  scene(bird()), scene(bird()), scene(bird())],
                                 [prediction("eagle", 1.0)]*5)
        for t in (0, 0.25, 0.5, 0.75, 1):
            self.assertEqual(a.process(self.frame, t).species, "unknown")
        a.reset()
        self.assertEqual(a.process(self.frame, 1.25).species, "unknown")
        self.assertEqual(classifier.call_count, 5)


if __name__ == "__main__":
    unittest.main()
