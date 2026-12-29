"""Review a selected class with synthetic frames and local placeholder weights."""
from contextlib import nullcontext
import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as Obj
import unittest
from unittest.mock import Mock, patch

import numpy as np

if __package__:
    from . import review
    from .model_catalog import Selection, file_digest
    from .test_review import sample, mask
else:
    import review
    from model_catalog import Selection, file_digest
    from test_review import sample, mask


class MixedBoxes:
    """Return all classes even when the caller supplied a filter."""
    xyxy = np.array([[0, 0, 6, 6], [4, 15, 50, 54], [100, 13, 145, 54]])
    id = np.array([3, 5, 6])
    cls = np.array([0, 1, 2])
    conf = np.array([.99, .98, .93])

    def __len__(self):
        return len(self.id)


def model_for(task):
    model = Mock(task=task, names={0: "person", 1: "bird", 2: "golden_eagle"})
    masks = [Obj(cpu=lambda n=n: Obj(numpy=lambda: mask(n))) for n in (1, 0, 1)]
    model.track.return_value = [Obj(boxes=MixedBoxes(), masks=Obj(data=masks))]
    return model


class ReviewSelectionTests(unittest.TestCase):
    def setUp(self):
        work = TemporaryDirectory()
        self.addCleanup(work.cleanup)
        root = Path(work.name).resolve()
        self.weights = root / "@custom.pt"
        self.weights.write_bytes(b"synthetic detector")
        self.video = root / "clip.mp4"
        self.video.touch()
        self.out = root / "analysis"

    def choice(self, task="segment"):
        return Selection(self.weights, file_digest(self.weights), task, 2, "golden_eagle")

    def read_rows(self, name):
        with (self.out / name).open(encoding="utf-8", newline="") as file:
            return list(csv.DictReader(file))

    def test_selected_class_and_mask_with_separate_species_suggestion(self):
        model = model_for("segment")
        prediction = Obj(names={0: "another_species"}, probs=Obj(top1=0, top1conf=.98))
        classifier = Mock(task="classify", return_value=[prediction])
        selected = self.choice()
        stream = [sample(i) for i in range(3)]
        with patch.object(review, "_load_models", return_value=(model, classifier)), \
                patch.object(review, "frames_from", return_value=nullcontext(stream)):
            stats = review.review_file(self.video, self.weights, "species.pt", self.out,
                                       selection=selected)
        self.assertEqual((stats["sightings"], stats["segments"], stats["ranged"]), (3, 1, 3))
        self.assertEqual([c.kwargs["classes"] for c in model.track.call_args_list], [[2]] * 3)
        rows = self.read_rows("birds.csv")
        self.assertEqual([float(r["range_m"]) for r in rows], [17., 17.25, 17.5])
        self.assertEqual([r["species_suggestion"] for r in rows], ["unknown"] * 2 + ["another_species"])
        checks = self.read_rows("check_ids.csv")
        self.assertEqual(len(checks), 1)
        for row in rows + checks:
            self.assertEqual(row["track_id"], "6")
            self.assertEqual(row["detector_class_id"], "2")
            self.assertEqual(row["detector_label"], "golden_eagle")
            self.assertEqual(row["detector_sha256"], selected.digest)
            self.assertEqual(row["detector_model"], "'@custom.pt")
            self.assertEqual(row["verified_species"], "")
        summary = json.loads((self.out / "summary.json").read_text(encoding="utf-8"))
        self.assertEqual(stats, summary)
        self.assertEqual(summary["detector_model"], "@custom.pt")
        self.assertEqual(summary["detector_sha256"], selected.digest)
        self.assertEqual(summary["detector_class_id"], 2)
        self.assertEqual(summary["detector_label"], selected.label)

    def test_detection_only_ignores_masks(self):
        stats = review.review_stream([sample()], model_for("detect"), None, self.out,
                                     selection=self.choice("detect"))
        self.assertEqual(stats["ranged"], 0)
        row, = self.read_rows("birds.csv")
        self.assertEqual(row["range_m"], "")
        self.assertEqual(row["range_status"], "No instance mask")

    def test_reused_detector_resets_tracker_when_switching_bird(self):
        model = model_for("detect")
        model.predictor = Obj(trackers=[Mock()])
        eagle = self.choice("detect")
        generic = Selection(eagle.path, eagle.digest, "detect", 1, "bird")
        review.review_stream([sample()], model, None, self.out, selection=eagle)
        review.review_stream([sample()], model, None, self.out.with_name("second"), selection=generic)
        self.assertEqual(model.predictor.trackers[0].reset.call_count, 2)
        self.assertEqual([c.kwargs["classes"] for c in model.track.call_args_list], [[2], [1]])

    def test_mismatched_path_or_changed_file_stops_before_load(self):
        selected = self.choice()
        alternate = self.weights.with_name("another.pt")
        alternate.write_bytes(self.weights.read_bytes())
        with patch.object(review, "_load_models") as loader:
            with self.assertRaises(ValueError):
                review.review_file(self.video, alternate, None, self.out, selection=selected)
            self.weights.write_bytes(b"replaced detector")
            with self.assertRaises(ValueError):
                review.review_file(self.video, self.weights, None, self.out, selection=selected)
        loader.assert_not_called()
        self.assertFalse(self.out.exists())

    def test_reject_changed_task_or_label_before_tracking(self):
        for task, label in (("detect", "golden_eagle"), ("segment", "kestrel")):
            model = model_for(task)
            model.names[2] = label
            with self.assertRaises(ValueError):
                review.review_stream([sample()], model, None, self.out, selection=self.choice())
            model.track.assert_not_called()
            self.assertFalse(self.out.exists())

    def test_empty_frames_still_identify_the_selected_model_in_summary(self):
        model = model_for("detect")
        model.track.return_value = [Obj(boxes=None)]
        result = review.review_stream([sample()], model, None, self.out, selection=self.choice("detect"))
        self.assertEqual(result["sightings"], 0)
        self.assertEqual(result["detector_label"], "golden_eagle")
        self.assertEqual(self.read_rows("birds.csv"), [])
        self.assertEqual(self.read_rows("frames.csv")[0]["detections"], "0")

    def test_legacy_file_review_uses_generic_bird(self):
        model = model_for("segment")
        with patch.object(review, "_load_models", return_value=(model, None)), \
                patch.object(review, "frames_from", return_value=nullcontext([sample()])):
            result = review.review_file(self.video, self.weights, None, self.out)
        self.assertEqual(result["detector_label"], "bird")
        self.assertEqual(result["detector_sha256"], file_digest(self.weights))
        self.assertEqual(model.track.call_args.kwargs["classes"], [1])


if __name__ == "__main__":
    unittest.main()
