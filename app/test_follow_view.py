"""Offline video tests. The FFmpeg test uses an in-memory synthetic source."""
import csv
from hashlib import sha256
import json
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory
from threading import Event
from types import SimpleNamespace
import unittest
from unittest.mock import patch, Mock

import numpy as np

if __package__:
    from . import review
    from .follow_view import _windows, render_follow_video
else:
    import review
    from follow_view import _windows, render_follow_video


class FollowClipTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.directory = Path(temp.name)
        self.source = self.directory / "input.avi"
        self.source.write_bytes(b"synthetic test source")
        self.table = self.directory / "birds.csv"
        self.summary = self.directory / "summary.json"
        self.output = self.directory / "follow.mp4"
        self.model = dict(detector_model="@birds.pt", detector_sha256="b"*64,
                          detector_class_id=32, detector_label="Aquila chrysaetos")
        self.rows = []
        self.images = []
        self.fps = 12
        for frame in range(10):
            image = np.zeros((96, 160, 3), dtype=np.uint8)
            image[72:86, 100:120, 0] = 220
            row = dict(frame=frame, elapsed_s=frame/self.fps, segment=1, track_id=7,
                       state="tracking", left=100, top=72, right=120, bottom=86, **self.model)
            row["detector_model"] = "'@birds.pt"
            self.rows.append(row)
            if 2 <= frame <= 7:
                x = 10*(frame-2)
                image[10:30, x:x+20, 2] = 255
                self.rows.append(dict(row, segment=2, track_id=9, left=x, right=x+20, top=10, bottom=30))
            self.images.append(image)
        self.save()
        self.progress = []

    def save(self, verified=True):
        info = dict(frames=len(self.images), sightings=len(self.rows), **self.model)
        if verified:
            info["source_sha256"] = sha256(self.source.read_bytes()).hexdigest()
        self.summary.write_text(json.dumps(info), encoding="utf-8")
        with self.table.open("w", newline="", encoding="utf-8") as file:
            csvwriter = csv.DictWriter(file, fieldnames=self.rows[0])
            csvwriter.writeheader()
            csvwriter.writerows(self.rows)

    def fake_cv(self):
        cv = Mock()
        source_cap = Mock()
        source_cap.get.side_effect = lambda prop: self.fps if prop == cv.CAP_PROP_FPS else len(self.images)
        source_cap.read.side_effect = [(True, frame) for frame in self.images]
        writer = cv.VideoWriter.return_value
        self.clips = []
        writer.write.side_effect = lambda array: self.clips.append(array.copy())

        def finish():
            Path(cv.VideoWriter.call_args.args[0]).write_bytes(b"export")
        writer.release.side_effect = finish
        check_cap = Mock()
        check_cap.read.return_value = (True, None)
        cv.VideoCapture.side_effect = [source_cap, check_cap]
        return cv

    def render(self, segment=2, progress=None, cancel=None):
        return render_follow_video(self.source, self.table, segment, self.output,
                                   self.progress.append if progress is None else progress, cancel)

    def test_one_track_no_stale_frames_no_overwrite(self):
        original = self.source.read_bytes()
        with patch.dict("sys.modules", {"cv2": self.fake_cv()}):
            result = self.render("2")
            self.assertEqual(result, dict(start_frame=2, end_frame=7, frames=6, source_verified=True))
            self.assertEqual(self.progress, list(range(1, 7)))
            self.assertEqual(len(self.clips), 6)
            for image in self.clips:
                self.assertEqual(np.count_nonzero(image[:, :, 2]), 400)
                self.assertEqual(np.count_nonzero(image[:, :, 0]), 0)
            self.assertEqual(self.source.read_bytes(), original)
            with self.assertRaises(FileExistsError):
                self.render()
            self.assertEqual(self.output.read_bytes(), b"export")

    def test_legacy_recording_unverified(self):
        self.save(verified=False)
        with patch.dict("sys.modules", {"cv2": self.fake_cv()}):
            self.assertFalse(self.render()["source_verified"])

    def test_from_review_file_selected_label_and_real_segment_number(self):
        model = Mock(task="detect", names={1:"lake", 32:"Aquila chrysaetos"})
        def detect(frame, **kwargs):
            self.assertEqual(kwargs["classes"], [32])
            if not np.any(frame[:, :, 2]):
                return [Mock(boxes=None)]
            y, x = np.where(frame[:, :, 2] != 0)
            boxes = SimpleNamespace(xyxy=np.array([[x.min(), y.min(), x.max()+1, y.max()+1]]),
                                    cls=np.array([32]), id=np.array([9]), conf=np.array([.92]))
            return [Mock(boxes=boxes)]
        model.track.side_effect = detect
        weights = self.directory/"@birds.pt"
        weights.write_bytes(b"placeholder for a mock")
        choice = review.Selection(weights.resolve(), review.file_digest(weights), "detect", 32,
                                  "Aquila chrysaetos")
        report = self.directory/"review"
        cv = Mock()
        cv.VideoCapture.return_value.read.side_effect = [(True, frame) for frame in self.images] + [(False, None)]
        cv.VideoCapture.return_value.get.return_value = self.fps
        with patch.object(review, "_load_models", return_value=(model, None)), \
                patch.dict("sys.modules", {"cv2": cv}):
            result = review.review_file(self.source, weights, None, report, selection=choice)
        self.assertEqual(result["segments"], 1)
        self.table = report/"birds.csv"
        with patch.dict("sys.modules", {"cv2": self.fake_cv()}):
            self.assertEqual(self.render(1), dict(start_frame=2, end_frame=7, frames=6, source_verified=True))

    def test_reject_incomplete_or_mismatched_review(self):
        self.source.write_bytes(b"other")
        with self.assertRaisesRegex(ValueError, "does not match"):
            self.render()
        self.summary.unlink()
        with self.assertRaisesRegex(ValueError, "completed"):
            self.render()
        self.assertFalse(self.output.exists())

    def test_invalid_or_absent_segment(self):
        for segment in (None, 0, "0.5", True, -2, 22):
            with self.subTest(segment=segment), self.assertRaises(ValueError):
                self.render(segment)

    def test_identity_change_and_missing_frame(self):
        selected = next(row for row in self.rows if row["frame"] == 4 and row["segment"] == 2)
        for key, bad in [("detector_sha256", "d"*64), ("detector_class_id", 9),
                         ("detector_model", "other.pt"), ("detector_label", "owl"),
                         ("track_id", 7), ("track_id", 22), ("state", "ambiguous"),
                         ("elapsed_s", "nan")]:
            original = selected[key]
            selected[key] = bad
            self.save()
            with self.subTest(key=key), self.assertRaises(ValueError):
                self.render()
            selected[key] = original
        self.rows.remove(selected)
        self.save()
        with self.assertRaisesRegex(ValueError, "gap"):
            self.render()
        self.assertFalse(self.output.exists())

    def test_cancel_removes_partial_output(self):
        flag = Event()
        before = set(self.directory.iterdir())
        with patch.dict("sys.modules", {"cv2": self.fake_cv()}), self.assertRaises(InterruptedError):
            self.render(progress=lambda n: flag.set(), cancel=flag)
        self.assertEqual(before, set(self.directory.iterdir()))

    def test_failed_codec(self):
        cv = self.fake_cv()
        cv.VideoWriter.return_value.isOpened.return_value = False
        with patch.dict("sys.modules", {"cv2": cv}), self.assertRaises(RuntimeError):
            self.render()
        self.assertFalse(self.output.exists())

    def test_geometry_and_timing(self):
        for w, h in ((80, 161), (319, 81), (101, 101)):
            track = [(0, 0, (0, 0, 12, 12)), (1, .1, (w-15, h-15, w, h))]
            (cw, ch), positions = _windows(track, w, h, 10)
            self.assertEqual(cw % 2 + ch % 2, 0)
            for (_, _, (l,t,r,b)), (x,y) in zip(track, positions):
                self.assertTrue(0 <= x <= l < r <= x+cw <= w)
                self.assertTrue(0 <= y <= t < b <= y+ch <= h)
        with self.assertRaises(ValueError):
            _windows(track, 101, 101, 9)
        with self.assertRaises(ValueError):
            _windows(track, 101, 100, 10)

    def test_full_frame_odd_dimensions(self):
        self.images = [np.zeros((97, 161, 3), dtype=np.uint8) for _ in self.images]
        for row in self.rows:
            if row["segment"] == 2:
                row.update(left=0, top=0, right=161, bottom=97)
        self.save()
        with patch.dict("sys.modules", {"cv2": self.fake_cv()}):
            self.render()
        self.assertEqual(self.clips[0].shape, (98, 162, 3))

    @unittest.skipUnless(shutil.which("ffmpeg") and shutil.which("ffprobe"), "Optional FFmpeg integration")
    def test_real_mp4_reframe(self):
        self.source = self.directory / "local.mp4"
        tool = ["ffmpeg", "-v", "error", "-nostdin", "-threads", "1", "-filter_threads", "1"]
        subprocess.run(tool + ["-f", "rawvideo", "-s", "160x96", "-pix_fmt", "bgr24",
                               "-r", str(self.fps), "-i", "-", "-c:v", "mpeg4", "-q:v", "2",
                               "-pix_fmt", "yuv420p", "-n", str(self.source)],
                       input=np.stack(self.images).tobytes(), check=True)
        self.save()
        with patch.dict("sys.modules", {"cv2": None}):
            self.assertEqual(self.render()["frames"], 6)
        result = subprocess.run(tool + ["-i", str(self.output), "-f", "rawvideo", "-pix_fmt", "bgr24", "-"],
                                capture_output=True, check=True)
        frames = np.frombuffer(result.stdout, dtype=np.uint8).reshape((6,-1,3))
        for frame in frames:
            self.assertGreater((frame[:, 2] > 170).sum(), 335)
            self.assertLess((frame[:, 0] > 170).sum(), 10)


if __name__ == "__main__":
    unittest.main()
