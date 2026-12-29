"""Camera adapter tests with stand-ins for OpenCV. No device or model needed."""

import csv
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

if __package__:
    from . import capture_device as device
else:
    import capture_device as device


class FakeOpenCVError(Exception):
    pass


class CaptureTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.clip = self.root / "video.avi"
        self.clip.touch()
        self.out = self.root / "study"
        self.img = SimpleNamespace(shape=(480, 640, 3))
        self.cap = Mock()
        self.cap.isOpened.return_value = True
        self.meta = {3: 1280, 4: 720, 5: 25.0}
        self.cap.get.side_effect = self.meta.get
        self.cap.read.side_effect = [(True, self.img), (True, self.img), (False, None)]
        self.writer = Mock()
        self.writer.isOpened.return_value = True
        self.writer.release.side_effect = lambda: (self.out / "capture.avi").write_bytes(b"test")
        self.cv = SimpleNamespace(
            VideoCapture=Mock(return_value=self.cap), VideoWriter=Mock(return_value=self.writer),
            VideoWriter_fourcc=Mock(return_value=987), CAP_PROP_FRAME_WIDTH=3,
            CAP_PROP_FRAME_HEIGHT=4, CAP_PROP_FPS=5, error=FakeOpenCVError,
        )
        fake_import = patch.dict("sys.modules", {"cv2": self.cv})
        fake_import.start()
        self.addCleanup(fake_import.stop)

    def test_camera_capture_and_record(self):
        with patch.object(device.time, "monotonic", side_effect=[11.5, 11.625]):
            with device.Capture(2, self.out, width=1280, height=720) as cam:
                self.assertTrue(cam.is_live)
                self.assertTrue(cam.record_dir.is_dir())
                frame = cam.read()
                self.assertEqual(frame.index, 0)
                self.assertIs(frame.bgr, self.img)
                self.assertEqual(frame.time_s, 0.0)
                self.assertEqual(frame.capture_s, 11.5)
                self.assertEqual((cam.width, cam.height), (640, 480))
                self.assertEqual(cam.read().time_s, 0.125)
        self.cv.VideoCapture.assert_called_once_with(2)
        self.cap.set.assert_any_call(3, 1280)
        self.cap.set.assert_any_call(4, 720)
        self.cv.VideoWriter_fourcc.assert_called_once_with(*"MJPG")
        self.cv.VideoWriter.assert_called_once_with(str(self.out / "capture.avi"), 987, 25.0, (640, 480))
        self.assertEqual(self.writer.write.call_count, 2)
        self.writer.release.assert_called_once()
        self.cap.release.assert_called_once()
        with (self.out / "timestamps.csv").open(newline="") as f:
            log = list(csv.DictReader(f))
        self.assertEqual([x["frame"] for x in log], ["0", "1"])
        self.assertEqual([float(x["time_s"]) for x in log], [0.0, 0.125])
        self.assertEqual([float(x["capture_s"]) for x in log], [11.5, 11.625])
        self.assertEqual(log[0]["fps_assumed"], "0")
        cam.close()  # idempotent
        self.cap.release.assert_called_once()

    def test_stereo_capture_requests_full_width_mjpg(self):
        self.cv.CAP_PROP_FOURCC = 8
        self.img.shape = (720,2560,3)
        with device.Capture(2, width=2560, height=720) as cam:
            self.assertEqual(cam.read().bgr.shape,(720,2560,3))
        self.cv.VideoWriter_fourcc.assert_called_with(*"MJPG")
        self.cap.set.assert_any_call(8,987)
        self.cap.set.assert_any_call(3,2560)
        self.cap.set.assert_any_call(4,720)

    def test_movie_and_eof(self):
        with device.Capture(self.clip, width=800) as cam:
            self.assertFalse(cam.is_live)
            self.assertEqual([f.time_s for f in cam], [0.0, 0.04])
            self.assertIsNone(cam.read())
        self.cv.VideoCapture.assert_called_once_with(str(self.clip.resolve()))
        self.cap.set.assert_not_called()
        self.cap.release.assert_called_once()
        self.cv.VideoWriter.assert_not_called()

    def test_missing_camera_fps_fallback_and_disconnection(self):
        self.meta[5] = float("nan")
        with self.assertRaisesRegex(RuntimeError, "Camera stopped"):
            with device.Capture() as cam:
                self.assertTrue(cam.fps_assumed)
                self.assertEqual(cam.fps, 30)
                list(cam)
        self.cap.release.assert_called_once()

    def test_missing_movie_fps(self):
        self.meta[5] = 0
        with self.assertRaisesRegex(ValueError, "frame rate"):
            device.Capture(self.clip).read()
        self.cap.release.assert_called_once()

    def test_input_validation(self):
        for source in (False, -1, 0.5, "https://example.invalid/", self.root / "absent.avi", self.root):
            with self.subTest(source=source), self.assertRaises(ValueError):
                device.Capture(source=source)
        with self.assertRaises(ValueError):
            device.Capture(width=-1)
        self.cv.VideoCapture.assert_not_called()

    def test_does_not_replace_recording(self):
        self.out.mkdir()
        (self.out / "capture.avi").write_bytes(b"original")
        with self.assertRaises(FileExistsError):
            device.Capture(record_dir=self.out).read()
        self.assertEqual((self.out / "capture.avi").read_bytes(), b"original")
        self.cap.release.assert_called_once()

    def test_failed_camera_open_preserves_directory(self):
        self.cap.isOpened.return_value = False
        with self.assertRaisesRegex(RuntimeError, "Cannot open camera"):
            device.Capture(record_dir=self.out).open()
        self.assertFalse(self.out.exists())
        self.cap.release.assert_called_once()

    def test_failed_writer_is_released(self):
        self.writer.isOpened.return_value = False
        with self.assertRaisesRegex(RuntimeError, "MJPEG"):
            device.Capture(record_dir=self.out).read()
        self.cap.release.assert_called_once()
        self.writer.release.assert_called_once()

    def test_shape_change_is_rejected(self):
        other = SimpleNamespace(shape=(360, 640, 3))
        self.cap.read.side_effect = [(True, self.img), (True, other)]
        with self.assertRaisesRegex(RuntimeError, "dimensions changed"):
            list(device.Capture(self.clip))
        self.cap.release.assert_called_once()

    def test_missing_output_is_reported(self):
        self.writer.release.side_effect = None
        with self.assertRaisesRegex(OSError, "missing or empty"):
            with device.Capture(record_dir=self.out) as cam:
                cam.read()
        self.cap.release.assert_called_once()

    def test_reader_failure(self):
        self.cap.read.side_effect = FakeOpenCVError()
        with self.assertRaisesRegex(RuntimeError, "OpenCV failed"):
            device.Capture().read()
        self.cap.release.assert_called_once()


if __name__ == "__main__":
    unittest.main()
