"""Simulated SDK contracts. These tests do not require a ZED camera or GPU."""

from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace as Obj
import unittest
from unittest.mock import Mock, patch

import numpy as np

if __package__:
    from . import zed_reader as zr
else:
    import zed_reader as zr


class Mat:
    data = None

    def get_data(self):
        return self.data


class ZedReaderTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.file = Path(tmp.name) / "station.svo2"
        self.file.touch()
        self.camera = cam = Mock()
        self.init, self.runtime = Mock(), Mock()
        self.device = Obj(camera_model="2i", serial_number=123)
        sdk = Obj(Camera=Mock(return_value=cam), MODEL=Obj(ZED2i="2i"), Mat=Mat,
                  InitParameters=Mock(return_value=self.init), RuntimeParameters=Mock(return_value=self.runtime),
                  UNIT=Obj(METER="m"), COORDINATE_SYSTEM=Obj(IMAGE="image"), DEPTH_MODE=Obj(NEURAL="neural"),
                  REFERENCE_FRAME=Obj(CAMERA="camera"), VIEW=Obj(LEFT="left"), MEM=Obj(CPU="cpu"),
                  MEASURE=Obj(XYZ="xyz"), ERROR_CODE=Obj(SUCCESS="ok", END_OF_SVOFILE_REACHED="end"),
                  TIME_REFERENCE=Obj(IMAGE="frame"))
        self.sdk = sdk
        sdk.Camera.get_device_list.return_value = [self.device]
        cam.open.return_value = "ok"
        cam.get_camera_information.return_value = self.device
        cam.get_svo_number_of_frames.return_value = 2
        cam.grab.side_effect = ["ok", "ok", "end"]
        # Subtract integer timestamps before converting to seconds.
        self.ns = 1_780_000_000_000_000_000
        cam.get_timestamp.return_value.get_nanoseconds.side_effect = [self.ns, self.ns + 33_333_333]
        self.pixels = np.full((2, 5, 4), [2, 5, 7, 255], dtype=np.uint8)
        self.points = np.full((2, 5, 4), [1, -2, 5, 0], dtype=np.float32)
        self.points[1, 0, 2] = np.nan

        def retrieve_image(mat, view, memory):
            self.assertEqual((view, memory), ("left", "cpu"))
            mat.data = self.pixels
            return "ok"

        def retrieve_measure(mat, measure, memory):
            self.assertEqual((measure, memory), ("xyz", "cpu"))
            mat.data = self.points
            return "ok"

        cam.retrieve_image.side_effect = retrieve_image
        cam.retrieve_measure.side_effect = retrieve_measure
        fake = patch.object(zr, "_dependencies", return_value=(np, sdk))
        self.dependencies = fake.start()
        self.addCleanup(fake.stop)

    def test_svo_headers_units_timestamp_alignment_and_owned_arrays(self):
        with zr.ZedSource(self.file) as source:
            first = next(source)
            self.pixels[:] = 0
            self.points[:] = 0
            second = next(source)
            self.assertEqual(list(source), [])
            self.assertEqual(list(source), [])
        self.init.set_from_svo_file.assert_called_once_with(str(self.file.resolve()))
        self.sdk.Camera.get_device_list.assert_not_called()
        self.assertIs(self.init.svo_real_time_mode, False)
        self.assertEqual(self.init.coordinate_system, "image")
        self.assertEqual(self.init.coordinate_units, "m")
        self.assertEqual(self.runtime.measure3D_reference_frame, "camera")
        self.assertIs(self.runtime.enable_fill_mode, False)
        self.assertEqual((first.index, first.time_s), (0, 0.0))
        self.assertEqual((second.index, second.time_s), (1, 0.033333333))
        self.camera.get_timestamp.assert_called_with("frame")
        self.assertEqual(first.bgr.shape, (2, 5, 3))
        self.assertEqual(first.xyz.shape, (2, 5, 3))
        self.assertTrue(first.bgr.flags.c_contiguous and first.xyz.flags.c_contiguous)
        np.testing.assert_array_equal(first.bgr[0, 0], [2, 5, 7])
        np.testing.assert_array_equal(first.xyz[0, 0], [1, -2, 5])
        self.assertTrue(np.isnan(first.xyz[1, 0, 2]))
        self.assertEqual(second.xyz.max(), 0)
        self.camera.close.assert_called_once()

    def test_explicit_live_stand_never_reads_file(self):
        with zr.ZedSource(None) as source:
            self.assertEqual(next(source).index, 0)
        self.init.set_from_serial_number.assert_called_once_with(123)
        self.init.set_from_svo_file.assert_not_called()
        self.camera.close.assert_called_once()

    def test_reject_ambiguous_live_selection(self):
        for devices in ([], [Obj(camera_model="other")], [self.device, self.device]):
            self.sdk.Camera.get_device_list.return_value = devices
            with self.assertRaisesRegex(RuntimeError, "exactly one"), zr.ZedSource(None):
                pass
        self.camera.open.assert_not_called()

    def test_live_eof_is_camera_error(self):
        self.camera.grab.side_effect = ["end"]
        with self.assertRaisesRegex(RuntimeError, "grab"), zr.ZedSource(None) as source:
            next(source)

    def test_invalid_file_before_any_sdk_access(self):
        for path in (0, "", self.file.parent, self.file.with_suffix(".svo"), Path(__file__)):
            with self.assertRaises(ValueError):
                zr.ZedSource(path)
        self.dependencies.assert_not_called()

    def test_open_error_no_fallback_to_live(self):
        self.camera.open.return_value = "unsupported"
        with self.assertRaisesRegex(RuntimeError, "unsupported"), zr.ZedSource(self.file):
            pass
        self.camera.open.assert_called_once()
        self.sdk.Camera.get_device_list.assert_not_called()
        self.camera.close.assert_called_once()

    def test_sdk_reported_non_svo_input(self):
        self.camera.get_svo_number_of_frames.return_value = -1
        with self.assertRaisesRegex(RuntimeError, "non-empty"), zr.ZedSource(self.file):
            pass
        self.camera.grab.assert_not_called()
        self.camera.close.assert_called_once()

    def test_duplicate_backwards_and_missing_time(self):
        for second in (self.ns, self.ns-1, float("nan"), 0):
            self.camera.grab.side_effect = ["ok", "ok"]
            self.camera.get_timestamp.return_value.get_nanoseconds.side_effect = [self.ns, second]
            with zr.ZedSource(self.file) as source:
                next(source)
                with self.assertRaisesRegex(RuntimeError, "timestamp"):
                    next(source)
                self.assertEqual(list(source), [])

    def test_corrupt_second_frame_not_reused(self):
        with zr.ZedSource(self.file) as source:
            next(source)
            self.camera.retrieve_measure.side_effect = ["failed"]
            with self.assertRaisesRegex(RuntimeError, "XYZ retrieval"):
                next(source)
            self.assertEqual(list(source), [])

    def test_misaligned_data(self):
        self.points = self.points[:, :-1]
        with self.assertRaisesRegex(RuntimeError, "aligned"), zr.ZedSource(self.file) as source:
            next(source)

    def test_missing_bindings(self):
        # Restore the original dependency loader for this test only.
        self.dependencies.side_effect = _original_dependencies
        with patch.dict(sys.modules, {"pyzed": None, "pyzed.sl": None}):
            with self.assertRaisesRegex(RuntimeError, "pyzed.sl"), zr.ZedSource(self.file):
                pass


_original_dependencies = zr._dependencies
if __name__ == "__main__":
    unittest.main()
