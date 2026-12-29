"""Camera model and bird selection with synthetic model metadata and video frames."""
import csv
from hashlib import sha256
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from threading import Event
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

if __package__:
    from . import station, perception
    from .model_catalog import Selection
    from .test_station import FakeCapture
else:
    import station, perception
    from model_catalog import Selection
    from test_station import FakeCapture


class CameraModelTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name).resolve()
        self.path = self.folder / "=raptors.pt"
        self.path.write_bytes(b"synthetic weights")
        digest = sha256(self.path.read_bytes()).hexdigest()
        self.choice = Selection(self.path, digest, "segment", 1, "golden_eagle")
        self.opts = station.Settings(0, self.path, selection=self.choice,
                                     output=self.folder / "obs", minimum=42.)
        self.frame = np.zeros((96, 192, 3), dtype=np.uint8)
        self.detector = Mock(task="segment", names={0:"bird", 1:"golden_eagle", 2:"hawk"},
                             predictor=None)
        # The wrong class has a higher confidence. A backend might ignore classes=.
        boxes = SimpleNamespace(xyxy=np.array([[12,15,60,78],[71,16,128,82]]),
                                id=np.array([17, 18]), cls=np.array([2, 1]),
                                conf=np.array([.99, .90]))
        self.detector.track.return_value = [SimpleNamespace(boxes=boxes)]

    def test_selected_segment_class_passed_to_tracker_and_observer_log(self):
        camera = FakeCapture([self.frame], self.opts.output)
        with patch.object(station, "Capture", return_value=camera), \
             patch.object(perception, "_load_models", return_value=(self.detector, None)):
            count = station.process_stream(self.opts, Event(), Event(), Mock())
        self.assertEqual(count, 1)
        self.assertEqual(self.detector.track.call_args.kwargs["classes"], [1])
        with (self.opts.output / "observations.csv").open(newline="", encoding="utf-8") as file:
            row, = csv.DictReader(file)
        self.assertEqual(row["track_id"], "18")
        self.assertEqual(row["count"], "1")
        self.assertEqual(row["detector_model"], "'=raptors.pt")
        self.assertEqual(row["detector_sha256"], self.choice.digest)
        self.assertEqual(row["detector_label"], "golden_eagle")
        self.assertEqual(row["detector_class_id"], "1")
        self.assertEqual(row["species_suggestion"], "unknown")
        self.assertEqual(row["range_m"], "")
        self.assertEqual(row["user_minimum_m"], "42.0")

    def test_changed_file_stops_before_execution_and_capture(self):
        self.path.write_bytes(b"changed")
        with patch.object(station, "Capture") as capture, \
             patch.object(perception, "_load_models") as loader:
            with self.assertRaises(ValueError):
                station.process_stream(self.opts, Event(), Event(), Mock())
            capture.assert_not_called()
            loader.assert_not_called()

    def test_changed_map_stops_before_capture(self):
        self.detector.names[1] = "kestrel"
        with patch.object(station, "Capture") as capture, \
             patch.object(perception, "_load_models", return_value=(self.detector, None)):
            with self.assertRaises(ValueError):
                station.process_stream(self.opts, Event(), Event(), Mock())
            capture.assert_not_called()
            self.detector.track.assert_not_called()

    def test_profile_roundtrip_and_conflicting_selection(self):
        profile = self.folder / "camera.json"
        station.save_profile(profile, self.opts)
        loaded = station.read_profile(profile)
        self.assertEqual(loaded.selection, self.choice)
        self.assertEqual(loaded.minimum, self.opts.minimum)
        self.assertIsNone(loaded.output)
        data = json.loads(profile.read_text(encoding="utf-8"))
        data["detector"] = str(self.folder / "different.pt")
        profile.write_text(json.dumps(data), encoding="utf-8")
        with self.assertRaises(ValueError):
            station.read_profile(profile)

    def test_formula_like_text(self):
        for label in (" +raptor", "@test", "-1", "=test"):
            self.assertEqual(station.safe_text(label), "'" + label)

    def test_ui_routes_picker_selection_to_worker_and_disables_controls(self):
        # Exercise the station callbacks without requiring a window server.
        class Variable:
            def __init__(self, value=""):
                self.value = value
            def get(self):
                return self.value
            def set(self, value):
                self.value = value

        buttons = {}
        def button(parent, *, text, command, **kwargs):
            widget = buttons[text] = Mock(command=command)
            return widget

        tk = Mock(StringVar=Variable, BooleanVar=Variable)
        tk.ttk.Button.side_effect = button
        picker_api = Mock()
        picker = picker_api.ModelPicker.return_value
        picker.selection.return_value = self.choice
        modules = {"tkinter": tk, "PIL.ImageTk": Mock(),
                   (station.__package__ + "." if station.__package__ else "") + "model_picker": picker_api}
        with patch.dict(sys.modules, modules), patch.object(station.threading, "Thread") as thread:
            station.start_ui()
            loading = picker_api.ModelPicker.call_args.kwargs["on_busy"]
            start = buttons["Start observation"]
            loading(True)
            start.command()
            thread.assert_not_called()
            for name in ("Start observation", "New track", "Stop"):
                buttons[name].configure.assert_called_with(state="disabled")
            loading(False)
            start.configure.assert_called_with(state="normal")
            start.command()
            opts, = thread.call_args.kwargs["args"]
            self.assertEqual(opts.selection, self.choice)
            self.assertEqual(opts.detector, self.choice.path)
            self.assertIsNone(opts.minimum)
            self.assertIsNone(opts.output)
            picker.set_enabled.assert_called_with(False)
            thread.return_value.start.assert_called_once()


if __name__ == "__main__":
    unittest.main()
