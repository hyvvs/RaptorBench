"""One local OpenCV camera or recorded file, with optional unannotated recording.

    with Capture(source=0, record_dir="new_session") as camera:
        for frame in camera:
            process(frame.bgr, frame.time_s)

The AVI is MJPEG at a nominal frame rate, without audio. Use timestamps.csv for
elapsed time. capture_s is the host's monotonic clock immediately after read(),
not sensor exposure time. This interface cannot synchronize a stereo pair.
"""

from contextlib import ExitStack
import csv
from dataclasses import dataclass
import math
from pathlib import Path
import time
from typing import Any


@dataclass(frozen=True, eq=False)
class Frame:
    index: int
    bgr: Any
    time_s: float
    capture_s: float


class Capture:
    """Single-use source. Use as a context manager or close it in a finally block.

    Pass an integer for a camera or a path to a local video. Camera width and
    height are requests. The actual values are updated from the first frame.
    """

    def __init__(self, source=0, record_dir=None, width=None, height=None):
        self.is_live = type(source) is int
        if self.is_live:
            if source < 0:
                raise ValueError("Choose a nonnegative camera index.")
            self.source = source
        elif isinstance(source, (Path, str)):
            path = Path(source).expanduser()
            if not path.is_file():
                raise ValueError("Choose an existing local video file.")
            self.source = str(path.resolve())
        else:
            raise ValueError("Use an integer camera index or local video path.")
        if any(s is not None and (type(s) is not int or s <= 0) for s in (width, height)):
            raise ValueError("Image dimensions must be positive integers.")
        self._requested = width, height
        self.width = self.height = 0
        self.fps = 0.0
        self.fps_assumed = False
        self.record_dir = Path(record_dir).expanduser() if record_dir is not None else None
        self._cleanup = ExitStack()
        self._cap = self._writer = None
        self._index = 0
        self._start = None
        self._closed = self._eof = False

    def open(self):
        if self._closed:
            raise RuntimeError("Capture closed. Start a new session.")
        if self._cap is not None:
            return self
        try:
            import cv2
        except ImportError as exc:
            raise RuntimeError("Camera support needs the opencv-python package.") from exc
        self._cv = cv2
        try:
            self._cap = cv2.VideoCapture(self.source)
            self._cleanup.callback(self._cap.release)
            if not self._cap.isOpened():
                if self.is_live:
                    raise RuntimeError("Cannot open camera. Check its index, permissions and other camera apps.")
                raise RuntimeError("Cannot open video. Check its file format and codec.")
            props = (cv2.CAP_PROP_FRAME_WIDTH, cv2.CAP_PROP_FRAME_HEIGHT)
            if self.is_live:
                # Prefer MJPG on a full-width stereo stream. Verify actual size on read.
                if self._requested[0] is not None and hasattr(cv2, "CAP_PROP_FOURCC"):
                    self._cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
                for prop, requested in zip(props, self._requested):
                    if requested is not None:
                        self._cap.set(prop, requested)
            sizes = [self._cap.get(prop) for prop in props]
            self.width, self.height = (int(s) if math.isfinite(s) and s > 0 else 0 for s in sizes)
            self.fps = float(self._cap.get(cv2.CAP_PROP_FPS))
            if not math.isfinite(self.fps) or self.fps <= 0:
                if not self.is_live:
                    raise ValueError("Video has no usable frame rate. Re-encode at a constant frame rate.")
                self.fps, self.fps_assumed = 30.0, True
            if self.record_dir is not None:
                self.record_dir.mkdir(parents=True, exist_ok=False)
        except cv2.error as exc:
            self.close()
            raise RuntimeError("OpenCV failed to initialize the camera or file.") from exc
        except BaseException:
            self.close()
            raise
        return self

    def _start_recording(self):
        if self.width % 2 or self.height % 2:
            raise ValueError("MJPEG recording needs even frame dimensions to avoid cropping.")
        path = self.record_dir / "capture.avi"
        self._writer = self._cv.VideoWriter(
            str(path), self._cv.VideoWriter_fourcc(*"MJPG"), self.fps, (self.width, self.height)
        )
        self._cleanup.callback(self._writer.release)
        if not self._writer.isOpened():
            raise RuntimeError("Could not start MJPEG recording. Check codec support and disk space.")
        log = self._cleanup.enter_context(
            (self.record_dir / "timestamps.csv").open("x", encoding="utf-8", newline="")
        )
        self._csv = csv.writer(log)
        self._csv.writerow(["frame", "time_s", "capture_s", "width", "height", "nominal_fps", "fps_assumed"])

    def read(self) -> Frame | None:
        """Read a BGR frame. A completed file returns None. Camera loss raises."""
        if self._eof:
            return None
        self.open()
        try:
            ok, image = self._cap.read()
            now = time.monotonic()
            if not ok or image is None:
                if self.is_live:
                    raise RuntimeError("Camera stopped delivering frames. Check its connection.")
                if not self._index:
                    raise RuntimeError("No frames decoded. Check the video file and codec.")
                self._eof = True
                self.close()
                return None
            if len(image.shape) != 3 or image.shape[2] != 3 or min(image.shape[:2]) <= 0:
                raise ValueError("Expected a nonempty three-channel BGR image.")
            h, w = image.shape[:2]
            if self._index and (w, h) != (self.width, self.height):
                raise RuntimeError("Frame dimensions changed. Start a new session.")
            self.width, self.height = w, h
            if self._start is None:
                self._start = now
            elapsed = now - self._start if self.is_live else self._index / self.fps
            frame = Frame(self._index, image, elapsed, now)
            if self.record_dir is not None:
                if self._writer is None:
                    self._start_recording()
                # Write before the caller can draw overlays or modify the image.
                self._writer.write(image)
                self._csv.writerow([frame.index, elapsed, now, w, h, self.fps, int(self.fps_assumed)])
            self._index += 1
            return frame
        except self._cv.error as exc:
            self.close()
            raise RuntimeError("OpenCV failed to read or record a frame.") from exc
        except BaseException:
            self.close()
            raise

    def __iter__(self):
        while (frame := self.read()) is not None:
            yield frame

    def close(self):
        if self._closed:
            return
        self._closed = True
        self._cleanup.close()
        if self._writer is not None and self._index:
            path = self.record_dir / "capture.avi"
            if not path.is_file() or path.stat().st_size == 0:
                raise OSError("The recording is missing or empty. Check disk space and MJPEG support.")

    def __enter__(self):
        return self.open()

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()
