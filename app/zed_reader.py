"""Read-only ZED samples for a stationary observation bench.

Pass a local .svo/.svo2 file for replay. Explicitly pass None to use a single
ZED 2i on a static stand. The SDK computes depth during playback too. The image
timestamp describes SDK image availability, not sensor exposure or exact delay.
"""

from dataclasses import dataclass
import math
from numbers import Integral
from pathlib import Path
from typing import Any


@dataclass(frozen=True, eq=False)
class ZedSample:
    index: int
    time_s: float
    bgr: Any   # owned H x W x 3 uint8, rectified left
    xyz: Any   # owned H x W x 3 float32, same pixels, +X right, +Y down, +Z forward


def _dependencies():
    try:
        import numpy as np
        import pyzed.sl as sl
    except (ImportError, OSError, ValueError) as exc:
        raise RuntimeError(
            "ZED support needs NumPy, the Stereolabs ZED SDK and its matching "
            "pyzed.sl Python bindings. Check the Python, CUDA and SDK versions."
        ) from exc
    return np, sl


class ZedSource:
    """Single-use context manager. No automatic fallback to another input."""

    def __init__(self, path):
        self._file = None
        if path is not None:
            if not isinstance(path, (str, Path)):
                raise ValueError("Select a local SVO or SVO2 file.")
            item = Path(path).expanduser()
            if item.suffix.lower() not in (".svo", ".svo2") or not item.is_file():
                raise ValueError("Choose an existing local .svo or .svo2 recording.")
            self._file = item.resolve()
        self._camera = None
        self._opened = self._done = False
        self._start_ns = self._last_ns = self._shape = None
        self._index = 0

    def _check(self, status, action):
        if status != self._sl.ERROR_CODE.SUCCESS:
            raise RuntimeError(f"ZED {action} failed ({status}).")

    def __enter__(self):
        if self._opened:
            raise RuntimeError("Start a new ZedSource for each recording or session.")
        self._opened = True
        self._np, self._sl = _dependencies()
        sl = self._sl
        try:
            init = sl.InitParameters()
            init.coordinate_units = sl.UNIT.METER
            init.coordinate_system = sl.COORDINATE_SYSTEM.IMAGE
            init.depth_mode = sl.DEPTH_MODE.NEURAL
            # Disable temporal smoothing to avoid carrying depth across moving objects.
            init.depth_stabilization = 0
            if self._file is not None:
                init.set_from_svo_file(str(self._file))
                init.svo_real_time_mode = False
            else:
                devices = [d for d in sl.Camera.get_device_list() if d.camera_model == sl.MODEL.ZED2i]
                if len(devices) != 1:
                    raise RuntimeError("Connect exactly one ZED 2i for a stationary bench session.")
                serial = devices[0].serial_number
                init.set_from_serial_number(serial)

            self._runtime = sl.RuntimeParameters()
            self._runtime.enable_depth = True
            self._runtime.enable_fill_mode = False
            self._runtime.measure3D_reference_frame = sl.REFERENCE_FRAME.CAMERA
            self._camera = sl.Camera()
            self._check(self._camera.open(init), "open")
            if self._file is not None:
                if self._camera.get_svo_number_of_frames() <= 0:
                    raise RuntimeError("The SDK did not open a non-empty SVO recording.")
            else:
                info = self._camera.get_camera_information()
                if info.camera_model != sl.MODEL.ZED2i or info.serial_number != serial:
                    raise RuntimeError("Unexpected ZED model or serial. Verify the bench connection.")
            return self
        except BaseException as exc:
            self.close()
            if isinstance(exc, Exception) and not isinstance(exc, RuntimeError):
                raise RuntimeError(f"ZED initialization failed. Check SDK compatibility. {exc}") from exc
            raise

    def __iter__(self):
        return self

    def _sample(self):
        sl, np, cam = self._sl, self._np, self._camera
        status = cam.grab(self._runtime)
        if self._file is not None and status == sl.ERROR_CODE.END_OF_SVOFILE_REACHED:
            if self._index == 0:
                raise RuntimeError("No readable frames in the SVO recording.")
            return None
        self._check(status, "grab")
        stamp = cam.get_timestamp(sl.TIME_REFERENCE.IMAGE).get_nanoseconds()
        if not isinstance(stamp, Integral) or isinstance(stamp, bool) or stamp <= 0:
            raise RuntimeError("Missing or invalid ZED IMAGE timestamp.")
        stamp = int(stamp)
        if self._last_ns is not None and stamp <= self._last_ns:
            raise RuntimeError("Repeated or out-of-order ZED IMAGE timestamp.")
        if self._start_ns is None:
            self._start_ns = stamp
        elapsed = (stamp - self._start_ns) / 1e9
        if not math.isfinite(elapsed) or (self._index and elapsed <= self._last_elapsed):
            raise RuntimeError("Invalid relative ZED time.")

        # New Mats prevent accidental reuse after a failed transfer. Both retrieves
        # must succeed after one grab, at the same native resolution, on the CPU.
        image, points = sl.Mat(), sl.Mat()
        self._check(cam.retrieve_image(image, sl.VIEW.LEFT, sl.MEM.CPU), "left image retrieval")
        self._check(cam.retrieve_measure(points, sl.MEASURE.XYZ, sl.MEM.CPU), "XYZ retrieval")
        pixels, coords = image.get_data(), points.get_data()
        if (not isinstance(pixels, np.ndarray) or pixels.dtype != np.uint8
                or pixels.ndim != 3 or pixels.shape[2] != 4 or min(pixels.shape[:2]) == 0):
            raise RuntimeError("Expected a non-empty rectified BGRA image from the ZED SDK.")
        hw = pixels.shape[:2]
        if (not isinstance(coords, np.ndarray) or coords.dtype.kind != "f" or coords.ndim != 3
                or coords.shape[:2] != hw or coords.shape[2] not in (3, 4)):
            raise RuntimeError("ZED XYZ and image pixels are not aligned in shape or format.")
        if self._shape is not None and hw != self._shape:
            raise RuntimeError("ZED image dimensions changed during the session.")
        # SDK data can alias native buffers. Preserve invalid depth markers for
        # downstream rejection and return owned arrays safe after the next grab.
        sample = ZedSample(self._index, elapsed, pixels[:, :, :3].copy(order="C"),
                           coords[:, :, :3].astype(np.float32, order="C", copy=True))
        self._shape, self._last_ns, self._last_elapsed = hw, stamp, elapsed
        self._index += 1
        return sample

    def __next__(self):
        if self._done:
            raise StopIteration
        if self._camera is None:
            raise RuntimeError("Open the ZedSource in a with block before reading.")
        try:
            sample = self._sample()
        except Exception as exc:
            self._done = True
            if isinstance(exc, RuntimeError):
                raise
            raise RuntimeError(f"ZED read failed at frame {self._index}. {exc}") from exc
        if sample is None:
            self._done = True
            raise StopIteration
        return sample

    def close(self):
        cam, self._camera = self._camera, None
        self._done = True
        if cam is not None:
            cam.close()

    def __exit__(self, *exc_info):
        self.close()
