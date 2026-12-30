"""One-way stereo bird measurements and field recording. No flight interface.

The physical mount must be fixed with the *rectified* optical axis forward,
image right along body right, and image down along body down. Coordinates
are relative to the midpoint of the two lenses in that FRD basis. They are
estimates of a visible feature, not a bird's centre of mass or wind-relative
velocity. Capture timestamps mark host read completion, not exposure. Camera
buffering, synchronization, boresight, baseline and range need separate tests.

Use only a trusted local model and explicitly verify that the chosen class
represents birds. Neither a label string nor its fingerprint proves this.
"""
from __future__ import annotations

import csv
from dataclasses import astuple, dataclass, replace
from datetime import datetime, timezone
from hashlib import sha256
import json
import math
from pathlib import Path
import tempfile
import threading
import time
from uuid import uuid4

if __package__:
    from . import station, field_recorder, stereo, survey_pace, identity_guard
else:
    import station, field_recorder, stereo, survey_pace, identity_guard


MAX_AGE = .35
_COLUMNS = ("frame", "capture_s", "generation", "state", "segment", "track_id",
            "forward_m", "right_m", "down_m", "range_m", "near_m", "far_m", "reason")


@dataclass(frozen=True)
class Sample:
    frame: int
    capture_s: float
    state: str
    generation: int
    digest: str
    class_id: int
    label: str
    identity: tuple[int, int] | None = None
    ray_frd: tuple[float, float, float] | None = None
    xyz_frd: tuple[float, float, float] | None = None
    range_m: float | None = None
    near_m: float | None = None
    far_m: float | None = None
    confidence: float | None = None
    reason: str = ""
    encounter: int | None = None  # short-lived appearance evidence only


def load(path):
    """Read camera-station settings without executing weights or opening a camera."""
    cfg = station.read_profile(path)
    survey_pace.validate_profile(cfg)
    return cfg


def _finite(value):
    return type(value) in (float, int) and math.isfinite(value)


def measure(cfg, rig, row, capture_s, generation):
    """Interpret one station measurement. Low-quality frames carry no 3D geometry."""
    selected = cfg.selection
    if (row["detector_sha256"] != selected.digest or
            row["detector_class_id"] != selected.class_id or
            row["detector_label"] != station.safe_text(selected.label)):
        raise ValueError("Detector or selected bird class changed during recording.")
    if (not _finite(capture_s) or capture_s < 0 or
            type(row["frame"]) is not int or row["frame"] < 0):
        raise ValueError("Invalid live frame index or time.")
    sample = Sample(row["frame"], capture_s, "uncertain", generation, selected.digest,
                    selected.class_id, selected.label)
    state = row["state"]
    if state in ("searching", "lost", "ambiguous"):
        return replace(sample, state=state, reason="Image track " + state + ".")
    if state != "tracking":
        raise ValueError("Expected a live bird detector.")
    seg, track = row["segment"], row["track_id"]
    if (row["count"] != 1 or type(seg) is not int or seg <= 0 or
            type(track) is not int or track < 0):
        return replace(sample, state="ambiguous", reason="No unique image track.")
    fields = ("detection_score", "x1", "y1", "x2", "y2", "range_m", "near_m",
              "far_m", "disparity_px", "stereo_matches", "stereo_score")
    if not all(_finite(row[k]) for k in fields):
        return replace(sample, reason="No complete stereo measurement.")
    score, x1, y1, x2, y2, distance, near, far, disparity, matches, corr = (row[k] for k in fields)
    if not (.8 <= score <= 1 and .90 <= corr <= 1 and
            type(matches) is int and 5 <= matches <= 9):
        return replace(sample, reason="Detection or stereo match too weak.")
    if not (0 < x1 < x2 < rig.width and 0 < y1 < y2 < rig.height and
            rig.min_disparity_px <= disparity <= rig.max_disparity_px and
            disparity > max(.5, rig.error_px)):
        return replace(sample, reason="Clipped image or invalid disparity.")
    if not (0 < near <= distance <= far and
            far-near <= min(.20*distance, cfg.desired-cfg.minimum)):
        return replace(sample, reason="Stereo interval too wide or invalid.")
    # Station boxes use pixel boundaries in the left rectified image. Shift
    # their centre half a disparity left to obtain the stereo midpoint ray.
    u = (x1 + x2 - disparity - rig.width) / 2.
    v = (y1 + y2 - rig.height) / 2.
    length = math.hypot(rig.focal_px, u, v)
    ray = (rig.focal_px / length, u / length, v / length)
    xyz = tuple(axis * distance for axis in ray)
    # Keep a close observation visible. Dropping it would hide a minimum crossing.
    return replace(sample, state="tracking", identity=(seg, track), ray_frd=ray, xyz_frd=xyz,
                   range_m=distance, near_m=near, far_m=far, confidence=score,
                   reason="At or inside minimum." if near <= cfg.minimum else "")


class BirdStream:
    """Single-use worker. snapshot() returns one immutable sample or raises ValueError.

    Compare both generation and identity before associating observations.
    A generation change marks a discontinuity even when a consumer missed it.
    A measured minimum crossing ends this stream and survives between polls.
    Recording is archived using the camera station's native video and logs.
    """
    def __init__(self, cfg, parent, *, trusted=False):
        if trusted is not True:
            raise ValueError("Confirm the model is trusted and the selected label is a bird.")
        field_recorder.validate(cfg, parent)
        survey_pace.validate_profile(cfg)
        # Bind station rectification and the ray calculation to the same bytes,
        # even if someone changes the original calibration after this review.
        with Path(cfg.calibration).open("rb") as file:
            self._calibration = file.read(128001)
        if len(self._calibration) > 128000:
            raise ValueError("Unexpected calibration file size.")
        data = json.loads(self._calibration.decode("utf-8"))
        if not isinstance(data, dict):
            raise ValueError("Invalid stereo calibration.")
        self.rig = stereo.Rig(**(data["rig"] if "format" in data else data))
        self.cfg = cfg
        self.folder = Path(parent).expanduser().resolve() / ("survey_camera_" + uuid4().hex)
        self._stop = threading.Event()
        self._reset = threading.Event()
        self.done = threading.Event()
        self._lock = threading.Lock()
        self._thread = None
        self._error = ""
        self._latest = None

    @property
    def error(self):
        with self._lock:
            return self._error

    def start(self):
        with self._lock:
            if self._thread is not None or self._stop.is_set():
                raise ValueError("Open a new bird recording session.")
            self._thread = threading.Thread(target=self._run, name="Bird stereo recorder", daemon=True)
            self._thread.start()

    def close(self):
        self._stop.set()
        with self._lock:
            worker = self._thread
        if worker is None:
            self.done.set()
        elif worker is not threading.current_thread():
            worker.join(timeout=2.)

    def snapshot(self, now=None):
        with self._lock:
            if self._error:
                raise ValueError(self._error)
            if self._stop.is_set() or self.done.is_set():
                raise ValueError("Bird camera is closed.")
            sample = self._latest
        if sample is None:
            raise ValueError("Waiting for the first live bird camera frame.")
        if now is None:
            now = time.monotonic()
        if not _finite(now) or not 0 <= now-sample.capture_s <= MAX_AGE:
            raise ValueError("Bird camera frame is stale or the clock changed.")
        return sample

    def _record(self, calibration):
        index = field_recorder.Sightings(self.folder / "sightings.csv")
        started = datetime.now(timezone.utc)
        stream = writer = associations = evidence = None
        guard = identity_guard.Guard()
        previous = None
        reason = "error"

        def capture(capture_s, width, height, row, left):
            nonlocal stream, writer, previous, associations, evidence
            if (width, height) != (self.rig.width, self.rig.height):
                raise ValueError("Stereo resolution changed.")
            sample = measure(self.cfg, self.rig, row, capture_s,
                             previous.generation if previous else 0)
            if previous and (sample.frame <= previous.frame or capture_s <= previous.capture_s):
                raise ValueError("Camera frame or clock failed to advance.")
            # Latch before logging. A subsequent frame or a slow archive must
            # never conceal a measured minimum crossing between reader polls.
            close = sample.near_m is not None and sample.near_m <= self.cfg.minimum
            if close:
                with self._lock:
                    self._error = "Bird at or inside the configured minimum distance."
            gap = previous and (capture_s-previous.capture_s > MAX_AGE or
                                sample.frame != previous.frame+1)
            age = time.monotonic() - capture_s
            if not 0 <= age <= MAX_AGE or gap:
                sample = Sample(sample.frame, capture_s, "uncertain", sample.generation,
                                sample.digest, sample.class_id, sample.label,
                                reason="Camera timing discontinuity.")
            # Never predict forward during an outage. Even a visually compatible
            # reacquisition still starts a fresh segment of stereo motion history.
            if sample.identity is not None and not close:
                check = guard.check(capture_s, sample.identity, left,
                                    tuple(row[k] for k in ("x1","y1","x2","y2")))
                if check.encounter is not None:
                    sample = replace(sample, encounter=check.encounter)
                else:
                    sample = Sample(sample.frame, capture_s, "ambiguous", sample.generation,
                                    sample.digest, sample.class_id, sample.label,
                                    reason="Image continuity withheld. " + check.decision)
            else:
                check = guard.check(capture_s)
                if close:
                    check = identity_guard.Evidence("minimum_crossing")
            if (sample.state in ("lost", "ambiguous") or gap or age > MAX_AGE or age < 0 or
                    (previous and previous.identity and previous.identity != sample.identity)):
                sample = replace(sample, generation=sample.generation+1)
            if sample.state in ("lost", "ambiguous") or gap or not 0 <= age <= MAX_AGE:
                self._reset.set()
            # Preserve raw detections separately in observations.csv. End a
            # 3D sighting whenever the current measurement becomes ambiguous.
            index.observe(row | {"state":sample.state})
            if stream is None:
                stream = (self.folder / "stereo_positions.csv").open("x", encoding="utf-8", newline="")
                writer = csv.writer(stream)
                writer.writerow(_COLUMNS)
                associations = (self.folder / "association.csv").open("x", encoding="utf-8", newline="")
                evidence = csv.writer(associations)
                evidence.writerow(identity_guard.FIELDS)
            evidence.writerow((sample.frame, capture_s, sample.generation, row["segment"],
                               row.get("track_id"), sample.state, *astuple(check)))
            writer.writerow((sample.frame, capture_s, sample.generation, sample.state,
                             *(sample.identity or (None, None)), *(sample.xyz_frd or (None,)*3),
                             sample.range_m, sample.near_m, sample.far_m, sample.reason))
            # A separate camera reader pairs the rows using the frame index.
            # Publish the position last so its appearance decision is visible.
            associations.flush()
            stream.flush()
            if close:
                raise ValueError(self.error)
            previous = sample
            with self._lock:
                if not self._stop.is_set():
                    self._latest = sample

        try:
            station.process_stream(replace(self.cfg, calibration=calibration, output=self.folder),
                                   self._stop, self._reset, lambda *_: None, live_sample=station.PixelReceiver(capture))
            if not self._stop.is_set():
                raise ValueError("Live camera stopped delivering observations.")
            reason = "stopped"
        finally:
            if self.folder.is_dir():
                try:
                    if stream is not None:
                        stream.close()
                finally:
                    try:
                        if associations is not None:
                            associations.close()
                    finally:
                        index.close(reason)
                # Detector boxes refer to rectified pixels, whereas capture.avi
                # contains both raw eyes. Preserve the matching calibration.
                with (self.folder / "stereo.json").open("xb") as file:
                    file.write(self._calibration)
                sel = self.cfg.selection
                info = dict(format="RaptorBench/bird-stream-v1", end_reason=reason,
                            started_utc=started.isoformat(), ended_utc=datetime.now(timezone.utc).isoformat(),
                            camera=self.cfg.source, detector_sha256=sel.digest,
                            label=sel.label, class_id=sel.class_id, minimum_m=self.cfg.minimum,
                            desired_m=self.cfg.desired, sightings=index.count,
                            calibration_sha256=sha256(self._calibration).hexdigest(),
                            processed_frames=index.frames, ranged_frames=index.ranged,
                            detections="detections.csv holds passive boxes for the selected class.",
                            association="association.csv holds short visual matches only.",
                            association_memory_s=identity_guard.MEMORY_S,
                            coordinates="Forward, right, down in metres from the stereo midpoint.",
                            timing="capture_s is monotonic host time after camera read, before inference.")
                with (self.folder / "manifest.json").open("x", encoding="utf-8") as file:
                    json.dump(info, file, allow_nan=False, indent=2)

    def _run(self):
        try:
            with tempfile.TemporaryDirectory(prefix="raptor-camera-") as work:
                path = Path(work) / "stereo.json"
                path.write_bytes(self._calibration)
                self._record(path)
        except Exception as exc:
            with self._lock:
                self._error = f"Bird camera stopped. {exc}"
        finally:
            self.done.set()
