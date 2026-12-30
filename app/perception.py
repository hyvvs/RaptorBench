"""One local BGR image stream. Estimates are for annotation and human review.

Use Analyzer() for preview or Analyzer(detector="bird.pt", classifier="species.pt")
with trusted local Ultralytics weights. Each process(frame, time_s) returns an
Observation. A lost or ambiguous identity requires an explicit reset(). Nothing
in this module computes metric range, detects obstacles or drives an aircraft.
"""
from collections import deque
from dataclasses import dataclass
from math import hypot, isfinite
from pathlib import Path

if __package__:
    from .model_catalog import load_models as _load_models, resolve_label, verify_file, label_map
    from .vision_support import _bird_index, _detections, _crossed, _motion, Votes
else:
    from model_catalog import load_models as _load_models, resolve_label, verify_file, label_map
    from vision_support import _bird_index, _detections, _crossed, _motion, Votes


@dataclass(frozen=True)
class Observation:
    state: str
    track_id: int | None = None
    bbox: tuple[int, int, int, int] | None = None
    confidence: float | None = None
    species: str = "unknown"
    species_score: float | None = None
    vx_px_s: float | None = None
    vy_px_s: float | None = None
    direction: str = "unknown"
    bird_count: int = 0


class Analyzer:
    """Hold one image-track ID. The highest confidence visible bird starts a session."""

    def __init__(self, detector=None, classifier=None, bird_class=None, *, selection=None):
        self._detector = self._classifier = None
        self.class_id = self.label = None
        if selection is not None:
            if bird_class is not None or (detector and Path(detector).expanduser().resolve() != selection.path):
                raise ValueError("Select the bird and its matching model together.")
            verify_file(selection)
            detector = selection.path
        if detector:
            self._detector, self._classifier = _load_models(detector, classifier)
            if self._detector.task not in ("detect", "segment"):
                raise ValueError("Choose a bird detection or segmentation model.")
            if self._classifier is not None and self._classifier.task != "classify":
                raise ValueError("Choose a bird species image classification model.")
            if selection is not None:
                self.class_id = resolve_label(self._detector, selection)
                self.label = selection.label
            else:
                # Legacy programmatic interface. The station always supplies a verified selection.
                self.class_id = _bird_index(self._detector, bird_class)
                self.label = label_map(self._detector).get(self.class_id)
                if self.label is None:
                    raise ValueError("Choose a bird label.")
        elif classifier:
            raise ValueError("Species classification requires a bird detector.")
        self.reset()

    def reset(self):
        """Begin a new observation, clearing all evidence used for the previous bird."""
        self._lock = self._halt = self._shape = None
        self.detections = ()
        self._history = deque(maxlen=64)
        self._previous = {}
        self._votes = Votes(self._classifier)
        self._last_time = float("-inf")
        predictor = getattr(self._detector, "predictor", None)
        for tracker in getattr(predictor, "trackers", ()) or ():
            tracker.reset()

    def _stop(self, reason, count):
        self._halt = Observation(reason, self._lock, bird_count=count)
        return self._halt

    def process(self, frame, time_s):
        # A passive archive of individual selected-class boxes. Clear it even
        # during a latched halt so a stale detection is never reported twice.
        self.detections = ()
        if self._halt is not None:
            # Counts describe the stop frame. No inference resumes without operator review.
            return self._halt
        if not isfinite(time_s) or time_s <= self._last_time:
            raise ValueError("Supply finite, strictly increasing frame timestamps in seconds.")
        if len(frame.shape) != 3 or frame.shape[2] != 3 or min(frame.shape[:2]) < 1:
            raise ValueError("Expected a non-empty three-channel BGR image.")
        previous_time = self._last_time
        self._last_time = time_s
        if self._detector is None:
            return Observation("preview")
        h, w = frame.shape[:2]
        if self._lock is not None and (time_s - previous_time > 1 or (h, w) != self._shape):
            return self._stop("lost", 0)
        self._shape = h, w
        result = self._detector.track(frame, persist=True, tracker="botsort.yaml",
                                      classes=[self.class_id], conf=0.1, verbose=False, save=False)[0]
        birds = _detections(result, self.class_id, w, h)
        self.detections = tuple(birds)
        if self._lock is None:
            candidates = [bird for bird in birds if bird.track is not None]
            if not candidates:
                return Observation("searching", bird_count=len(birds))
            self._lock = max(candidates, key=lambda bird: bird.confidence).track
        selected = [bird for bird in birds if bird.track == self._lock]
        if not selected:
            return self._stop("lost", len(birds))
        bird = selected[0]
        if len(selected) != 1 or any(_crossed(bird, other, self._previous)
                                     for other in birds if other is not bird):
            return self._stop("ambiguous", len(birds))
        if self._history:
            _, old_x, old_y = self._history[-1]
            x, y = bird.centre
            if hypot(x-old_x, y-old_y) > 0.25 * hypot(w, h):
                return self._stop("ambiguous", len(birds))
        vx, vy, direction = _motion(self._history, time_s, bird.centre)
        species, score = self._votes.predict(frame, bird.box, time_s)
        self._previous = {b.track: b for b in birds if b.track is not None}
        return Observation("tracking", self._lock, bird.box, bird.confidence, species, score,
                           vx, vy, direction, len(birds))
