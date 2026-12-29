"""Helpers adapted from Raptor Lab 2 for reviewing stored video."""
from collections import deque
from dataclasses import dataclass
from math import atan2, floor, hypot, isfinite, pi
if __package__:
    from .model_catalog import load_models as _load_models, label_map
else:
    from model_catalog import load_models as _load_models, label_map


@dataclass(frozen=True)
class _Bird:
    track: int | None
    confidence: float
    box: tuple[int, int, int, int]
    mask_index: int = -1

    @property
    def centre(self):
        x1, y1, x2, y2 = self.box
        return (x1 + x2) / 2, (y1 + y2) / 2


def _bird_index(model, specified):
    names = {i: name.casefold() for i, name in label_map(model).items()}
    candidates = [i for i, name in names.items() if name == "bird"]
    if specified is None and len(candidates) == 1:
        return candidates[0]
    if type(specified) is not int or specified not in names:
        raise ValueError("Choose the bird class index from the custom detector's label map.")
    if candidates and specified not in candidates:
        raise ValueError("Selected class does not match the model's bird class.")
    return specified  # The operator must verify custom label maps, such as a single 'eagle' class.


def _detections(result, class_id, width, height):
    boxes = result.boxes
    if boxes is None:
        return []
    rects = boxes.xyxy.tolist()
    ids = boxes.id.tolist() if boxes.id is not None else [None] * len(rects)
    items = []
    for i, (xyxy, track, cls, score) in enumerate(zip(rects, ids, boxes.cls.tolist(), boxes.conf.tolist(), strict=True)):
        if cls != class_id or not 0.35 <= score <= 1 or not all(map(isfinite, xyxy)):
            continue
        x1, y1, x2, y2 = map(round, xyxy)
        x1, y1, x2, y2 = max(x1, 0), max(y1, 0), min(x2, width), min(y2, height)
        if track is not None:
            track = int(track) if isfinite(track) and track >= 0 and int(track) == track else None
        if x1 < x2 and y1 < y2:
            items.append(_Bird(track, score, (x1, y1, x2, y2), i))
    return items


def _overlap(a, b):
    """Treat even partial occlusion of the smaller bird as a possible ID swap."""
    x1, y1, x2, y2 = a.box
    u1, v1, u2, v2 = b.box
    overlap = max(0, min(x2, u2) - max(x1, u1)) * max(0, min(y2, v2) - max(y1, v1))
    return overlap >= 0.10 * min((x2-x1)*(y2-y1), (u2-u1)*(v2-v1))


def _crossed(bird, other, previous):
    """Test overlap now and closest linear approach between adjacent frames."""
    if _overlap(bird, other):
        return True
    if bird.track not in previous or other.track not in previous:
        return False
    a, b = previous[bird.track], previous[other.track]
    dx, dy = a.centre[0] - b.centre[0], a.centre[1] - b.centre[1]
    vx = bird.centre[0] - other.centre[0] - dx
    vy = bird.centre[1] - other.centre[1] - dy
    if vx == vy == 0:
        return False
    fraction = -(dx*vx + dy*vy) / (vx*vx + vy*vy)
    if not 0 < fraction < 1:
        return False

    def at_fraction(start, end):
        rect = tuple(round(u + fraction*(v-u)) for u, v in zip(start.box, end.box))
        return _Bird(end.track, end.confidence, rect)
    return _overlap(at_fraction(a, bird), at_fraction(b, other))


def _motion(history, t, centre):
    """Short-window screen displacement in pixels per second. +x right, +y down."""
    x, y = centre
    history.append((t, x, y))
    while len(history) > 2 and t - history[0][0] > 0.4:
        history.popleft()
    t0, x0, y0 = history[0]
    if t - t0 < 0.05:
        return None, None, "unknown"
    vx, vy = (x - x0) / (t - t0), (y - y0) / (t - t0)
    axes = ("right", "down-right", "down", "down-left", "left", "up-left", "up", "up-right")
    direction = axes[floor(atan2(vy, vx) * 4 / pi + 0.5) % 8]
    return vx, vy, "still" if hypot(x - x0, y - y0) < 2 else direction


class Votes:
    def __init__(self,classifier):
        self._classifier=classifier
        self._votes=deque(maxlen=3)
        self._last_vote=float("-inf")

    def predict(self, frame, box, t):
        x1, y1, x2, y2 = box
        if self._classifier is None or min(x2-x1, y2-y1) < 20:
            self._votes.clear()
            return "unknown", None
        if t - self._last_vote >= 0.25:
            crop = frame[y1:y2, x1:x2].copy()
            prediction = self._classifier(crop, verbose=False, save=False)[0]
            probs = prediction.probs
            if probs is None:
                raise ValueError("Classifier produced no class scores.")
            score = float(probs.top1conf)
            if 0.85 <= score <= 1:
                self._votes.append((str(prediction.names[probs.top1]), score))
            else:
                self._votes.clear()
            self._last_vote = t
        if len(self._votes) == 3 and len({name for name, _ in self._votes}) == 1:
            return self._votes[0][0], sum(v for _, v in self._votes) / 3
        return "unknown", None

