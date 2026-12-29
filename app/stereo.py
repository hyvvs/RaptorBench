"""Experimental stereo measurements for camera bench recordings, not flight control.

One frame contains the left view followed by the right, at native resolution.
The source must already supply synchronized, rectified pinhole views with equal
focal lengths, centred principal points and no residual horizontal offset.
The flags in the calibration file are declarations, not a way to verify this.
Distances refer to visible features, not the bird's centre or its nearest wing.
"""

from dataclasses import dataclass
import json
from math import ceil, hypot, isfinite
from pathlib import Path

import numpy as np


_RADIUS = 4
_SIZE = 2 * _RADIUS + 1


@dataclass(frozen=True)
class Estimate:
    range_m: float       # median slant distance from the midpoint of the lenses
    near_m: float        # envelope for the assumed pixel error at matched points
    far_m: float
    disparity_px: float
    matches: int
    score: float         # median normalized correlation, not an ID probability


def _bgr(image, height, width):
    return (isinstance(image, np.ndarray) and image.dtype == np.uint8 and
            image.shape == (height, width, 3))


def _gray(region):
    # Convert only the short strips used for matching, never the entire image.
    bgr = region.astype(np.float32)
    return 0.114 * bgr[:, :, 0] + 0.587 * bgr[:, :, 1] + 0.299 * bgr[:, :, 2]


def _match(template, strip):
    """Match one 9x9 patch along an epipolar line, or abstain on a weak peak."""
    windows = np.lib.stride_tricks.sliding_window_view(strip, _SIZE, axis=1)
    if windows.shape[1] < 4:
        return None
    centered = windows - windows.mean(axis=(0, 2), keepdims=True)
    ref = template - template.mean()
    # Correlation is insensitive to uniform brightness changes.
    costs = (centered * ref[:, None, :]).sum(axis=(0, 2))
    norms = np.sqrt((centered * centered).sum(axis=(0, 2)) * (ref * ref).sum())
    corr = np.divide(costs, norms, out=np.zeros_like(costs), where=norms > 1e-5)
    peak = int(np.argmax(corr))
    score = min(float(corr[peak]), 1.0)
    # Reject repeated texture and broad, poorly localized peaks, including
    # immediately adjacent locations. Integer disparities only.
    corr[peak] = -1
    if score < 0.88 or score - float(corr.max()) < 0.06:
        return None
    patch = windows[:, peak, :]
    if patch.std() < 7:
        return None
    return peak, score, patch


@dataclass(frozen=True)
class Rig:
    width: int                  # rectified pixels per eye
    height: int
    focal_px: float             # after rectification, at this exact resolution
    baseline_m: float           # distance between optical centres
    min_disparity_px: int
    max_disparity_px: int
    error_px: float             # input error bound, not a standard deviation
    rectified: bool
    synchronized: bool
    layout: str

    def __post_init__(self):
        if self.layout != "left_right" or self.rectified is not True or self.synchronized is not True:
            raise ValueError("Require synchronized, rectified left_right images.")
        if any(type(n) is not int for n in
               (self.width, self.height, self.min_disparity_px, self.max_disparity_px)):
            raise ValueError("Image sizes and disparity limits must be integers.")
        if min(self.width, self.height) < 3 * _SIZE:
            raise ValueError("Image dimensions too small for stereo patches.")
        if not 1 <= self.min_disparity_px < self.max_disparity_px <= self.width - _SIZE:
            raise ValueError("Invalid disparity search interval in pixels.")
        for n in (self.focal_px, self.baseline_m, self.error_px):
            if type(n) not in (int, float) or not (0 < n <= 1e100 and isfinite(n)):
                raise ValueError("Focal length, baseline and pixel error must be finite and positive.")
        if self.error_px >= self.max_disparity_px:
            raise ValueError("Pixel error spans the entire disparity interval.")

    @classmethod
    def load(cls, path):
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        if not isinstance(data, dict) or set(data) != set(cls.__dataclass_fields__):
            raise ValueError("Calibration must contain exactly " + ", ".join(cls.__dataclass_fields__))
        return cls(**data)

    def split(self, bgr):
        """Return left and right views into the original side-by-side image."""
        if not _bgr(bgr, self.height, 2 * self.width):
            raise ValueError(f"Expected {2*self.width} × {self.height} uint8 side-by-side BGR input.")
        return bgr[:, :self.width], bgr[:, self.width:]

    def estimate(self, left, right, bbox):
        """Try to range a left-image detection (x1,y1,x2,y2), end exclusive.

        Matches are independent of species classification. A coherent background
        inside a loose detection can still produce a false result. The interval
        does not cover bad correspondence, lens distortion or clock error.
        """
        if not (_bgr(left, self.height, self.width) and _bgr(right, self.height, self.width)):
            return None
        try:
            x1, y1, x2, y2 = (float(k) for k in bbox)
        except (ValueError, TypeError, OverflowError):
            return None
        if not (0 <= x1 < x2 <= self.width and 0 <= y1 < y2 <= self.height):
            return None
        x1, y1, x2, y2 = ceil(x1), ceil(y1), int(x2), int(y2)
        if min(x2 - x1, y2 - y1) < 3 * _SIZE:
            return None

        # Use nine non-overlapping samples across the interior of the detection.
        # Search zero and beyond the declared maximum too, to reject copies
        # and peaks immediately outside the accepted measurement interval.
        r = _RADIUS
        span = self.max_disparity_px + 2
        dx, dy = (x2-x1)//3, (y2-y1)//3
        cx, cy = (x1+x2)//2, (y1+y2)//2
        hits = []
        attempted = 0
        for y in (cy-dy, cy, cy+dy):
            ys = slice(y-r, y+r+1)
            for x in (cx-dx, cx, cx+dx):
                template = _gray(left[ys, x-r:x+r+1])
                if template.std() < 7 or np.abs(np.diff(template, axis=1)).mean() < 3:
                    continue
                attempted += 1
                start = max(r, x-span)
                strip = _gray(right[ys, start-r:x+r+1])
                match = _match(template, strip)
                if match is None:
                    continue
                index, score, patch = match
                xr = start + index
                d = x - xr
                if not self.min_disparity_px <= d <= self.max_disparity_px:
                    continue
                back = _match(patch, _gray(left[ys, xr-r:min(self.width, xr+span+r+1)]))
                if back is None or back[0] != d:
                    continue
                hits.append((x, y, d, min(score, back[1])))
        if len(hits) < 4:
            return None

        median = float(np.median([p[2] for p in hits]))
        good = [p for p in hits if abs(p[2] - median) <= 1]
        if (len(good) < max(4, ceil(0.75 * len(hits)), ceil(0.60 * attempted))
                or not any(x == cx and y == cy for x, y, _, _ in good)):
            return None
        # Integer localization imposes at least half a pixel of error. Pixel
        # centres use coordinates (index + 0.5). Bounds include midpoint error.
        err = max(0.5, self.error_px)
        ranges, near, far = [], [], []
        for x, y, d, _ in good:
            if d <= err:
                return None
            u = abs(x + 0.5 - d/2 - self.width/2)
            v = abs(y + 0.5 - self.height/2)
            b, f = self.baseline_m, self.focal_px
            ranges.append(b * hypot(f, u, v) / d)
            near.append(b * hypot(f, max(0., u-err), max(0., v-err)) / (d+err))
            far.append(b * hypot(f, u+err, v+err) / (d-err))
        if not 0 < min(near) <= max(far) < float("inf"):
            return None
        return Estimate(float(np.median(ranges)), min(near), max(far),
                        float(np.median([p[2] for p in good])), len(good),
                        float(np.median([p[3] for p in good])))
