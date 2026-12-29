"""Frame-local proximity warnings for rectified, synchronized BGR stereo pairs.

Sample the shared forward image independently of detector labels and boxes.
Distances are *axial depth*, not slant distance. nearest_m is the smallest
lower bound among accepted patch matches under an assumed pixel error. It
does not account for a wrong correspondence, timing or calibration error.

'observed' means only that the sampled patches were measured beyond the
warning threshold. There is NO 'clear' result. Wires, textureless surfaces,
small objects between patches, occlusions, the near blind zone and objects
outside stereo overlap can be missed. Never use this as a collision detector.
There is no memory across frames. The caller must enforce freshness.
"""
from dataclasses import dataclass
from math import ceil, isfinite

import numpy as np

if __package__:
    from .stereo import Rig
else:
    from stereo import Rig


@dataclass(frozen=True)
class Reading:
    state: str
    message: str
    nearest_m: float | None = None


def _match(cv, patch, strip):
    """Integer peak with a minimum score and a margin over all other peaks."""
    if strip.shape[1] < patch.shape[1] + 3:
        return None
    scores = cv.matchTemplate(strip, patch, cv.TM_CCOEFF_NORMED)
    _, peak, _, (index, _) = cv.minMaxLoc(scores)
    if not 0.9 <= peak <= 1:
        return None
    scores[0, index] = -1
    if peak - cv.minMaxLoc(scores)[1] < .06:
        return None
    return index


def _disparity(cv, a, b, x, y, span):
    """Return one disparity only on a mutually consistent match."""
    rows = slice(y, y + 9)
    patch = a[rows, x:x + 9]
    if cv.meanStdDev(patch)[1][0, 0] < 7 or cv.norm(
            patch[:, 1:], patch[:, :-1], cv.NORM_L1) < 3 * 9 * 8:
        return None
    start = max(0, x - span)
    offset = _match(cv, patch, b[rows, start:x + 9])
    if offset is None:
        return None
    xr = start + offset
    other = b[rows, xr:xr + 9]
    if cv.meanStdDev(other)[1][0, 0] < 7:
        return None
    d = x - xr
    reverse = _match(cv, other, a[rows, xr:xr + span + 9])
    if reverse == d:
        return d
    return None


def _texture_hole(cv, image):
    """Also catch flat areas between the sparse correlation samples."""
    dx = cv.absdiff(image[:, 1:], image[:, :-1])
    strength = cv.blur(dx, (15, 15))
    return cv.minMaxLoc(strength)[0] < 3


class SceneWarning:
    """Pass the already rectified views returned by rig.split()."""

    def __init__(self, rig, limit_m):
        if (type(limit_m) not in (int, float) or not 0 < limit_m <= 1e100
                or not isfinite(limit_m)):
            raise ValueError("Enter a positive finite warning depth in metres.")
        self.limit_m = float(limit_m)
        self.rig = getattr(rig, "rig", rig)
        self.problem = "Check stereo calibration and image geometry."
        r = self.rig
        if not isinstance(r, Rig):
            return
        if (r.width * r.height > 10_000_000 or max(r.width, r.height) > 8192
                or not .1 * r.width < r.focal_px < 6 * r.width):
            return
        self.err = max(.5, r.error_px)
        self.scale = r.focal_px * r.baseline_m
        low = max(r.min_disparity_px, int(self.err) + 1)
        high = r.max_disparity_px
        # Both sides of the threshold must be resolvable inside the declared
        # disparity interval, including the assumed localization uncertainty.
        if self.scale <= 0 or high - low <= 2 * self.err:
            return
        near = self.scale / (high - self.err)
        far = self.scale / (low + self.err)
        if not near < self.limit_m < far:
            self.problem = (f"Warning depth outside stereo capability "
                            f"({near:.3g}–{far:.3g} m for this profile).")
            return
        # The left border lacks a partner in the other eye at this depth.
        # Avoid treating it as proof of coverage. Sample the full height.
        start = ceil(self.scale / self.limit_m + self.err)
        columns = min(24, (r.width - start) // 9)
        rows = min(16, r.height // 9)
        if columns < 8 or rows < 6:
            return
        self.xs = tuple(map(int, np.linspace(start, r.width - 9, columns)))
        self.ys = tuple(map(int, np.linspace(0, r.height - 9, rows)))
        self.problem = None

    def check(self, left, right):
        """One uncertain patch prevents 'observed'. A near hit takes priority."""
        if self.problem:
            return Reading("unknown", self.problem)
        r = self.rig
        for img in (left, right):
            if (not isinstance(img, np.ndarray) or img.dtype != np.uint8
                    or img.shape != (r.height, r.width, 3)):
                return Reading("unknown", "Stereo image missing or wrong format.")
        try:
            import cv2 as cv
        except ImportError:
            return Reading("unknown", "OpenCV unavailable.")
        try:
            a = cv.cvtColor(left, cv.COLOR_BGR2GRAY)
            b = cv.cvtColor(right, cv.COLOR_BGR2GRAY)
            nearest = float("inf")
            # Use only shared image regions. Black non-overlap borders may
            # appear in either eye after rectification. Keep scanning even
            # on poor coverage so a near surface still triggers a warning.
            missing = (_texture_hole(cv, a[:, self.xs[0]:]) or
                       _texture_hole(cv, b[:, :r.width-r.max_disparity_px]))
            for y in self.ys:
                for x in self.xs:
                    d = _disparity(cv, a, b, x, y, r.max_disparity_px + 2)
                    if (d is None or d <= self.err
                            or not r.min_disparity_px <= d <= r.max_disparity_px):
                        missing = True
                        continue
                    nearest = min(nearest, self.scale / (d + self.err))
        except cv.error:
            return Reading("unknown", "Stereo processing failed.")
        if nearest <= self.limit_m:
            return Reading("near", f"Possible surface within {self.limit_m:g} m.", nearest)
        if missing or not isfinite(nearest):
            return Reading("unknown", "Incomplete stereo coverage or unreliable matches.")
        return Reading("observed", "Sampled depths beyond threshold. Unsampled areas unknown.", nearest)
