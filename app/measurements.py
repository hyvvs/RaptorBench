"""Descriptive image measurements only. No trajectory planning or aircraft link."""
from collections import deque
from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class Surface:
    distance: float
    low: float
    high: float
    pixels: int


def describe(points):
    """Report the spread of measured surface points, not a sensor error bound."""
    if points.ndim != 2 or points.shape[1] != 3 or len(points) < 30:
        return None
    good = np.isfinite(points).all(axis=1) & (points[:,2] > 0)
    if np.count_nonzero(good) < max(30, 0.70*len(points)):
        return None
    distances = np.linalg.norm(points[good].astype(np.float64), axis=1)
    lo, mid, hi = np.percentile(distances,[10,50,90])
    # Reject grossly mixed foreground and background. This cannot certify a match.
    if not (0 < lo <= mid <= hi < float("inf")) or hi-lo > 0.20*mid:
        return None
    return Surface(float(mid),float(lo),float(hi),len(distances))


def centre_board(xyz):
    h,w=xyz.shape[:2]
    if min(h,w)<21 or xyz.shape!=(h,w,3):
        raise ValueError("Expected an aligned XYZ image at least 21 pixels on each side.")
    return describe(xyz[h//2-10:h//2+11,w//2-10:w//2+11].reshape(-1,3))


def bird_surface(xyz,mask,box):
    """Use only the interior of a segmentation mask in the aligned left view."""
    if xyz is None or mask is None or xyz.shape[:2]!=mask.shape or xyz.shape[2:]!=(3,):
        return None
    x1,y1,x2,y2=box
    if not (0<=x1<x2<=mask.shape[1] and 0<=y1<y2<=mask.shape[0]):
        return None
    patch=mask[y1:y2,x1:x2]>0.5
    if min(patch.shape)<9:
        return None
    # Erode one pixel in all directions to reduce depth spill at wing edges.
    valid=np.lib.stride_tricks.sliding_window_view(patch,(3,3)).all(axis=(2,3))
    return describe(xyz[y1+1:y2-1,x1+1:x2-1][valid])


class RangeTrend:
    """Short-window relative change. No estimates across measurement gaps."""
    def __init__(self):
        self.data=deque(maxlen=256)

    def update(self,t,surface):
        if not surface or (self.data and not 0<t-self.data[-1][0]<=0.6):
            self.data.clear()
        if not surface:
            return None
        self.data.append((t,surface))
        while self.data and t-self.data[0][0]>1.5:
            self.data.popleft()
        t0,start=self.data[0]
        if len(self.data)<3 or t-t0<0.5:
            return None
        return (surface.distance-start.distance)/(t-t0)
