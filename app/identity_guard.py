"""Conservative image continuity checks for the integrated survey.

This is a veto on a fresh stereo measurement. A prediction never creates an
observation. Encounter numbers describe short spans of compatible evidence,
not a biological identity or a match with other archives.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, fields
import math

import numpy as np


# Deliberately short. Boresight motion and changes of pose make extrapolating
# a moving camera's image coordinates over long periods poorly constrained.
MEMORY_S = 1.0
PREDICT_S = .35


@dataclass(frozen=True)
class Evidence:
    decision: str
    encounter: int | None = None
    texture: float | None = None
    colour: float | None = None
    predicted_x_px: float | None = None
    predicted_y_px: float | None = None
    residual_px: float | None = None


FIELDS = ("frame", "capture_s", "generation", "segment", "track_id", "state",
          *(item.name for item in fields(Evidence)))


def _describe(bgr, box):
    if bgr is None:
        return None
    if not isinstance(bgr, np.ndarray) or bgr.dtype != np.uint8 or (
            bgr.ndim != 3 or bgr.shape[2] != 3):
        raise ValueError("Expected an 8-bit, three-channel rectified image.")
    x1, y1, x2, y2 = box
    h, w = bgr.shape[:2]
    dx, dy = x2-x1, y2-y1
    if not (0 < x1 < x2 < w and 0 < y1 < y2 < h and min(dx,dy) >= 12):
        return None
    # Ignore the outer edges of a detector box, which often contain sky.
    # Bounded work even for a very large crop. Average each 2x2 sample.
    grid = (np.arange(48)+.5)/48 * .75 + .125
    xs = (x1+grid*dx).astype(int)
    ys = (y1+grid*dy).astype(int)
    patch = bgr[ys[:, None], xs].astype(np.float32)
    grey = patch @ np.array([.114,.587,.299],dtype=np.float32)
    if grey.std() < 7:
        return None
    shape = grey.reshape(24,2,24,2).mean(axis=(1,3))
    # Square-root normalized colour histograms give a bounded similarity.
    bins = patch.astype(np.uint8) // 32
    hist = np.concatenate([np.bincount(channel.ravel(),minlength=8)
                           for channel in bins.transpose(2,0,1)])
    return shape, np.sqrt(hist/hist.sum())


def _similarity(reference, candidate):
    old, old_colour = reference
    new, colour = candidate
    # A shift of +/- one cell accommodates slight bounding-box jitter.
    centre = old[1:-1,1:-1]
    ref = centre-centre.mean()
    crops = np.lib.stride_tricks.sliding_window_view(new,centre.shape)
    residual = crops-crops.mean(axis=(2,3),keepdims=True)
    norms = np.sqrt((ref*ref).sum() * (residual*residual).sum(axis=(2,3)))
    correlations = (ref*residual).sum(axis=(2,3)) / np.maximum(norms,1e-6)
    return min(1.,float(correlations.max())), min(1.,float(old_colour@colour))


class Guard:
    """Track one encounter across short gaps independently of YOLO track ID."""
    def __init__(self):
        self._last_t = None
        self._number = 0
        self._history = deque(maxlen=12)
        self._broken = True

    def _prediction(self, now):
        t, x, y = self._history[-1]
        if len(self._history) < 3 or t-self._history[0][0] < .08:
            return x,y
        points = np.array(self._history)
        centred = points[:,0]-points[:,0].mean()
        vx,vy = (centred @ points[:,1:]) / (centred@centred)
        dt = min(now-t,PREDICT_S)
        return float(x+dt*vx), float(y+dt*vy)

    def check(self, now, track=None, bgr=None, box=None):
        if not math.isfinite(now) or (self._last_t is not None and now <= self._last_t):
            raise ValueError("Continuity requires increasing camera times.")
        self._last_t = now
        if self._history and now-self._history[-1][0] > MEMORY_S:
            self._history.clear()
        if track is None:
            self._broken = True
            return Evidence("no_measurement")
        features = _describe(bgr,box)
        if features is None:
            self._broken = True
            return Evidence("weak_image")
        x1,y1,x2,y2 = box
        x,y = (x1+x2)/2, (y1+y2)/2
        size = math.hypot(x2-x1,y2-y1)
        if not self._history:
            self._number += 1
            self._anchor = features
            verdict = Evidence("new",self._number)
        else:
            elapsed = now-self._history[-1][0]
            reconnect = self._broken or track != self._track or elapsed > PREDICT_S
            px,py = self._prediction(now)
            residual = math.hypot(x-px,y-py)
            # Cap tolerance by the view diagonal and the *last accepted* box.
            diagonal = math.hypot(*bgr.shape[:2])
            tolerance = min(.22*diagonal, .6*self._size + .08*diagonal*elapsed)
            texture,colour = _similarity(self._last,features)
            # Do not let a sequence of weak frame matches rewrite the reference
            # used to judge appearance immediately after an interruption.
            if reconnect:
                t0,c0 = _similarity(self._anchor,features)
                texture,colour = min(texture,t0),min(colour,c0)
            scores = (texture,colour,px,py,residual)
            if residual > tolerance or not .5 <= size/self._size <= 2.:
                self._broken = True
                return Evidence("motion_conflict",None,*scores)
            if texture < (.60 if reconnect else .25) or colour < (.85 if reconnect else .70):
                self._broken = True
                return Evidence("appearance_conflict",None,*scores)
            if reconnect:
                self._history.clear()
            verdict = Evidence("matched" if reconnect else "continuous",self._number,*scores)
        self._broken = False
        self._last,self._track,self._size = features,track,size
        self._history.append((now,x,y))
        while self._history and now-self._history[0][0] > .45:
            self._history.popleft()
        return verdict
