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
    compensation_px_x: float | None = None
    compensation_px_y: float | None = None
    exposure_shift: float | None = None
    contrast: float | None = None
    edge_strength: float | None = None


FIELDS = ("frame", "capture_s", "generation", "segment", "track_id", "state",
          *(item.name for item in fields(Evidence)))


@dataclass(frozen=True)
class Appearance:
    shape: np.ndarray
    colour: np.ndarray
    patch: np.ndarray
    channel_means: np.ndarray
    contrast: float
    edge_strength: float


def _hist(patch):
    bins = patch.astype(np.uint8) // 32
    counts = np.concatenate([np.bincount(channel.ravel(),minlength=8)
                             for channel in bins.transpose(2,0,1)])
    return np.sqrt(counts/counts.sum())


def _describe(bgr, box, roll=0.):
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
    if roll:
        # Rotate only the small sample grid around the measured box centre.
        # Reject the correction if it would draw pixels outside the box.
        import cv2 as cv
        x,y=(x1+x2)/2,(y1+y2)/2
        ux,uy=xs-x,ys[:,None]-y
        c,s=math.cos(roll),math.sin(roll)
        xx,yy=x+c*ux+s*uy,y-s*ux+c*uy
        if xx.min()<x1 or yy.min()<y1 or xx.max()>x2-1 or yy.max()>y2-1:
            return None
        patch=cv.remap(bgr,xx.astype('f'),yy.astype('f'),cv.INTER_LINEAR).astype(np.float32)
    else:
        patch = bgr[ys[:, None], xs].astype(np.float32)
    grey = patch @ np.array([.114,.587,.299],dtype=np.float32)
    contrast = float(grey.std())
    edges = float((np.abs(np.diff(grey,axis=0)).mean()+np.abs(np.diff(grey,axis=1)).mean())/2)
    if contrast < 7 or edges < 2 or np.mean((grey < 4) | (grey > 251)) > .4:
        return None
    shape = grey.reshape(24,2,24,2).mean(axis=(1,3))
    # Square-root normalized colour histograms give a bounded similarity.
    return Appearance(shape,_hist(patch),patch,patch.mean(axis=(0,1)),contrast,edges)


def compare(reference, candidate):
    old, new = reference.shape, candidate.shape
    # A shift of +/- one cell accommodates slight bounding-box jitter.
    centre = old[1:-1,1:-1]
    ref = centre-centre.mean()
    crops = np.lib.stride_tricks.sliding_window_view(new,centre.shape)
    residual = crops-crops.mean(axis=(2,3),keepdims=True)
    norms = np.sqrt((ref*ref).sum() * (residual*residual).sum(axis=(2,3)))
    correlations = (ref*residual).sum(axis=(2,3)) / np.maximum(norms,1e-6)
    texture = min(1.,float(correlations.max()))
    colour = min(1.,float(reference.colour@candidate.colour))
    # Only compensate a bounded common lighting change with independent
    # texture agreement. Never normalize away a change of hue or severe blur.
    delta = candidate.channel_means-reference.channel_means
    change = float(delta.mean())
    shift = 0.
    if (texture >= .75 and np.ptp(delta) <= 8 and 2 <= abs(change) <= 64
            and .8 <= candidate.contrast/reference.contrast <= 1.25):
        adjusted = _hist(np.clip(candidate.patch-change,0.,255.))
        similarity = min(1.,float(reference.colour@adjusted))
        if similarity > colour:
            colour,shift = similarity,change
    return texture,colour,shift


def _background(image, box):
    """Bounded feature set outside the bird. A blank sky supplies no evidence."""
    import cv2 as cv
    h,w=image.shape[:2]
    scale=min(1.,400/max(h,w))
    if min(h,w)*scale < 96:
        return None
    small=cv.resize(image,(round(w*scale),round(h*scale)),interpolation=cv.INTER_AREA)
    grey=cv.cvtColor(small,cv.COLOR_BGR2GRAY)
    x1,y1,x2,y2=[round(v*scale) for v in box]
    mask=np.full_like(grey,255)
    mask[max(y1-16,0):y2+16,max(x1-16,0):x2+16]=0
    detector=cv.ORB_create(nfeatures=300,edgeThreshold=16,patchSize=25,nlevels=3)
    keys,desc=detector.detectAndCompute(grey,mask)
    if desc is None or len(keys)<16:
        return None
    return np.array([k.pt for k in keys],np.float32),desc,scale,w,h


def _transform(old,new):
    """Require a coherent, broadly supported change of view, else abstain."""
    if old is None or new is None or old[2:]!=new[2:]:
        return None
    import cv2 as cv
    points,descriptors,scale,w,h=old
    other,features=new[:2]
    nearest=cv.BFMatcher(cv.NORM_HAMMING).knnMatch(descriptors,features,k=2)
    matches=[p for pair in nearest if len(pair)==2 for p,q in [pair]
             if p.distance<.72*q.distance and p.distance<55]
    unique={p.trainIdx:p.queryIdx for p in sorted(matches,key=lambda p:-p.distance)}
    if len(unique)<14:
        return None
    src=points[list(unique.values())]
    dst=other[list(unique)]
    matrix,good=cv.estimateAffinePartial2D(src,dst,method=cv.RANSAC,
                                          ransacReprojThreshold=2.,maxIters=100)
    if (matrix is None or not np.isfinite(matrix).all() or good is None
            or good.sum()<12 or good.mean()<.75):
        return None
    region=src[good.ravel().astype(bool)]
    area=cv.contourArea(cv.convexHull(region))
    if area < .12*w*h*scale**2:
        return None
    matrix[:,2] /= scale
    a,b=matrix[0,:2]
    if (not .94 <= math.hypot(a,b) <= 1.06 or abs(math.atan2(b,a))>.20
            or math.hypot(*matrix[:,2])>.25*math.hypot(w,h)):
        return None
    return matrix


class Guard:
    """Track one encounter across short gaps independently of YOLO track ID."""
    def __init__(self):
        self._last_t = None
        self._number = 0
        self._history = deque(maxlen=12)
        self._broken = True

    def _prediction(self, now, history):
        t, x, y = history[-1]
        if len(history) < 3 or t-history[0][0] < .08:
            return x,y
        points = np.array(history)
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
        background=_background(bgr,box)
        quality=dict(contrast=features.contrast,edge_strength=features.edge_strength)
        if not self._history:
            self._number += 1
            self._anchor = features
            self._anchor_roll = 0.
            verdict = Evidence("new",self._number,**quality)
        else:
            elapsed = now-self._history[-1][0]
            reconnect = self._broken or track != self._track or elapsed > PREDICT_S
            history=self._history
            px,py = self._prediction(now,history)
            transform=_transform(self._background,background)
            if transform is not None:
                # Align every centre to the current camera view before fitting
                # image motion. No rejected frame is allowed to move the prior.
                moved=deque(maxlen=history.maxlen)
                for t,u,v in history:
                    u,v=transform @ (u,v,1.)
                    moved.append((t,float(u),float(v)))
                history=moved
                ox,oy=px,py
                px,py=self._prediction(now,history)
                quality.update(compensation_px_x=px-ox,compensation_px_y=py-oy)
            residual = math.hypot(x-px,y-py)
            # Cap tolerance by the view diagonal and the *last accepted* box.
            diagonal = math.hypot(*bgr.shape[:2])
            tolerance = min(.22*diagonal, .6*self._size + .08*diagonal*elapsed)
            texture,colour,shift = compare(self._last,features)
            quality.update(exposure_shift=shift)
            # Do not let a sequence of weak frame matches rewrite the reference
            # used to judge appearance immediately after an interruption.
            t0,c0,_ = compare(self._anchor,features)
            # A reliable background transform also permits a roll-corrected
            # texture comparison. Preserve the unmodified colour requirements.
            anchor_roll=None
            if transform is not None:
                roll=math.atan2(transform[0,1],transform[0,0])
                if self._anchor_roll is not None:
                    anchor_roll=self._anchor_roll+roll
                if abs(roll)>.025:
                    tilted=_describe(bgr,box,roll)
                    if tilted is not None:
                        texture=max(texture,compare(self._last,tilted)[0])
                if anchor_roll is not None and .025<abs(anchor_roll)<=.25:
                    corrected=_describe(bgr,box,anchor_roll)
                    if corrected is not None:
                        t0=max(t0,compare(self._anchor,corrected)[0])
            if reconnect:
                texture,colour = min(texture,t0),min(colour,c0)
            scores = (texture,colour,px,py,residual)
            if residual > tolerance or not .5 <= size/self._size <= 2.:
                self._broken = True
                return Evidence("motion_conflict",None,*scores,**quality)
            if (texture < (.60 if reconnect else .25) or colour < (.85 if reconnect else .70)
                    or t0<.18 or c0<.55):
                self._broken = True
                return Evidence("appearance_conflict",None,*scores,**quality)
            self._history=history
            self._anchor_roll=anchor_roll
            if reconnect:
                self._history.clear()
            verdict = Evidence("matched" if reconnect else "continuous",self._number,*scores,**quality)
        self._broken = False
        self._background=background
        self._last,self._track,self._size = features,track,size
        self._history.append((now,x,y))
        while self._history and now-self._history[0][0] > .45:
            self._history.popleft()
        return verdict
