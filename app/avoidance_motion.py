"""Conservative extra path exclusions from repeated Livox returns.

The independent static occupancy and visibility checks are always required.
No contact classifier or object ID is inferred. A series of nearest echoes
can come from different surfaces, so any projection may be spurious.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np
from shapely import intersects, prepare
from shapely.geometry import Point


@dataclass(frozen=True)
class Echo:
    east: float
    north: float
    error: float


@dataclass(frozen=True)
class Shadow:
    start: float
    end: float
    velocity: tuple[float, float]
    outline: object


def _circle(x, y, r):
    # The sides of GEOS's polygon must include the complete uncertainty disc.
    return Point(x, y).buffer(r / math.cos(math.pi / 48), quad_segs=12)


def _project(history, until):
    """Cover a constant-velocity hypothesis plus endpoint measurement error.

    For a position error e0 and e1 at either end of the observation baseline,
    the extrapolated error is bounded by e1 + t * (e0 + e1) / baseline.
    The convex hull of these end discs includes each intermediate disc.
    """
    t0, first = history[0]
    t1, last = history[-1]
    span = t1 - t0
    if len(history) < 4 or span < .25:
        return None
    dx, dy = last.east - first.east, last.north - first.north
    if math.hypot(dx, dy) <= first.error + last.error:
        return None  # Displacement is compatible with a fixed return.
    vx, vy = dx / span, dy / span
    for t, obs in history[1:-1]:
        fraction = (t-t0) / span
        if math.hypot(obs.east - first.east - fraction * dx,
                      obs.north - first.north - fraction * dy) > (
                (1-fraction)*first.error + fraction*last.error + obs.error):
            return None
    dt = until - t1
    error = last.error + dt * (first.error + last.error) / span
    a = _circle(last.east, last.north, last.error)
    b = _circle(last.east + vx*dt, last.north + vy*dt, error)
    outline = a.union(b).convex_hull
    prepare(outline)
    return Shadow(t1, until, (vx, vy), outline)


def _pairs(old, new):
    """Mutual nearest returns only. An ambiguity within either error disc
    restarts the motion history. A previous shadow remains until expiry.
    """
    if not old or not new:
        return {}
    a = np.array([(h[-1][1].east, h[-1][1].north) for h in old])
    b = np.array([(v.east, v.north) for v in new])
    errs_a = np.array([h[-1][1].error for h in old])
    errs_b = np.array([v.error for v in new])
    d = np.linalg.norm(a[:, None] - b, axis=2)
    lo = d - errs_a[:, None] - errs_b
    hi = d + errs_a[:, None] + errs_b
    i_best = d.argmin(axis=0)
    j_best = d.argmin(axis=1)
    pairs = {}
    for j, i in enumerate(i_best):
        if j != j_best[i]:
            continue
        if (np.count_nonzero(lo[:, j] <= hi[i, j]) == 1
                and np.count_nonzero(lo[i] <= hi[i, j]) == 1):
            pairs[j] = int(i)
    return pairs


def _possible(history, stamp, echoes):
    """Which measured echoes could continue the same constant-velocity line?

    The extrapolation is only a gate for matching. Never insert an inferred
    observation into a history or use a prediction to establish clearance.
    """
    t0, first = history[0]
    t1, last = history[-1]
    fraction = (stamp-t1)/(t1-t0)
    east = last.east + fraction*(last.east-first.east)
    north = last.north + fraction*(last.north-first.north)
    tolerance = last.error + fraction*(first.error+last.error)
    return [j for j, v in enumerate(echoes)
            if math.hypot(v.east-east,v.north-north) <= tolerance+v.error]


def _bridge(lost, echoes, links, stamp, until):
    """Additional vetoes after exactly one missing echo, never a lost scan.

    Require a unique match in both directions. A normal uninterrupted track
    always keeps its observation. A candidate still needs four actual samples
    passing the original displacement and line consistency tests.
    """
    eligible = [h for h in lost if stamp-h[-1][0] <= .25]
    choices = [_possible(h, stamp, echoes) for h in eligible]
    claimed = [0]*len(echoes)
    for matches in choices:
        for j in matches:
            claimed[j] += 1
    for history, matches in zip(eligible, choices):
        if len(matches) != 1:
            continue
        j = matches[0]
        if j in links or claimed[j] != 1:
            continue
        shadow = _project([*history, (stamp,echoes[j])], until)
        if shadow is not None:
            yield shadow


class MotionMap:
    """Track up to 72 unsmeared returns, one per native horizontal bin.

    Only negative evidence leaves this object. Old static contacts never
    disappear because a later return is moving or no longer detected.
    """
    def __init__(self):
        self.stamp = None
        self._now = None
        self._series = []
        self._lost = []
        self._active = {}
        self._orphaned = []
        self.shadows = ()
        self._outlines = np.empty(0, dtype=object)

    def update(self, stamp, echoes, now, seconds):
        if (not all(math.isfinite(x) for x in (stamp, now, seconds))
                or not 0 <= now-stamp <= .35 or seconds <= 0
                or not math.isfinite(now+seconds)
                or self._now is not None and now < self._now
                or self.stamp is not None and stamp <= self.stamp):
            raise ValueError("Invalid moving-contact clock.")
        if len(echoes) > 72 or any(
                not all(math.isfinite(x) for x in (v.east, v.north, v.error))
                or v.error <= 0 for v in echoes):
            raise ValueError("Invalid moving-contact measurements.")
        continuous = self.stamp is not None and stamp-self.stamp <= .25
        links = _pairs(self._series, echoes) if continuous else {}
        # A foreground return can disappear on one revolution even while
        # other sectors and the entire stream stay healthy. Keep one
        # opportunity to corroborate it independently of the ordinary fit.
        if continuous:
            self._orphaned.extend(_bridge(self._lost, echoes, links, stamp, now+seconds))
            matched = set(links.values())
            self._lost = [h[-3:] for i,h in enumerate(self._series)
                          if i not in matched and len(h)>=3 and
                          not _possible(h[-3:],stamp,echoes)]
        else:
            self._lost = []
        next_series, active = [], {}
        replaced = set()
        for j, obs in enumerate(echoes):
            i = links.get(j)
            hist = [] if i is None else self._series[i]
            hist = [v for v in hist[-9:] if stamp-v[0] <= .85]
            hist.append((stamp, obs))
            shadow = _project(hist, now + seconds)
            # A formerly stationary contact can start crossing, or a moving
            # one can change course. When the *whole* series no longer fits,
            # test successively shorter, uninterrupted tails. A tail still
            # needs the full displacement, time and consistency checks.
            # Keep the older forecast as well when the heading changes.
            if shadow is None:
                for start in range(1,len(hist)-3):
                    tail = hist[start:]
                    shadow = _project(tail, now + seconds)
                    if shadow is not None:
                        break
            else:
                replaced.add(i)
            next_series.append(hist)
            if shadow is not None:
                active[j] = shadow
        # Keep a forecast for the rest of its screened time if it was lost,
        # became ambiguous, or the new sample contradicted linear motion.
        self._orphaned.extend(v for i, v in self._active.items() if i not in replaced)
        self._orphaned = [s for s in self._orphaned if now <= s.end]
        self.stamp, self._now, self._series, self._active = stamp, now, next_series, active
        self.shadows = (*active.values(), *self._orphaned)
        if len(self.shadows) > 256:
            raise ValueError("Moving-contact capacity reached. Pilot take over.")
        self._outlines = np.array([s.outline for s in self.shadows], dtype=object)

    def blocks(self, corridor):
        return bool(self.shadows and intersects(self._outlines, corridor).any())
