"""One-way Livox proximity interlock for the independently authorized survey.

A point establishes a possible obstacle at its location. No point, a noisy
point, or even a complete ring of hits cannot establish free flight volume.
The primary scan is never constructed, completed or extended here.
"""
from dataclasses import dataclass, replace
import math
import time

import numpy as np


@dataclass(frozen=True)
class Reading:
    ranges: tuple
    nearest_m: float | None
    count: int
    uncertain: int
    invalid: int
    ordinal: int


def summary(cloud):
    """Use all heights. Horizontal projections err toward more alarms.

    The Livox native frame is FLU. Display clockwise from forward. Count
    tagged nonzero returns as possible obstacles even when confidence is low.
    Null (0,0,0) samples have no bearing or range information.
    """
    pts = np.asarray(cloud.points, dtype=np.float64)
    tags = np.asarray(cloud.tags)
    if (pts.ndim != 2 or pts.shape[1] != 3 or tags.shape != (len(pts),)
            or not np.isfinite(pts).all() or tags.dtype != np.uint8
            or np.any(np.abs(pts)>100.1)):
        raise ValueError("Check Livox coordinates, units and point tags.")
    mask = np.any(pts != 0,axis=1)
    x,y,z = pts[mask].T
    r = np.hypot(x,y)
    if np.any(np.hypot(r,z)>100.1):
        raise ValueError("Return beyond the Mid-360L cutoff. Check sensor, units and origin.")
    bins = np.floor((np.degrees(np.arctan2(-y,x))+2.5)/5).astype(int) % 72
    result = np.full(72,np.inf)
    np.minimum.at(result,bins,r)
    # A vertical return has zero horizontal separation and no unique azimuth.
    if np.any(r==0):
        result.fill(0.)
    return Reading(tuple(float(d) if math.isfinite(d) else None for d in result),
                   float(r.min()) if r.size else None, len(r),
                   int(np.count_nonzero(tags[mask])),len(pts)-len(r),cloud.ordinal)


class Interlock:
    """Veto only. Never provides a direction, a range extension or a permit."""
    def __init__(self, feed, radius_m, limits):
        if (type(radius_m) not in (int,float) or
                not limits.lead_m+limits.margin_m < radius_m <= 45):
            raise ValueError(f"Livox veto distance must exceed {limits.lead_m+limits.margin_m:g} m "
                             "and be at most 45 m. These limits may rule out this scanner.")
        self.feed,self.radius_m,self.limits = feed,radius_m,limits
        self.last = self.reading = None

    def start(self):
        self.feed.start()

    def close(self):
        self.feed.close()

    def restrict(self,scan):
        """Trim a complete primary sweep using near or distant Livox hits.

        Neither empty bins nor farther echoes add any range. Treat every
        ray behind a contact as unavailable. Span adjacent primary bins
        for offset/sector mismatch and additional alignment tolerance.
        Only valid for a verified, level, aligned FLU mounting. Unmodelled
        attitude, installation and pose error must fit the aircraft margin.
        """
        if self.reading is None or any(d is None for d in scan.ranges):
            raise ValueError("Both inputs are required. No filling missing primary beams.")
        bins=list(scan.ranges)
        delta=abs(self.last.received-self.last.delivery_s-scan.received)+self.last.span_s
        travel=self.limits.speed_limit_mps*delta
        for i,d in enumerate(self.reading.ranges):
            if d is None:
                continue
            # 5° combined bin widths plus an extra 10° angular allowance.
            centre=(i-scan.offset_deg/5.)%72
            for j in range(math.ceil(centre-3),math.floor(centre+3)+1):
                bins[j%72]=min(bins[j%72],max(0.,d-travel))
        return replace(scan,ranges=tuple(bins))

    def require(self,scan,skew_m,*,reviewing=False):
        cloud = self.feed.snapshot()
        # No authority during the blocking mission readback. The caller
        # compares generations across both samples of the review. While
        # authorized, even one skipped callback revokes the permit.
        last = None if reviewing else self.last
        if last is not None and (cloud.generation!=last.generation or
                cloud.ordinal not in (last.ordinal,last.ordinal+1) or
                (cloud.ordinal==last.ordinal and cloud is not last) or
                (cloud.ordinal>last.ordinal and
                 not 0 < (cloud.stamp_ns-last.stamp_ns)/1e9 - last.span_s <= .025)):
            raise ValueError("Missed or changed Livox data. Reconnect for a new check.")
        if not .075 <= cloud.span_s <= .125:
            raise ValueError("Use 10 Hz Livox frames for the supplementary interlock.")
        if cloud is not last:
            self.reading = summary(cloud)
            self.last = cloud
        if self.reading.nearest_m is None or self.reading.count == self.reading.uncertain:
            raise ValueError("Livox has no reliable returns. Check the sensor.")
        age = time.monotonic()-cloud.received
        if (not 0<=age<=min(.35,self.limits.latency_s)-cloud.span_s-cloud.delivery_s
                or abs(cloud.received-cloud.delivery_s-scan.received)>.22):
            raise ValueError("Livox and primary scan are stale or out of sync.")
        if self.radius_m<=self.limits.lead_m+self.limits.margin_m+skew_m:
            raise ValueError("Livox warning distance is too short for the timing uncertainty.")
        if self.reading.nearest_m<=self.radius_m:
            raise ValueError(f"Livox contact at {self.reading.nearest_m:.2f} m horizontally. "
                             "Automatic requests blocked.")
        return cloud.generation
