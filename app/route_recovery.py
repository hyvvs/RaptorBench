"""Vetoes for an automatic survey-to-PX4 Return handover.

The independent site survey covers the full recovery volume. A partial
Livox scan cannot prove that volume clear. Recorded conflicts still veto it.
"""
import math

import numpy as np
from shapely import distance, points
from shapely.geometry import LineString, Point

if __package__:
    from .integrated_session import _same_view
else:
    from integrated_session import _same_view


def _footprint(area, plan, pose):
    # Bound a direct return, the two turn reserves and approach to landing.
    # Use a circumscribed buffer so chord error cannot shrink the guard.
    approach = area._project(plan.approach[:2], "Approach")
    land = area._project(plan.land[:2], "Landing")
    start = (pose.east, pose.north)
    if area._clearance(start) <= plan.reserve_m:
        raise ValueError("Insufficient turn reserve for automatic Return.")
    if plan.return_amsl is None or not math.isfinite(plan.return_amsl):
        raise ValueError("PX4 Return altitude has not been reviewed.")
    def disc(xy, radius):
        return Point(xy).buffer(radius/math.cos(math.pi/64), quad_segs=16)
    departure = disc(start, plan.reserve_m)
    orbit = disc(approach, plan.reserve_m + plan.approach_radius_m)
    touchdown = disc(land, plan.reserve_m)
    return departure.union(orbit).convex_hull.union(orbit.union(touchdown).convex_hull)


def screen(planner, plan, failure):
    """Run after a genuine planner exhaustion, never on a general fault."""
    scan, camera, limits = failure.scan, failure.camera, planner.l
    if not scan.known or scan.nearest_m is None or not scan.nearest_m > limits.scan_range_m:
        raise ValueError("Insufficient coverage or nearby Livox contact for automatic Return.")
    footprint = _footprint(planner.area, plan, failure.pose)
    if planner.contacts:
        cells = np.array([(x*limits.cell_m, y*limits.cell_m, r)
                          for (x,y), r in planner.contacts.items()])
        gaps = distance(points(cells[:,:2]), footprint)
        if not np.all(gaps > cells[:,2]):
            raise ValueError("Retained obstacle in the reviewed Return corridor.")
    if planner.motion.blocks(footprint):
        raise ValueError("Projected moving contact in the reviewed Return corridor.")
    if planner.pending or camera.state not in ("searching", "tracking"):
        raise ValueError("Unresolved bird observation prevents automatic Return.")
    if camera.state == "tracking":
        track = planner.track
        if not track.history or track.velocity is None or track.linear_velocity is None:
            raise ValueError("Unresolved bird motion prevents automatic Return.")
        fix = track.history[-1]
        x,y,_ = fix.position
        horizon = limits.response_s + limits.horizon_m/limits.min_eas
        for vx,vy,_ in (track.velocity, track.linear_velocity):
            segment = LineString(((x,y), (x+vx*horizon,y+vy*horizon)))
            if not segment.distance(footprint) > track.minimum + fix.error:
                raise ValueError("Bird separation conflicts with automatic Return.")


def recheck(failure, pilot, latest, camera, raw, now):
    """Reject superseded evidence or aircraft motion before the sole write."""
    original, pose = failure.camera, failure.pose
    limits = pilot.limits
    # A tracking frame uses its world-space estimate in screen(). Even a
    # newer frame of the same identity would need a new assessment. Search
    # can continue across frames if the selection and generation are intact.
    search = (original.state == "searching" and _same_view(original,camera)
              and camera.near_m is None and camera.frame > original.frame
              and original.capture_s < camera.capture_s <= now)
    if (raw is not failure.cloud or (camera != original and not search) or
            not 0 <= now-min(pose.stamp, original.capture_s,
                             raw.received-raw.delivery_s-raw.span_s) <= min(.35, limits.response_s)):
        raise ValueError("Evidence changed or expired before automatic Return.")
    # A Return can retain the current altitude if above its minimum. Allow
    # for measured climb across the response delay and PX4 acceptance.
    tolerance = limits.half_height_m + pilot.site.height_error_m + pilot.params["NAV_FW_ALT_RAD"]
    projected = latest.alt + latest.climb*limits.response_s
    if (not limits.low_amsl + limits.half_height_m < min(latest.alt, projected)
            or not max(pilot.plan.return_amsl, latest.alt, projected) + tolerance < limits.high_amsl
            or pilot.area._clearance((latest.east,latest.north)) <= pilot.plan.reserve_m):
        raise ValueError("Insufficient altitude or boundary reserve for automatic Return.")
    if (math.hypot(latest.east-pose.east, latest.north-pose.north)>limits.margin_m
            or abs(latest.alt-pose.alt)>limits.half_height_m/2
            or abs(math.remainder(latest.yaw-pose.yaw, math.tau))*limits.horizon_m>limits.margin_m
            or max(abs(latest.roll-pose.roll),abs(latest.pitch-pose.pitch))*limits.horizon_m>limits.half_height_m):
        raise ValueError("Aircraft moved outside the checked Return corridor.")
