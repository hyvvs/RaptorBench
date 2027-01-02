"""Bank and lateral drift preference for an already screened post diversion."""
import math


def counter_roll(series, pose, course, limits):
    """Prefer rolling away when the existing bank can eat the side margin.

    One to three returns provide a side, never a stationary classification.
    No obstacle motion is estimated here. The usual forecast and hard
    corridor checks remain independent of this ranking preference.
    """
    if len(series) != 1 or not 1 <= len(series[0]) <= 3:
        return 0.
    stamp, hit = series[0][-1]
    if (not 0 <= pose.stamp-stamp <= limits.response_s or
            abs(pose.roll) < math.radians(15.)):
        return 0.
    s,c = math.sin(course), math.cos(course)
    dx,dy = hit.east-pose.east, hit.north-pose.north
    along,across = dx*s+dy*c, dx*c-dy*s
    speed = math.hypot(pose.east_mps, pose.north_mps)
    width = limits.margin_m+limits.uncertainty_m
    if (speed <= 0 or pose.roll*across <= 0 or
            not max(.65*limits.horizon_m,limits.lead) < along <= limits.horizon_m+limits.lead or
            not hit.error < abs(across) <= width+limits.cell_m):
        return 0.
    # The heading can still swing toward the contact for one response
    # interval. If that projected line retains the margin, do nothing.
    swing = min(.35,9.80665*abs(math.tan(pose.roll))*limits.response_s/speed)
    if abs(across)-along*math.sin(swing) > width:
        return 0.
    turn = math.atan2(width+limits.cell_m,along-limits.lead)+2*swing
    return -math.copysign(min(.42,turn),across)


def bank_compensation(steady, series, poses, course, limits):
    """Increase a turn preference while the aircraft still drifts into the post.

    The roll at the first return identifies a bank toward the obstacle.
    Compare subsequent *positions* to that incoming velocity line. After a
    reversal of bank the aircraft can still move across the original line.
    This estimate never supplies an obstacle position or clears a path.
    """
    if not steady or len(series) != 1 or len(series[0]) < 4 or len(poses) < 2:
        return steady
    history = series[0]
    stamp, first = history[0]
    hit = history[-1][1]
    # Decline the extra preference if the return has moved or dropped out.
    if any(math.hypot(obs.east-first.east, obs.north-first.north) > limits.uncertainty_m
           for _, obs in history[1:]):
        return steady
    if any(not 0 < b[0]-a[0] <= .25 for a, b in zip(history, history[1:])):
        return steady
    at = next((p for p in poses if p.stamp >= stamp), None)
    now = poses[-1]
    if (at is None or at.stamp-stamp > .25 or
            not 0 <= now.stamp-history[-1][0] <= limits.response_s):
        return steady
    dt = now.stamp-at.stamp
    if not .25 <= dt <= .85 or at.roll*steady >= 0:
        return steady

    speed = math.hypot(at.east_mps, at.north_mps)
    if speed <= 0:
        return steady
    side = -math.copysign(1., steady)
    s, c = at.east_mps/speed, at.north_mps/speed
    across = side*((first.east-at.east)*c-(first.north-at.north)*s)
    current = side*((hit.east-now.east)*math.cos(course)-(hit.north-now.north)*math.sin(course))
    if across <= first.error or current <= hit.error:
        return steady
    toward = side*((now.east-at.east)*c-(now.north-at.north)*s)/dt
    # Ignore lateral drift too small to consume even one uncertainty radius
    # over the available horizon. Emphasise the early roll reversal while
    # leaving the existing view weight and all vetoes in force.
    excess = toward/speed-limits.uncertainty_m/(limits.horizon_m-limits.lead)
    extra = min(.18, 4.*math.atan(max(0., excess)))
    return steady + math.copysign(extra, steady)
