"""Offline lower bounds on the range needed by the survey diversion screen.

For each nominal waypoint chord, consider *every* position on its centerline.
Keep the seven degrees of possible heading deviation in diversion.Screen.
Relax scan occlusion, position error, actual obstacles and several turn tests.
A range above a lower bound can still be completely unusable. Off-track
positions, banked turns and real-world sensor performance are not modeled.
This module is never an authority to change mission items.
"""
from dataclasses import dataclass
import math

if __package__:
    from .diversion import Envelope, Screen
else:
    from diversion import Envelope, Screen


@dataclass(frozen=True)
class Fit:
    eligible: int
    total: int
    required_m: float
    message: str
    trigger_floor_m: float
    response_m: float
    leg_bounds_m: tuple


def _joint_distance(x, y, b, d, stop):
    """Minimum over t in [0,stop] of max(dist(t,A), dist(t,B)).

    Squared distances are two parabolas with equal quadratic coefficients.
    Their maximum has its minimum at a vertex, crossover or interval endpoint.
    Both ends of the exit leg must be visible from the *same* position.
    """
    candidates = [0., stop, x, b]
    if x != b:
        candidates.append(((x-b)*(x+b)+(y-d)*(y+d))/(2*(x-b)))
    return min(max(math.hypot(x-t,y), math.hypot(b-t,d))
               for t in candidates if 0 <= t <= stop)


def _distance_to_angles(angle, lo, hi):
    """Smallest circular difference from an interval spanning less than pi."""
    delta = abs(math.remainder(angle-(lo+hi)/2, math.tau))
    return max(0.,delta-(hi-lo)/2)


def _chord_bound(points, seq, limits):
    """Optimistic sensing floor for one chord ending at survey item seq."""
    start, target = points[seq-1:seq+1]
    lead, margin, radius = limits.lead_m, limits.margin_m, limits.radius_m
    length = math.dist(start,target)
    if length <= lead + margin:
        return math.inf
    ux,uy = ((b-a)/length for a,b in zip(start,target))

    def local(p):
        east,north = p[0]-start[0],p[1]-start[1]
        return ux*east+uy*north,ux*north-uy*east

    best = math.inf
    slack = math.radians(7)
    cone = math.radians(60) + slack
    for j in range(seq+1,len(points)-2):
        (x,y),(b,d),(u,v) = map(local,points[j:j+3])
        exit_length = math.hypot(b-x,d-y)
        if min(exit_length,math.hypot(u-b,v-d)) < .1:
            continue
        outgoing = math.atan2(d-y,b-x)
        following = abs(math.remainder(math.atan2(v-d,u-b)-outgoing,math.tau))
        if following > math.radians(135)+1e-10:
            continue

        # The point reached during the delay is at least lead*cos(7°)
        # forward and at most lead*sin(7°) laterally. The remaining bearing
        # can deviate at most 60° from heading, hence 67° from the chord.
        lateral = max(0.,abs(y)-lead*math.sin(slack))
        stop = min(length-lead-margin, x-abs(y)/math.tan(cone),
                   x-lead*math.cos(slack)-lateral/math.tan(cone))
        if stop < -1e-7:
            continue
        stop = max(stop,0.)
        lo,hi = sorted((math.atan2(y,x),math.atan2(y,x-stop)))
        turn = _distance_to_angles(outgoing,lo,hi)
        if turn > math.radians(110)+1e-10:
            continue
        trim = radius*math.tan(turn/2)
        if exit_length + 1e-7 <= trim+radius*math.tan(following/2)+margin:
            continue

        # Departure beyond the lead point needs space for both tangent
        # trims. Its angle to the lead vector is at most 60 degrees.
        departure = radius+trim+margin
        radial = math.sqrt(lead*lead+departure*departure+lead*departure)
        joint = _joint_distance(x,y,b,d,stop)
        # Geometric screen buffers the whole exit leg by at least the
        # clearance plus 5 cm. Ignore timing skew here for a lower bound.
        bound = max(radial,joint) + margin + .05
        best = min(best,bound)
    return max(best,limits.trigger_m+margin)


def assess(generated, limits, max_m):
    """Compare measured or advertised usable range against nominal search chords.

    Inputs are a generated search_plan.SearchPlan, matching diversion.Envelope
    and a positive sensor range in metres. leg_bounds_m starts at item 2 and
    includes all terminal legs that have too few later points for a diversion.
    Infinite entries indicate no candidate on the nominal chord after the
    necessary tests. This screen never authorizes or commands the aircraft.
    """
    if type(max_m) not in (int,float) or not 0 < max_m <= 655.34:
        raise ValueError("Enter a positive scanner range up to 655.34 m.")
    if not isinstance(limits,Envelope):
        raise ValueError("Choose the tested aircraft limits.")
    if generated.margin_m != limits.margin_m or generated.radius_m != limits.radius_m:
        raise ValueError("Use the margin and turn radius from the generated route.")
    legs = tuple((*p,generated.altitude_m) for p in (generated.takeoff,*generated.route.points))
    screen = Screen(generated.area,legs,limits)
    bounds = tuple(_chord_bound(screen.xy,s,limits) for s in range(2,len(legs)))
    required = min(bounds,default=math.inf)
    count = sum(value < max_m for value in bounds)
    gate = limits.trigger_m + limits.margin_m
    if math.isinf(required):
        message = ("No eligible alternate on any nominal leg, even with unlimited range. "
                   "Check route geometry and turn space.")
    else:
        explanation = (f"The trigger and margin alone require more than {gate:g} m. "
                       if max_m <= gate else "")
        message = (f"At {max_m:g} m, {count} of {len(bounds)} nominal legs pass the range screen. "
                   f"{explanation}The best case needs over {math.floor(required*10)/10:.1f} m. "
                   "A pass does not establish clearance.")
    return Fit(count,len(bounds),required,message,gate,limits.lead_m,bounds)
