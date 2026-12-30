"""Seeded offline Livox Driver 2 message replay. No ROS runtime or vehicle IO.

The ray grid deliberately includes both dense controls and a between-ray miss.
The sensor pattern and attenuation curves are experimental inputs, not specs.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np

_APP = str(Path(__file__).resolve().parents[1] / "app")
if _APP not in sys.path:
    sys.path.insert(0, _APP)
import horizon_scan as scan
import livox_input as livox

SCENES = ("reference", "blind_sector", "low_signal", "ridge", "pole",
          "canopy", "wire", "wire_gap", "overhang", "open_sky")
WEATHER = ("clear", "mist", "rain")
EVENTS = ("steady", "sequence_gap", "stale", "clock_replay", "changed_publisher",
          "incomplete", "late_delivery", "wrong_id")
EXPECTATIONS = {
    "reference": "all sectors supported beyond 27 m",
    "blind_sector": "no forward support, other sectors supported",
    "low_signal": "tagged returns retained, no positive support",
    "ridge": "terrain contact restricts forward horizon",
    "pole": "pole restricts forward horizon",
    "canopy": "foliage restricts forward horizon",
    "wire": "wire return restricts forward horizon",
    "wire_gap": "wire between rays missed, no forward support",
    "overhang": "level band excludes overhead contact, upper band includes it",
    "open_sky": "no positive support without returns",
}
_FRAME, _ID, _GID = "livox_frame", 17, b"offline-livox"
_SPAN_NS = 95_000_000
_OPTIONS = dict(max_m=30., half_height_m=.85, cell_m=2., uncertainty_m=.15, start_m=10.)


@dataclass(frozen=True)
class Sweep:
    flu: np.ndarray
    tags: np.ndarray
    roll: float
    pitch: float
    intersections: int
    echoes: int


def _rays(rng, scene):
    """Uniform native fan. Apply independent pose before testing intersections."""
    tilted = scene in ("ridge", "pole", "canopy")
    roll, pitch = (map(float, rng.uniform(-.04, .04, 2)) if tilted else (0., 0.))
    phase = rng.uniform(-.08, .08) if tilted else .625
    angles = np.radians(np.arange(0., 360., 1.25) + phase)
    slopes = np.linspace(-.16, .16, 13)
    az, slope = (a.ravel() for a in np.meshgrid(angles, slopes, indexing="ij"))
    flu = np.column_stack((np.cos(az), -np.sin(az), slope))
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    # Sensor forward/left/up to level forward/right/up. Parameter t is
    # horizontal range in the sensor frame, before attitude is applied.
    level = flu @ np.array([[cp, 0., sp], [-sp*sr, -cr, cp*sr], [-sp*cr, sr, cp*cr]])
    return flu, level.T, roll, pitch


def _entry(a, b, c):
    """First positive root of a*t² - 2*b*t + c for an external origin."""
    disc = b*b-a*c
    t = c/(b+np.sqrt(np.maximum(0., disc)))
    return np.where((disc >= 0.) & (b > 0.), t, np.inf)


def _intersect(rng, scene, x, y, z):
    # The fixture has a 40 m cylindrical backdrop. Natural scenes have
    # open sky and a flat floor 8 m below the origin.
    fixture = scene in ("reference", "blind_sector", "low_signal", "overhang")
    distance = 40./np.hypot(x, y) if fixture else np.where(z < 0., -8./z, np.inf)
    hit = np.full_like(distance, np.inf)
    reflectivity = .65
    if scene == "blind_sector":
        distance[np.abs(np.arctan2(y, x)) <= math.radians(8.)] = np.inf
    elif scene == "low_signal":
        reflectivity = .015
    elif scene == "ridge":
        # A steep bank rising in front of the instrument.
        hit = np.where(.36*x > z, 6./(.36*x-z), np.inf)
        reflectivity = .4
    elif scene == "pole":
        hit = _entry(x*x+y*y, 15.*x, 15.**2-.17**2)
        hit[np.abs(z*hit) > 3.] = np.inf
        reflectivity = .20
    elif scene == "canopy":
        scale = np.array([2.4, 2., 2.8])[:, None]
        center = np.array([18., 0., 1.6])[:, None]/scale
        v = np.stack((x,y,z))/scale
        hit = _entry(np.sum(v*v, axis=0), np.sum(v*center, axis=0), np.sum(center**2)-1.)
        # Gaps between leaves and variable penetration into foliage.
        hit += rng.uniform(0., .45, len(x))
        hit[rng.random(len(x)) < .35] = np.inf
        reflectivity = .25
    elif scene in ("wire", "wire_gap"):
        height = 0. if scene == "wire" else .21
        hit = _entry(x*x+z*z, 17.*x+height*z, 17.**2+height**2-.025**2)
        hit[np.abs(y*hit) > 5.] = np.inf
        reflectivity = .15
    elif scene == "overhang":
        t = 18./x
        hit = np.where((t > 0.) & (np.abs(t*y) <= 5.) & (t*z >= 1.7), t, np.inf)
    elif scene == "open_sky":
        distance[:] = np.inf
    near = hit < distance
    return np.minimum(hit, distance), near, np.where(near | (scene == "low_signal"), reflectivity, .65)


def _sweep(rng, scene, weather):
    flu, level, roll, pitch = _rays(rng, scene)
    with np.errstate(divide="ignore", invalid="ignore"):
        t, hit, albedo = _intersect(rng, scene, *level)
    slant_factor = np.linalg.norm(flu, axis=1)
    length = t*slant_factor
    attenuation, noise = {"clear": (.001, .012), "mist": (.011, .026),
                          "rain": (.017, .045)}[weather]
    signal = albedo*np.exp(-2.*attenuation*length)
    # Dropouts are exact nulls. Low-signal echoes are tagged and can veto
    # clearance. Dense controls omit random beam loss to isolate coverage.
    natural = scene in ("ridge", "pole", "canopy", "wire", "wire_gap")
    dropout = .2*np.clip(1.-signal/.28, 0., 1.) if natural else 0.
    keep = (length < 45.) & (rng.random(len(t)) >= dropout)
    tags = np.where(keep & (signal < .10), 1, 0).astype(np.uint8)
    measured = length + np.clip(rng.normal(0., noise, len(t)), -.13, .13)
    flu *= np.where(keep, measured/slant_factor, 0.)[:, None]
    return Sweep(flu, tags, roll, pitch, int(np.count_nonzero(hit & (length < 45.))),
                 int(np.count_nonzero(hit & keep)))


def _points(sweep):
    n = len(sweep.tags)
    return [SimpleNamespace(x=x, y=y, z=z, tag=int(tag), offset_time=i*_SPAN_NS//(n-1))
            for i, ((x,y,z), tag) in enumerate(zip(sweep.flu.tolist(), sweep.tags))]


def _message(points, index):
    ns = 1_000_000_000 + index*100_000_000
    sec, nano = divmod(ns, 1_000_000_000)
    header = SimpleNamespace(frame_id=_FRAME, stamp=SimpleNamespace(sec=sec, nanosec=nano))
    return SimpleNamespace(header=header, lidar_id=_ID, timebase=ns, points=points, point_num=len(points))


def _read(stream, time):
    try:
        return stream.snapshot(time), ""
    except ValueError as exc:
        return None, str(exc)


def _transport(stream, previous, points, event):
    """After two good scans, perturb transport and check latch or restart."""
    message = _message(points, 1 if event == "clock_replay" else 2)
    sequence = 4 if event == "sequence_gap" else 3
    gid = b"other" if event == "changed_publisher" else _GID
    if event == "incomplete":
        message.point_num += 1
    if event == "wrong_id":
        message.lidar_id += 1
    delay = .5 if event == "late_delivery" else .005
    stream.put(message, 100.2, gid, delay, sequence)
    current, error = _read(stream, 100.6 if event == "stale" else 100.21)
    if event == "steady":
        if current is None:
            return False
        scan.continuity(previous, current)
        return current.generation == previous.generation
    if current is not None:
        return False
    if event in ("sequence_gap", "stale"):
        # On a sequence gap the initial post-gap frame is already buffered.
        first = 7 if event == "stale" else 3
        stream.put(_message(points, first), 100.+first/10, _GID, .005, sequence+1)
        if event == "stale":
            if _read(stream, 100.71)[0] is not None:
                return False
            stream.put(_message(points, 8), 100.8, _GID, .005, sequence+2)
        new, _ = _read(stream, 100.81 if event == "stale" else 100.31)
        if new is None or new.generation == previous.generation:
            return False
        try:
            scan.continuity(previous, new)
        except ValueError:
            return True
        return False
    # A clock reversal, malformed source or transport fault must stay latched.
    stream.put(_message(points, 3), 100.3, _GID, .005, sequence+1)
    return bool(stream.fatal) and _read(stream, 100.31) == (None, error)


def _check(scene, ev, sweep):
    forward = ev.ranges[0]
    hit = ev.hits[0]
    hazard = None
    if scene == "reference":
        ok = ev.known == 72 and min(ev.ranges) > 27.
    elif scene == "blind_sector":
        ok = forward == 0. and hit is None and ev.ranges[36] > 27.
    elif scene == "low_signal":
        ok = ev.known == 0 and hit is not None and ev.review.tagged == ev.review.total
    elif scene == "open_sky":
        ok = ev.known == 0 and ev.nearest_m is None and ev.review.nulls == ev.review.total
    elif scene == "wire_gap":
        hazard = "missed"
        ok = sweep.intersections == 0 and forward == 0. and hit is None
    else:
        bounds = {"ridge": (9., 20.), "pole": (14., 16.), "canopy": (15., 20.),
                  "wire": (16., 18.), "overhang": (17., 19.)}
        low, high = bounds[scene]
        seen = sweep.echoes > 0 and hit is not None and low < hit < high
        hazard = "seen" if seen else "missed"
        ok = seen and forward < hit
        if scene == "overhang":
            base, above = scan.layer(ev, 0.), scan.layer(ev, 2.)
            ok = ok and base.hits[0] > 30. and above.hits[0] == hit
    return ok, hazard


def audit(seed):
    """Return one deterministic result. The first 240 seeds cover the matrix."""
    if type(seed) is not int or seed < 0:
        raise ValueError("A nonnegative integer seed is required.")
    rng = np.random.default_rng(seed)
    scene = SCENES[seed % len(SCENES)]
    profile = seed//len(SCENES)
    weather = WEATHER[profile % len(WEATHER)]
    event = EVENTS[profile//len(WEATHER) % len(EVENTS)]
    result = dict(seed=seed, scene=scene, weather=weather, event=event,
                  outcome="FAIL", expectation=EXPECTATIONS[scene], hazard=None)
    stream = livox._Stream(_FRAME, _ID)
    first = _points(_sweep(rng, scene, weather))
    sweep = _sweep(rng, scene, weather)
    second = _points(sweep)
    try:
        stream.put(_message(first, 0), 100., _GID, .005, 1)
        previous = stream.latest
        waiting = previous is not None and _read(stream, 100.01)[0] is None
        stream.put(_message(second, 1), 100.1, _GID, .005, 2)
        current = stream.snapshot(100.11)
        scan.continuity(previous, current)
        ev = scan.evidence(current, roll=sweep.roll, pitch=sweep.pitch, now=100.11, **_OPTIONS)
        coverage, hazard = _check(scene, ev, sweep)
        transport = _transport(stream, current, second, event)
        result["hazard"] = hazard
        result["evidence"] = dict(known=ev.known, nulls=ev.review.nulls, tagged=ev.review.tagged,
                                  forward_m=round(ev.ranges[0], 3),
                                  contact_m=None if ev.hits[0] is None else round(ev.hits[0], 3),
                                  intersections=sweep.intersections, returns=sweep.echoes,
                                  startup=waiting, coverage=coverage, transport=transport)
        if waiting and coverage and transport:
            result["outcome"] = "PASS"
    except ValueError as exc:
        result["evidence"] = {"error": str(exc)}
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--count", type=int, default=1)
    args = parser.parse_args()
    if args.seed < 0 or args.count < 1:
        parser.error("Use a nonnegative seed and positive count.")
    failed = False
    for seed in range(args.seed, args.seed + args.count):
        row = audit(seed)
        failed |= row["outcome"] == "FAIL"
        print(json.dumps(row, allow_nan=False, separators=(",", ":")))
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())
