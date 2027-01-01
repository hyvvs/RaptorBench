"""Paired, deterministic partial-echo experiments. No ROS or vehicle IO.

Each pair uses the same Driver 2 messages. The control ablates just the new
veto in the production sensor module. A veto is never counted as a return.
"""
from __future__ import annotations

import argparse
import json
import math
from unittest.mock import patch

import numpy as np
from shapely.geometry import Point

if __package__:
    from . import lidar55 as fixture
else:
    import lidar55 as fixture

# lidar55 adds the application directory, also used by the PX4 harness.
import avoidance_motion as motion
import horizon_scan as scan
import livox_input as livox

STATIC = ('partial', 'partial_tagged', 'direct', 'between_beams', 'clear',
          'one_edge', 'staggered_edges', 'aligned_opening')
MOVING = ('intermittent', 'continuous', 'stationary', 'disappeared', 'ambiguous')


def _cloud(stream, sweep, index):
    points = fixture._points(sweep)
    stream.put(fixture._message(points,index), 100.+index/10., fixture._GID,.005,index+1)
    if not index:
        return None
    now = 100.01+index/10.
    return scan.evidence(stream.snapshot(now),roll=0.,pitch=0.,now=now,**fixture._OPTIONS)


def _wire(seed, scene, weather):
    """Horizontal 5 cm wire across a noisy reflective backdrop.

    A missed wire pulse becomes a null. Other beams can still measure the
    backdrop. The independent aligned-opening control has two separate
    collinear rails, a real gap and the same missing centre pulses.
    """
    rng = np.random.default_rng(seed)
    sector = (seed*31) % 72
    theta = sector*math.tau/72
    distance = float(rng.uniform(14.,21.))
    backdrop = fixture._sweep(rng,'reference',weather)
    flu, _, _, _ = fixture._rays(rng,'reference')
    forward, left, up = flu.T
    x = forward*math.cos(theta) - left*math.sin(theta)
    y = -left*math.cos(theta) - forward*math.sin(theta)
    height = .21 if scene=='between_beams' else 0.
    depth = distance + (3.*(y>0) if scene=='staggered_edges' else 0.)
    with np.errstate(divide='ignore',invalid='ignore'):
        t = fixture._entry(x*x+up*up,depth*x+height*up,depth**2+height**2-.025**2)
    angle = np.abs(np.arctan2(y,x))
    hit = (t<35.) & (angle < math.radians(17.5)) & (scene!='clear')
    gap = hit & (angle < math.radians(7.5))
    if scene=='one_edge':
        hit &= y<0.
    if scene in ('one_edge','staggered_edges','aligned_opening'):
        hit &= ~gap
    keep = hit if scene=='direct' else hit & ~gap
    # In all partial scenes the intervening pulses are missing. Do not
    # substitute reflections from behind a contact for those missed pulses.
    if scene!='direct':
        backdrop.flu[gap] = 0.
    noise = {'clear':.012,'mist':.026,'rain':.045}[weather]
    error = np.clip(rng.normal(0.,noise,keep.sum()),-.13,.13)
    backdrop.flu[keep] = flu[keep]*(t[keep]+error)[:,None]
    backdrop.tags[keep] = int(scene=='partial_tagged')
    return backdrop, sector, distance, int(hit.sum()), int(keep.sum())


def static(seed, scene, weather):
    sweep, k, depth, intersections, returns = _wire(seed,scene,weather)
    stream = livox._Stream(fixture._FRAME,fixture._ID)
    _cloud(stream,sweep,0)
    current = _cloud(stream,sweep,1)
    # Both scans use identical levels, station tests and real measurements.
    with patch.object(scan,'_span_caps',return_value=np.full(72,np.inf)):
        original = scan.evidence(stream.snapshot(100.11),roll=0.,pitch=0.,now=100.11,
                                 **fixture._OPTIONS)
    if (original.hits!=current.hits or original.echoes!=current.echoes or
            not np.array_equal(scan.occupied(original),scan.occupied(current)) or
            any(r>old for r,old in zip(current.ranges,original.ranges))):
        raise ValueError('Veto changed observed geometry or extended support')
    return dict(seed=seed, scene=scene, weather=weather, sector=k, depth_m=round(depth,4),
                intersections=intersections, returns=returns, centre_veto=k in current.span_veto,
                original_limited=original.ranges[k]<depth,
                revised_limited=current.ranges[k]<depth,
                original_m=round(original.ranges[k],4), revised_m=round(current.ranges[k],4))


def moving(seed, scene):
    """Five fresh sweeps, with one contact absent in the fourth sweep."""
    rng = np.random.default_rng(seed)
    speed = rng.uniform(3.,8.)
    x = rng.uniform(14.,22.)
    # Force the final two returns of the ambiguity control to straddle a
    # native sector boundary so both actually reach the motion tracker.
    y = x*math.tan(math.radians(12.5))
    stream = livox._Stream(fixture._FRAME,fixture._ID)
    old, new = motion.MotionMap(), motion.MotionMap()
    count = 0
    for index in range(6):
        xyz = [[-12.,10.,0.],[40.,0.,0.]]
        if (index!=4 or scene=='continuous') and not (index==5 and scene=='disappeared'):
            right = y if scene=='stationary' else y+(5-index)*.1*speed
            if scene=='ambiguous' and index==5:
                xyz += [[x,-right+.08,0.],[x,-right-.08,0.]]
            else:
                xyz.append([x,-right,0.])
        sweep = fixture.Sweep(np.array(xyz),np.zeros(len(xyz),np.uint8),0.,0.,0,0)
        ev = _cloud(stream,sweep,index)
        if ev is None:
            continue
        echoes = [motion.Echo(f,r,.10) for f,r in ev.echoes]
        count += len(echoes)-1  # Exclude an unrelated stationary return.
        with patch.object(motion,'_bridge',return_value=()):
            old.update(ev.midpoint,echoes,ev.midpoint+.06,2.)
        new.update(ev.midpoint,echoes,ev.midpoint+.06,2.)
    crossing = Point(x,0.)
    return dict(seed=seed,scene=scene,echoes=count,
                original_crossing=old.blocks(crossing),revised_crossing=new.blocks(crossing))


def summarize(rows, names, metric):
    result = {}
    for scene in names:
        subset = [r for r in rows if r['scene']==scene]
        entry = dict(cases=len(subset),original=sum(r['original_'+metric] for r in subset),
                     revised=sum(r['revised_'+metric] for r in subset))
        if metric=='limited':
            entry['centre_vetoes'] = sum(r['centre_veto'] for r in subset)
            entry['zero_echo_cases'] = sum(r['returns']==0 for r in subset)
        result[scene] = entry
    return result


def compare():
    spans = [static(seed,scene,fixture.WEATHER[seed%3]) for seed in range(24) for scene in STATIC]
    motion_rows = [moving(seed,scene) for seed in range(24) for scene in MOVING]
    return dict(scope='Offline sensor-only tests. Same inputs with and without added vetoes.',
                static_metric='Centre sample support ends before test depth, including false vetoes.',
                motion_metric='Motion exclusion covers a later crossing at the centreline.',
                static=summarize(spans,STATIC,'limited'),moving=summarize(motion_rows,MOVING,'crossing'),
                rows=spans+motion_rows)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--rows',action='store_true',help='Include all paired cases')
    args = parser.parse_args()
    result = compare()
    if not args.rows:
        result.pop('rows')
    print(json.dumps(result,indent=2,allow_nan=False))
