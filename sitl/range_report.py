"""Audit synthetic bird separation in a PX4 SIH trial at camera capture times.

The fixture generates observations against the aircraft's navigation estimate.
For an independent aircraft position, interpolate PX4's simulator truth log in
the same local frame. Both series describe synthetic geometry. No real stereo
camera performance can be inferred from them.
"""
import argparse
from bisect import bisect_left
from collections import Counter
import json
import math
from pathlib import Path
from statistics import fmean
import sys

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'app'))
from survey_map import _plane
if __package__:
    from .long_survey import displacement
else:
    from long_survey import displacement


def _stats(values,goal):
    """One vote per sample. P95 uses the nearest rank, including small samples."""
    if not values:
        return {'samples':0}
    if not all(0.<x<math.inf for x in values):
        raise ValueError('Missing or invalid separation')
    err=[x-goal for x in values]
    absolute=sorted(map(abs,err))
    return dict(samples=len(values),min_m=round(min(values),3),max_m=round(max(values),3),
                signed_error_m=round(fmean(err),3),mae_m=round(fmean(absolute),3),
                rmse_m=round(math.sqrt(fmean(e*e for e in err)),3),
                p95_abs_error_m=round(absolute[math.ceil(.95*len(values))-1],3),
                max_abs_error_m=round(absolute[-1],3))


def _interruptions(rows):
    """Separate loss, first return of vision and first new FOLLOW request."""
    events=[]
    first=rows[0]['sent_s']
    seen=False
    outage=None
    for r in rows:
        t=r['sent_s']
        if r['vision']=='tracking':
            seen=True
            if outage is not None:
                if outage['to_vision_s'] is None:
                    outage['to_vision_s']=round(t-start,3)
                if r['command']['state']=='FOLLOW':
                    outage['to_follow_s']=round(t-start,3)
                    outage=None
        elif seen:
            if outage is None or outage['to_vision_s'] is not None:
                start=t
                outage=dict(start_s=round(t-first,3),samples=0,
                            to_vision_s=None,to_follow_s=None)
                events.append(outage)
            outage['samples']+=1
    return events


def metrics(rows,goal,reference):
    """Rows are ACTIVE requests. Reference entries before first sighting are None."""
    if not rows or len(reference)!=len(rows) or not 0<goal<math.inf:
        raise ValueError('Missing active survey or inconsistent reference')
    for i,r in enumerate(rows):
        if (not math.isfinite(r['sent_s']) or not math.isfinite(r['capture_s']) or
                r['sent_s']<r['capture_s'] or
                i and (r['sent_s']<=rows[i-1]['sent_s'] or
                       r['capture_s']<=rows[i-1]['capture_s'])):
            raise ValueError('Invalid sample times')
        seen=r['vision']=='tracking'
        c=r['command']
        if (seen!=(c['distance'] is not None) or seen!=(c['track'] is not None) or
                (seen and reference[i] is None) or (c['state']=='FOLLOW' and not seen)):
            raise ValueError('Missing or stale range or identity')
    ids=range(len(rows))
    states=[r['command']['state'] for r in rows]
    tracked=[i for i in ids if rows[i]['vision']=='tracking']
    follow=[i for i in ids if states[i]=='FOLLOW']
    def summary(indices):
        return dict(requests=len(indices),
                    observed=_stats([rows[i]['command']['distance'] for i in indices
                                     if rows[i]['vision']=='tracking'],goal),
                    sih_reference=_stats([reference[i] for i in indices
                                          if reference[i] is not None],goal))
    span=rows[-1]['sent_s']-rows[0]['sent_s']
    thirds=[[],[],[]]
    for i in follow:
        dt=rows[i]['sent_s']-rows[0]['sent_s']
        thirds[min(2,int(3*dt/span)) if span else 0].append(i)
    outages=_interruptions(rows)
    return dict(goal_m=goal,active_span_s=round(span,3),active_requests=len(rows),
                vision_counts=dict(Counter(r['vision'] for r in rows)),
                follow=summary(follow),all_tracked=summary(tracked),
                by_state={s:summary([i for i in ids if states[i]==s]) for s in dict.fromkeys(states)},
                follow_by_time_third={s:summary(x) for s,x in zip(('early','middle','late'),thirds)},
                observed_minus_reference=_stats_of_difference(
                    [rows[i]['command']['distance']-reference[i] for i in tracked]),
                interruptions=outages,recovered=sum(g['to_follow_s'] is not None for g in outages))


def _stats_of_difference(deltas):
    if not deltas:
        return dict(samples=0)
    return dict(samples=len(deltas),signed_error_m=round(fmean(deltas),3),
                mae_m=round(fmean(map(abs,deltas)),3),max_abs_error_m=round(max(map(abs,deltas)),3))


def _trajectory(target,fixture):
    """Replay mission.Synthetic in ENU with its original survey activation clock."""
    origin=np.array(target['origin_en_m'])
    velocity=np.array(target['velocity_en_mps'])
    def position(t):
        elapsed=t-target['activated_s']
        age=elapsed-target['epoch_s']
        height=target['alt_m']
        delta=velocity*age
        if fixture['weak_track']:
            turn=max(0.,elapsed-8.)
            height+=.7*math.sin(1.4*turn)
            if fixture.get('survey_seconds',12.)>12.:
                delta=displacement(velocity,elapsed,age)
            else:
                delta+=np.array([velocity[1],-velocity[0]])*.012*turn*turn
        experiment=fixture.get('experiment',{})
        if experiment.get('camera'):
            from camera_loop55 import movement
            along,side,up=movement(elapsed,experiment['seed'])
            unit=velocity/np.linalg.norm(velocity)
            delta=delta+unit*along+np.array([unit[1],-unit[0]])*side
            height+=up
        return (*map(float,origin+delta),height)
    return position


def _reconstruct(events,fixture):
    """Older fixtures did not persist target.json. Require an exact replay match.

    SURVEY CONFIRMED trails the actual ACTIVE transition. Identify the 5 ms
    SIH activation tick between READY and ACTIVE from post-turn measurements.
    Some planner poses are newer than the poses used to render the camera,
    so require a majority of agreeing frames rather than fitting a new path.
    """
    tracked=[r for r in events if r.get('bridge')=='ACTIVE' and
             r['vision']=='tracking' and r['command']['distance'] is not None]
    if not tracked or not math.isclose(tracked[0]['command']['distance'],58.,abs_tol=1.e-6):
        raise ValueError('Cannot identify the initial synthetic target')
    p=tracked[0]['pose']
    direction=np.array([math.sin(p['yaw']),math.cos(p['yaw'])])
    right=np.array([direction[1],-direction[0]])
    first=tracked[0]['capture_s']
    start=max(r['sent_s'] for r in events if r.get('bridge')=='READY')
    end=min(r['sent_s'] for r in events if r.get('bridge')=='ACTIVE')
    if not 0<end-start<=.25:
        raise ValueError('Invalid activation window')
    checks=[r for r in tracked if not fixture['weak_track'] or r['capture_s']>end+8.]
    candidates=[]
    for tick in range(math.ceil(start*200-1.e-6),math.floor(end*200+1.e-6)+1):
        activation=tick/200.
        target=dict(activated_s=activation,epoch_s=first-activation,alt_m=p['alt'],
                    origin_en_m=[p['east'],p['north']]+58.*direction,
                    velocity_en_mps=12.5*direction+1.5*right)
        position=_trajectory(target,fixture)
        matched=sum(abs(math.dist(position(r['capture_s']),
                                  tuple(r['pose'][k] for k in ('east','north','alt')))-
                        r['command']['distance'])<1.e-6 for r in checks)
        if matched>=3 and 2*matched>len(checks):
            candidates.append((target,matched))
        if not fixture['weak_track']:
            break  # A straight trajectory only depends on time since first sighting.
    if len(candidates)!=1:
        raise ValueError('No unique replay of synthetic measurements. Supply target.json.')
    target,matched=candidates[0]
    return target,dict(source='Reconstructed synthetic path',exact_matches=matched,
                       replay_checks=len(checks))


def _truth_interpolator(log,origin):
    data=log.get_dataset('vehicle_global_position_groundtruth').data
    times=[int(t) for t in data['timestamp']]
    if not times or any(a>=b for a,b in zip(times,times[1:])):
        raise ValueError('Invalid SIH ground truth timestamps')
    project=_plane(origin)
    points=[(*project((float(y),float(x)),'SIH aircraft'),float(z))
            for y,x,z in zip(data['lat'],data['lon'],data['alt'])]
    if len(points)!=len(times) or not all(math.isfinite(x) for p in points for x in p):
        raise ValueError('Invalid SIH ground truth positions')
    def interpolate(t):
        us=round(t*1.e6)
        i=bisect_left(times,us)
        if i<len(times) and times[i]==us:
            return points[i]
        if not 0<i<len(times) or times[i]-times[i-1]>=500000:
            raise ValueError('Missing SIH aircraft truth at capture')
        alpha=(us-times[i-1])/(times[i]-times[i-1])
        return tuple(a+(b-a)*alpha for a,b in zip(points[i-1],points[i]))
    return interpolate


def report(work,log=None):
    work=Path(work)
    events=[json.loads(line) for line in (work/'sortie.jsonl').read_text().splitlines()]
    fixture=json.loads((work/'scenario.json').read_text())
    rows=[r for r in events if r.get('bridge')=='ACTIVE']
    if fixture.get('blocked_return'):
        # This dedicated flight never introduces a bird. An empty evidence
        # set must not be interpreted as a zero-metre tracking error.
        return dict(**metrics(rows,fixture['desired_m'],[None]*len(rows)),
                    target=dict(source='No synthetic target in the search-only scenario'))
    if log is None:
        from pyulog import ULog
        logs=list(work.glob('log/*/*.ulg'))
        if len(logs)!=1:
            raise ValueError('Expected one PX4 log')
        log=ULog(str(logs[0]),message_name_filter_list=['vehicle_global_position_groundtruth'])
    start=next(r['plan']['start'] for r in events if r.get('phase')=='HAND LAUNCH REVIEW')
    aircraft=_truth_interpolator(log,start[:2])
    if (work/'target.json').exists():
        target=json.loads((work/'target.json').read_text())
        provenance=dict(source='Recorded synthetic path')
    else:
        target,provenance=_reconstruct(events,fixture)
    position=_trajectory(target,fixture)
    epoch=target['epoch_s']+target['activated_s']
    reference=[math.dist(position(t),aircraft(t)) if t>=epoch-1.e-6 else None
               for t in (r['capture_s'] for r in rows)]
    return dict(**metrics(rows,fixture['desired_m'],reference),target=provenance,
                observed_source=('Delayed simulated stereo disparity' if fixture.get('experiment',{}).get('camera')
                                 else 'Synthetic range from PX4 navigation estimate'),
                reference_source='Synthetic target and interpolated SIH aircraft truth at capture',
                weighting='Per ACTIVE request. Interruptions relative to first ACTIVE send.')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('work',type=Path)
    print(json.dumps(report(parser.parse_args().work),indent=2,allow_nan=False))
