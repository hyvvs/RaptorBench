"""Audit the two stationary reflectors in the vertical SIH exercise.

Commands, the PX4 longitudinal setpoints and SIH ground truth are distinct
records on the same simulated clock. Only the last measures flown clearance.
"""
import json
import math
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'app'))
from survey_map import _plane


_PROJECT = _plane((47.397742,8.545594))
# mission.limits() in this fixture uses 3 m horizontal margin, 4 m half
# height, and 1 m uncertainty. Apply the allowance in both dimensions.
_RADIAL, _VERTICAL = 3.+1., 4.+1.


def _require(test,reason):
    if not test:
        raise ValueError(reason)


def _series(log,topic,fields,start,end):
    """Keep contiguous measured samples bracketing the exercise."""
    data=log.get_dataset(topic).data
    columns=[data[k] for k in ('timestamp',*fields)]
    _require(len(set(map(len,columns)))==1,f'Incomplete {topic} columns')
    samples=[(int(t)/1e6,*map(float,values)) for t,*values in zip(*columns)
             if start-.35<=int(t)/1e6<=end]
    _require(samples and samples[0][0]<start and samples[-1][0]>=end-.3
             and all(0<b[0]-a[0]<=.3 for a,b in zip(samples,samples[1:]))
             and all(math.isfinite(x) for sample in samples for x in sample),
             f'Incomplete {topic} evidence')
    return samples


def _encounter(point,action,commands,setpoints,truth):
    sign=1 if action=='CLIMB' else -1
    start=point['monotonic_s']
    first_alt=next(alt for t,x,y,alt in reversed(truth) if t<=start)
    measurements=[]
    for t,x,y,alt in truth:
        if t<start:
            continue
        horizontal=math.hypot(x-point['east_m'],y-point['north_m'])
        vertical=abs(alt-point['altitude_amsl_m'])
        _require(horizontal>_RADIAL or vertical>_VERTICAL,
                 f'{action} reflector inside the padded aircraft volume at {t:.3f} s')
        measurements.append((t,horizontal,vertical,math.hypot(horizontal,vertical),alt))

    # Isolate this pass from subsequent turns and the flight home. Each point
    # appears 41.5 m ahead. At fixture speed the first pass takes about 3 s.
    approach=[p for p in measurements if p[0]<=min(start+7.,commands[-1]['sent_s'])]
    _require(len(approach)>5,f'Missing {action} approach')
    closest=min(approach,key=lambda p:p[1])
    stop=closest[0]
    _require(start<stop<approach[-1][0] and closest[1]<approach[0][1],
             f'No complete {action} pass')
    response=closest[4]-first_alt
    _require(sign*response>.05,
             f'No SIH altitude response on {action} approach ({response:+.3f} m)')

    actions=[r for r in commands if start<=r['sent_s']<=stop
             and r['feedback']['vertical_action']==action]
    _require(actions,f'Missing {action} request before closest approach')
    before=next(v for t,v,eas in reversed(setpoints) if t<start)
    # Require the obstacle response in the independent uORB stream. An
    # unrelated later altitude trend cannot stand in for the actual request.
    observed=[v-before for t,v,eas in setpoints if start<=t<=stop
              and any(0<=t-r['sent_s']<=.15 and abs(v-r['command']['altitude'])<.005
                      and abs(eas-r['command']['eas'])<.005 for r in actions)]
    _require(observed and max(sign*x for x in observed)>.05,
             f'Missing matching PX4 {action} altitude change')
    return dict(action=action,appearance_s=round(point['elapsed_s'],3),
                requests_before_pass=len(actions),
                first_request_delay_s=round(actions[0]['sent_s']-start,3),
                matching_px4_samples=len(observed),
                px4_altitude_change_m=round(max(observed,key=lambda x:sign*x),3),
                sih_altitude_at_appearance_m=round(first_alt,3),
                sih_altitude_change_at_pass_m=round(response,3),
                seconds_to_pass=round(stop-start,3),
                horizontal_at_pass_m=round(closest[1],3),
                vertical_at_pass_m=round(closest[2],3),
                slant_at_pass_m=round(closest[3],3),
                truth_samples_since_appearance=len(measurements),
                nearest_horizontal_m=round(min(p[1] for p in measurements),3),
                nearest_vertical_m=round(min(p[2] for p in measurements),3),
                nearest_slant_m=round(min(p[3] for p in measurements),3))


def report(work,log):
    """Return JSON-ready metrics or reject an incomplete or failed exercise."""
    work=Path(work)
    points=json.loads((work/'obstacles.json').read_text())
    _require(len(points)==2,'Expected two vertical test points')
    for p,(start,offset) in zip(points,((20.,-4.5),(65.,4.5))):
        _require(all(math.isfinite(p[k]) for k in ('east_m','north_m','altitude_amsl_m',
                                                   'monotonic_s','elapsed_s','offset_m'))
                 and p['offset_m']==offset and start<=p['elapsed_s']<start+.25,
                 'Incorrect vertical fixture geometry or timing')
    _require(abs((points[1]['monotonic_s']-points[0]['monotonic_s'])-
                 (points[1]['elapsed_s']-points[0]['elapsed_s']))<1e-5,
             'Inconsistent reflector clocks')
    with (work/'sortie.jsonl').open() as stream:
        commands=[r for line in stream if (r:=json.loads(line)).get('bridge')=='ACTIVE']
    start=points[0]['monotonic_s']
    _require(commands and commands[0]['sent_s']<start
             and commands[-1]['sent_s']>points[1]['monotonic_s']+4.
             and all(0<b['sent_s']-a['sent_s']<=.35 for a,b in zip(commands,commands[1:])),
             'Incomplete vertical guidance history')
    for previous,row in zip(commands,commands[1:]):
        if row['feedback']['vertical_action']:
            _require(row['command']['state']=='AVOID'
                     and 0<row['command']['eas']<=previous['command']['eas']+1e-6,
                     'Missing avoidance or increased speed request during vertical action')
    end=commands[-1]['sent_s']
    setpoints=_series(log,'fixed_wing_longitudinal_setpoint',('altitude','equivalent_airspeed'),start,end)
    topic='vehicle_global_position_groundtruth'
    times=log.get_dataset(topic).data['timestamp']
    _require(len(times) and int(times[-1])/1e6>=end,'Missing SIH truth through survey end')
    truth=[(t,*_PROJECT((lat,lon),'SIH truth'),alt) for t,lat,lon,alt in
           _series(log,topic,('lat','lon','alt'),start,int(times[-1])/1e6)]
    return dict(padded_horizontal_m=_RADIAL,padded_half_height_m=_VERTICAL,
                measured_overlaps=0,speed_increase_requests=0,
                encounters=[_encounter(point,action,commands,setpoints,truth)
                            for point,action in zip(points,('CLIMB','DESCEND'))])
