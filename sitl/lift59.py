"""Offline level-turn lift screening on the archived 5.7 B PX4 wind traces."""
import argparse
import json
from pathlib import Path

import numpy as np

if __package__:
    from . import airframe59 as frame, study58 as wind
else:
    import airframe59 as frame
    import study58 as wind

read, digest, require = wind.read, wind.digest, wind.require
HERE = Path(__file__).resolve().parent
ARCHIVE = HERE/'lift59.json'


def peak_roll(attitude, t):
    """Highest absolute estimated roll in each airspeed interval, including edges."""
    clock=np.asarray(attitude['timestamp_sample'],dtype=np.int64)
    require(clock.size>1 and np.all(np.diff(clock)>0), 'Invalid attitude timeline')
    indices=np.searchsorted(clock,t,side='right')-1
    require(indices[0]>=0 and np.all(t-clock[indices]<=20000),'Missing aligned attitude')
    sl=slice(indices[0],indices[-1]+1)
    require(np.max(np.diff(clock[sl]),initial=0)<=20000 and
            np.all(np.diff(indices)>0) and
            len(np.unique(attitude['quat_reset_counter'][sl]))==1,
            'Invalid attitude gap or reset')
    q=np.array([attitude[f'q[{i}]'][sl] for i in range(4)],dtype=float)
    norm=np.linalg.norm(q,axis=0)
    require(np.all(np.abs(norm-1)<.001),'Invalid quaternion')
    w,x,y,z=q/norm
    roll=np.abs(np.arctan2(2*(w*x+y*z),1-2*(x*x+y*y)))
    require(np.all(roll<np.pi/2) and np.all(np.abs(2*(w*y-z*x))<.99999),
            'Attitude outside level-turn model')
    pos=indices-indices[0]
    return np.maximum(np.maximum.reduceat(roll,pos)[:-1],roll[pos[1:]]),roll[pos]


def windows(path):
    events=[e for e in map(json.loads,path.read_text().splitlines()) if 'phase' in e]
    def stamp(name):
        s,=(r['monotonic_s'] for r in events if r['phase']==name)
        return s
    return stamp('SURVEY CONFIRMED'),stamp('RETURN REQUESTED')


def overlap(t, observations):
    """Credit only the intersection of measured intervals and qualifying clips."""
    use=np.zeros(len(t)-1,dtype=np.int64)
    previous=None
    for begin,end in observations:
        require(begin<end and (previous is None or previous<=begin),'Overlapping or invalid clips')
        previous=end
        use+=np.maximum(0,np.minimum(t[1:],end)-np.maximum(t[:-1],begin))
    require(np.all(use<=np.diff(t)),'Overlapping clips')
    return use


def trace(folder, record):
    from pyulog import ULog
    log,=folder.glob('trial*/log/*/*.ulg')
    path=log.parents[2]/'sortie.jsonl'
    require(digest(log)==record['ulog_sha256'] and digest(path)==record['sortie_sha256'],
            'Changed reference log')
    start,end=windows(path)
    stream=ULog(str(log),message_name_filter_list=['airspeed_validated','vehicle_attitude'])
    air=stream.get_dataset('airspeed_validated').data
    audit=wind.speed_audit.samples(air,start,end)
    require(audit['count']==record['air_samples'] and audit['min_mps']==record['min_mps']
            and audit['max_mps']==record['max_mps'] and audit['max_gap_ms']<=150,
            'Invalid calibrated airspeed evidence')
    stamps=np.asarray(air['timestamp'],dtype=np.int64)
    keep=(stamps>=round(start*1e6))&(stamps<=round(end*1e6))
    t=stamps[keep]
    speeds=air['calibrated_airspeed_m_s'][keep].astype(float)
    roll,at_sample=peak_roll(stream.get_dataset('vehicle_attitude').data,t)
    periods=[]
    if record['mode'] in wind.clips.MODES:
        timeline,goal=wind.clips.guidance_review.read(path)
        intervals=wind.clips.observation60.segments(timeline,goal,tolerance=5.,minimum_s=5.)
        require(goal==55 and intervals['qualified_s']==record['qualified_s'],'Changed observation')
        anchor=timeline[0]['t']
        periods=[(round((anchor+x['start_s'])*1e6),round((anchor+x['end_s'])*1e6))
                 for x in intervals['clips'] if x['qualifies']]
    return dict(dt=np.diff(t),clips=overlap(t,periods),roll=roll,at_sample=at_sample,speeds=speeds,
                metadata=dict(mode=record['mode'],wind=record['wind'],
                              window_s=round(end-start,6),samples=len(t),
                              max_bank_deg=round(float(np.degrees(roll.max())),3)))


def seconds(us):
    return round(int(us)/1.e6,6)


def measure(trace, level):
    # The existing lift floor is proportional to sqrt(load factor).
    dt,clips=trace['dt'],trace['clips']
    speeds=trace['speeds']
    slower=np.minimum(speeds[:-1],speeds[1:])
    flat=slower>=level
    observed=speeds>=level/np.sqrt(np.cos(trace['at_sample']))
    turning=slower>=level/np.sqrt(np.cos(trace['roll']))
    mixed=(observed[:-1]|observed[1:])&~turning
    return dict(mixed_s=seconds(dt[mixed].sum()),samples_meeting=int(observed.sum()),
                evaluated_s=seconds(dt.sum()),level_s=seconds(dt[flat].sum()),
                bank_s=seconds(dt[turning].sum()),clip_s=seconds(clips.sum()),
                clip_bank_s=seconds(clips[turning].sum()))


def totals(rows):
    summed={k:round(sum(r[k] for r in rows),6) for k in rows[0]}
    def pct(a,b):
        return round(100*summed[a]/summed[b],3) if summed[b] else None
    return dict(**summed,level_pct=pct('level_s','evaluated_s'),
                bank_pct=pct('bank_s','evaluated_s'),clip_bank_pct=pct('clip_bank_s','clip_s'))


def screen(config,catalog,traces):
    frame.validate(config)
    scenarios=[]
    for entry in config['airframes']:
        model=frame.aircraft(catalog,entry,config['tail_chord_m'])
        for polar in config['polar']:
            level=frame.lift_floor(model,polar,0.)
            rows=[measure(t,level) for t in traces]
            groups={k:totals([r for t,r in zip(traces,rows)
                              if (t['metadata']['mode']=='blocked_return')==blocked])
                    for k,blocked in [('tracking',False),('return_only',True)]}
            scenarios.append(dict(airframe=entry['name'],polar=polar['name'],mass_kg=model['mass_kg'],
                                  mass_ok=model['mass_ok'],cg_ok=model['cg_ok'],level_mps=round(level,6),
                                  **groups,bank_s_by_flight=[r['bank_s'] for r in rows]))
    return dict(flights=[dict(**t['metadata'],evaluated_s=seconds(t['dt'].sum()),
                              clip_s=seconds(t['clips'].sum())) for t in traces],scenarios=scenarios)


def collect(directory,profile,catalog):
    reference=read(wind.REFERENCE)
    wind.check_reference(reference)
    traces=[trace(directory/f'case-{i:02d}',row) for i,row in enumerate(reference['attempts'],1)]
    return dict(scope='Simulated samples and assumed steady lift only',
                reference_sha256=digest(wind.REFERENCE),profile_sha256=digest(profile),
                catalog_sha256=digest(catalog),**screen(read(profile),read(catalog),traces))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    parser.add_argument('--profile',type=Path,default=frame.PROFILE)
    parser.add_argument('--catalog',type=Path,default=frame.parts55.CATALOG)
    args=parser.parse_args()
    print(json.dumps(collect(args.directory,args.profile,args.catalog),indent=2,allow_nan=False))
