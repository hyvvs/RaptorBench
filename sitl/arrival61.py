"""Compare measured PX4 travel with the 6.1 model. This audit never regrades a case."""
import argparse
import json
from pathlib import Path
import sys
import math
import numpy as np

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
import trials61 as trials
from campaign61 import read, check, digest

FILE=HERE/'arrival61.json'
TOPIC='vehicle_local_position_groundtruth'


def interval(t,v,speed,eas):
    """Check all measured distances and times up to the 34 m horizon.

    Integrate the measured horizontal speeds, then evaluate the model
    forwards rather than inverting distance to find arrival time. The
    speed associated with a delay distance can contribute only once
    that distance has been reached. Use the actual first 0.35 s of
    travel for the delay and keep the full speed floor in the first second.
    """
    check(len(t)==len(v) and len(t)>1 and t[0]==0. and np.all(np.diff(t)>0.)
          and np.max(np.diff(t))<=.100001 and np.isfinite(v).all() and np.all(v>0)
          and all(math.isfinite(x) and x>0 for x in (speed,eas)), 'Missing travel evidence')
    s=np.r_[0.,np.cumsum(np.diff(t)*(v[1:]+v[:-1])*.5)]
    stop=min(t[-1],float(np.interp(34.,s,t)))
    times=np.r_[t[(t>0.)&(t<stop)],stop]
    # Also check the right limit where the lower bound changes discontinuously.
    if stop>1.:
        times=np.union1d(times,[np.nextafter(1.,np.inf)])
    distances=np.interp(times,t,s)
    floor=max(.1,speed+9.1-eas)
    if stop>=.35:
        v0=max(speed-.2,float(np.interp(.35,t,s))/.35,floor)
    else:
        v0=max(speed-.2,floor)
    elapsed=np.minimum(times,(v0-floor)/1.5)
    lower=elapsed*(v0-.75*elapsed)+floor*(times-elapsed)
    slow=np.where(times<=1.,times*floor,lower)
    # The upper bound uses the same constant ground speed limit as the flight.
    excess=np.maximum(slow-distances,distances-23.*times)
    result=dict(complete=bool(s[-1]>=34.),samples=len(times),
                max_excursion_m=round(max(0.,float(excess.max())),5),
                mean_speed_mps=round(float(distances[-1]/stop),5))
    # Keep the first discrepant sample and the signed cause separately
    # from the command time. The aircraft may already have passed the point.
    if result['max_excursion_m']>0:
        j=int(np.argmax(excess))
        result.update(first_outside_s=round(float(times[excess>0][0]),6),
                      peak_at_s=round(float(times[j]),6),
                      peak_side='slow' if slow[j]>distances[j] else 'fast')
    return result


def inspect(work,r):
    from pyulog import ULog
    log,=(work/'log').glob('*/*.ulg')
    check(digest(log)==r['ulog_sha256'] and digest(work/'sortie.jsonl')==r['trace'],'Unrecognized log')
    d=ULog(str(log),message_name_filter_list=[TOPIC]).get_dataset(TOPIC).data
    time=d['timestamp'].astype(float)*1.e-6
    v=np.hypot(d['vx'].astype(float),d['vy'].astype(float))
    check(len(time)>1 and np.all(np.diff(time)>0.),'Unordered PX4 clock')
    point=r['fixture']
    result=[]
    with (work/'sortie.jsonl').open() as stream:
        for row in map(json.loads,stream):
            if (not point or not row.get('feedback',{}).get('crossing_braking_model')
                    or row.get('sent_s') is None or not 0<=row['sent_s']-point['t']<=8.):
                continue
            stamp=row['sent_s']
            p=row['pose']
            mask=(time>stamp)&(time<=stamp+8.)
            item=dict(offset_s=round(stamp-point['t'],6))
            if time[0]<=stamp and mask.any():
                start=np.searchsorted(time,stamp,side='right')
                check(time[start]-time[start-1]<=.100001,'Gap at start of travel evidence')
                item.update(interval(np.r_[0.,time[mask]-stamp],
                                     np.r_[np.interp(stamp,time,v),v[mask]],
                                     math.hypot(p['east_mps'],p['north_mps']),p['eas']))
            result.append(item)
    return result


def incident(work,r):
    """Keep the original reason for withholding guidance before any return check."""
    trace=work/'sortie.jsonl'
    check(digest(trace)==r['trace'],'Unrecognized command stream')
    point=r['fixture']
    if not point:
        return []
    events=[]
    vision=None
    with trace.open() as stream:
        for row in map(json.loads,stream):
            dt=row['monotonic_s']-point['t']
            if not 0<=dt<=8. or 'vision' not in row:
                continue
            why=row.get('rejected')
            if row['vision']==vision and not why:
                continue
            vision=row['vision']
            decision=row.get('route_review',{})
            events.append(dict(offset_s=round(dt,6),vision=vision,withheld=why,
                               candidates=decision.get('candidates_checked'),
                               vetoes=decision.get('turn_vetoes')))
    return events


def validate_incidents(data,incidents):
    failed={r['ulog_sha256'] for r in trials.index(data).values() if not trials.verified(r)}
    check(set(incidents)==failed,'Incidents do not match unverified flights')
    for series in incidents.values():
        last=-1.
        for event in series:
            check(0<=event['offset_s']<=8 and last<=event['offset_s'],'Invalid event clock')
            last=event['offset_s']
            if event['vetoes']:
                check(event['withheld'] and all(isinstance(i,int) and i>0 for i in event['vetoes'].values())
                      and sum(event['vetoes'].values())==event['candidates'],'Inconsistent turn vetoes')


def summarize(data,tracks):
    check(set(tracks)==trials.logset(data),'Missing crossing')
    windows=[w for group in tracks.values() for w in group]
    for group in tracks.values():
        last=-1.
        for w in group:
            check(last<w['offset_s']<=8.,'Invalid window')
            last=w['offset_s']
            if 'complete' in w:
                check(isinstance(w['complete'],bool) and w['samples']>=1 and
                      math.isfinite(w['mean_speed_mps']) and 0<w['mean_speed_mps']
                      and 0<=w['max_excursion_m']<float('inf'),'Invalid travel result')
    checked=[w for w in windows if 'complete' in w]
    exceptions=[]
    for r in trials.index(data).values():
        closest=r['review']['closest_s'] if r['review'] else None
        for w in tracks[r['ulog_sha256']]:
            if w.get('max_excursion_m',0.)<=0:
                continue
            check(0<=w['first_outside_s']<=w['peak_at_s']<=8 and
                  w['peak_side'] in ('slow','fast'),'Invalid excursion timing')
            exceptions.append((closest,w))
    return dict(logs=len(tracks),enabled=sum(bool(v) for v in tracks.values()),
                requests=len(windows),checked=len(checked),complete=sum(w['complete'] for w in checked),
                partial=sum(not w['complete'] for w in checked),
                outside=len(exceptions),slow=sum(w['peak_side']=='slow' for _,w in exceptions),
                no_closest=sum(t is None for t,w in exceptions),
                before_or_at_closest=sum(t is not None and w['offset_s']+w['first_outside_s']<=t
                                         for t,w in exceptions),
                maximum_excursion_m=max((w['max_excursion_m'] for w in checked),default=None))


def verify(data,file=FILE):
    archive=read(file)
    validate_incidents(data,archive['incidents'])
    result=summarize(data,archive['windows'])
    check(archive['summary']==result,'Outdated travel report')
    return result


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--root',type=Path,help='Campaign directory with original crossing logs')
    cli.add_argument('--archive',type=Path,default=trials.REPEATS,help='Crossing archive')
    cli.add_argument('--travel',type=Path,default=FILE,help='Travel archive to check')
    args=cli.parse_args()
    data=trials.audit(args.archive)
    if args.root:
        raw={r['ulog_sha256']:inspect(args.root/batch/f"case-{r['case']['id']}"/'trial',r)
             for batch,rows in data['crossings'].items() for r in rows}
        incidents={r['ulog_sha256']:incident(args.root/batch/f"case-{r['case']['id']}"/'trial',r)
                   for batch,rows in data['crossings'].items() for r in rows if not trials.verified(r)}
        validate_incidents(data,incidents)
        report=dict(windows=raw,summary=summarize(data,raw),incidents=incidents)
    else:
        report=verify(data,args.travel)
    print(json.dumps(report,allow_nan=False,sort_keys=True,separators=(',',':')))
