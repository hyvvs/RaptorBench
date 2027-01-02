"""Compare SIH ground travel from campaign records and their original ULogs.

Example from the repository root, with the old trials in separate folders:

    python3 sitl/slide_comparison.py sitl/wind53.json runs54/report.json \
        --baseline old/trial* --candidate runs54 > slides.json

Every reported landing needs its log, including a landing that failed another
mission check. Supply either native campaign roots or individual trial folders.
The analysis reads files only and never launches or connects to PX4.
"""
import argparse
from collections import defaultdict
import hashlib
import json
import math
from pathlib import Path
from statistics import mean, median

import numpy as np

if __package__:
    from .landing_series import GROUND_AMSL, positions
    from . import landing_aim60
    from .validate import contact, require
else:
    from landing_series import GROUND_AMSL, positions
    import landing_aim60
    from validate import contact, require


def local_slide(data, land_us, first_global_us, end_global_us):
    """Measure the horizontal path from the interpolated local z=0 crossing.

    The SIH fixed-wing body can settle slightly below its nominal ground plane.
    Use the first descending crossing, not the EKF height or the delayed
    landing flag. Keep the two surrounding samples as a timing sensitivity
    check. They are sampling brackets, not statistical confidence bounds.
    """
    t=np.asarray(data['timestamp'],dtype=np.int64)
    require(np.all(np.diff(t)>0),'Unordered local truth')
    mask=t>=land_us
    t=t[mask]
    require(len(t)>2 and t[0]-land_us<=50_000 and abs(t[-1]-end_global_us)<=150_000
            and np.all(np.diff(t)<=50_000),'Missing high-rate local truth')
    x,y,z,vx,vy,ref=[np.asarray(data[k],dtype=float)[mask] for k in
                     ('x','y','z','vx','vy','ref_alt')]
    require(all(np.isfinite(v).all() for v in (x,y,z,vx,vy,ref))
            and np.all(np.abs(ref-GROUND_AMSL)<.001) and z[0]<-1,
            'Invalid SIH trajectory or reference plane')
    crossed=np.flatnonzero(z>=0)
    require(len(crossed)>0,'No local ground crossing')
    i=int(crossed[0])
    f=-z[i-1]/(z[i]-z[i-1])
    estimate=t[i-1]+f*(t[i]-t[i-1])
    require(abs(first_global_us-estimate)<=200_000,'Local and global contact timing disagree')
    tail=t>=t[-1]-500_000
    require(estimate<t[-1]-500_000 and np.min(z[tail])>=-.01 and np.ptp(z[tail])<=.01
            and np.max(np.hypot(vx[tail],vy[tail]))<=.5,'Local stop unconfirmed')
    path=np.hypot(np.diff(x),np.diff(y))
    speed=np.hypot(vx,vy)
    # Independent estimate from integrating horizontal velocity detects
    # position jumps and noisy path lengths. Only inspect the rollout.
    dt=np.diff(t)/1.e6
    integral=(speed[:-1]+speed[1:])*.5*dt
    require(np.all(np.abs(path[i-1:]-integral[i-1:])<=.01),
            'Local position and velocity disagree')
    after=float(path[i:].sum())
    before=after+float(path[i-1])
    length=after+(1-f)*path[i-1]
    return dict(local_slide_m=round(float(length),4),
                local_bracket_m=[round(after,4),round(before,4)],
                bracket_ms=round(int(t[i]-t[i-1])/1000,3),
                global_minus_local_ms=round(float(first_global_us-estimate)/1000,3),
                global_minus_local_end_ms=round(int(end_global_us-t[-1])/1000,3))


def _digest(path):
    sha=hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda:stream.read(1024*1024),b''):
            sha.update(chunk)
    return sha.hexdigest()


def _measure(folder, path, digest, record):
    from pyulog import ULog
    cfg=json.loads((folder/'scenario.json').read_text())
    mode='vertical' if cfg['vertical_test'] else 'blocked_return' if cfg['blocked_return'] else 'weak_track'
    row=dict(mode=mode,wind=cfg['wind'],ulog_sha256=digest)
    if record is not None:
        require(all(record[k]==v for k,v in row.items()),'Log hash or mission mismatch')
        row['outcome']=record['outcome']
    with (folder/'sortie.jsonl').open() as stream:
        review=json.loads(next(stream))
        slot=next(r['mode'] for r in map(json.loads,stream) if r.get('bridge')=='ACTIVE')
    require(review['site']['landing_height_m']==GROUND_AMSL and
            landing_aim60.reference(review['plan'])['land'][:2]==[47.3962129,8.5479784],'Expected the original SIH landing point')
    log=ULog(str(path),message_name_filter_list=[
        'vehicle_status','vehicle_land_detected','position_setpoint_triplet',
        'vehicle_global_position_groundtruth','vehicle_local_position_groundtruth'])
    landing_aim60.confirm(review['plan'],cfg,log.get_dataset('position_setpoint_triplet').data)
    td=contact(log,review)
    first,stop=positions(log,td,slot)
    stamps=log.get_dataset('position_setpoint_triplet').data
    land=next(int(t) for t,v,k in zip(stamps['timestamp'],stamps['current.valid'],
                                      stamps['current.type']) if v and k==4)
    end=int(log.get_dataset('vehicle_global_position_groundtruth').data['timestamp'][-1])
    row.update(slide_m=td['post_contact_path_m'],contact_error_m=round(math.hypot(*first),3),
               stop_error_m=round(math.hypot(*stop),3),first_ground_sample_us=td['first_ground_sample_us'])
    if record is not None:
        scored=record.get('landing') or record['landing_only']
        # The 5.3 landing-only audit recorded horizontal endpoint errors but
        # omitted slide. Recompute it above from the matching original log.
        require(scored.get('ulog_sha256',digest)==digest and
                scored.get('slide_m',row['slide_m'])==row['slide_m'] and
                all(scored[k]==row[k] for k in ('contact_error_m','stop_error_m')),
                'Campaign and raw landing measurements disagree')
    row.update(local_slide(log.get_dataset('vehicle_local_position_groundtruth').data,
                           land,td['first_ground_sample_us'],end))
    return row


def measure(folder,record=None):
    """Inspect one SIH trial. Supply its campaign record to verify the hash."""
    folder=Path(folder)
    path,=folder.glob('log/*/*.ulg')
    return _measure(folder,path,_digest(path),record)


def collect(report,directories):
    """Match by ULog SHA-256 independent of folder names and launch order."""
    records=report['attempt_records']
    require(len(records)==report['attempts'],'Incomplete campaign manifest')
    expected={}
    known=set()
    for r in records:
        digest=r.get('ulog_sha256')
        if digest:
            require(digest not in known,'Duplicate hash in campaign')
            known.add(digest)
        if r.get('landing') or r.get('landing_only'):
            require(digest and r.get('last_phase')=='LANDED AND DISARMED',
                    'Missing landing hash or disarm')
            expected[digest]=r
    require(expected and len(expected)==report['measured_landings']['count'],
            'Incomplete landing manifest')
    found={}
    for root in map(Path,directories):
        require(root.is_dir(),'Missing trial or campaign directory')
        folders=sorted(root.glob('case-*/trial*')) if (root/'campaign.json').is_file() else [root]
        for folder in folders:
            paths=list(folder.glob('log/*/*.ulg'))
            if not paths:
                continue  # Some attempts ended before PX4 started logging.
            require(len(paths)==1,'Ambiguous ULogs in one trial')
            path=paths[0]
            digest=_digest(path)
            require(digest in known,'Unrecognized PX4 log')
            if digest in expected:
                require(digest not in found,'Duplicate supplied landing')
                found[digest]=_measure(folder,path,digest,expected[digest])
    require(found.keys()==expected.keys(),'Missing ULog for a reported landing')
    return [found[h] for h in expected]


def compare(baseline,candidate):
    """Give each common mission/wind pair equal weight across repetitions."""
    hashes=[r['ulog_sha256'] for series in (baseline,candidate) for r in series]
    require(len(set(hashes))==len(hashes),'Duplicate PX4 log in comparison')
    def grouped(rows):
        by_case=defaultdict(list)
        for row in rows:
            by_case[(row['mode'],row['wind'])].append(row)
        return by_case
    old,new=map(grouped,(baseline,candidate))
    shared=sorted(old.keys() & new.keys())
    require(shared,'No matching mission and wind')
    def stats(rows,field):
        values=[r[field] for r in rows]
        return dict(mean=round(mean(values),4),median=round(median(values),4),worst=max(values))
    def summarize(rows):
        return dict(count=len(rows),slide_m=stats(rows,'slide_m'),
                    local_slide_m=stats(rows,'local_slide_m'),landings=rows)
    def change(a,b):
        return dict(baseline=round(a,4),candidate=round(b,4),change=round(b-a,4))
    cells=[dict(mode=k[0],wind=k[1],baseline_n=len(old[k]),candidate_n=len(new[k])) for k in shared]
    matched={}
    for field in ('slide_m','local_slide_m'):
        a=[mean(r[field] for r in old[k]) for k in shared]
        b=[mean(r[field] for r in new[k]) for k in shared]
        for cell,x,y in zip(cells,a,b):
            cell[field]=change(x,y)
        matched[field]=change(mean(a),mean(b))
    return dict(scope='PX4 SIH level plane only. Measured landings include failed mission audits. '
                      'The simulated ground response does not establish real belly-slide performance.',
                method='Primary slide_m follows the global path from the first LAND sample at or below 1 cm. '
                       'local_slide_m integrates horizontal path from the interpolated z=0 crossing. '
                       'Each stream ends at its last settled fix. The matched means weight each shared '
                       'mission and wind combination equally. Change is candidate minus baseline.',
                matched_means_m=matched,matched_cases=cells,
                only_baseline=sorted(old.keys()-new.keys()),only_candidate=sorted(new.keys()-old.keys()),
                baseline=summarize(baseline),candidate=summarize(candidate))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('baseline_report',type=Path)
    parser.add_argument('candidate_report',type=Path)
    parser.add_argument('--baseline',nargs='+',required=True,type=Path)
    parser.add_argument('--candidate',nargs='+',required=True,type=Path)
    args=parser.parse_args()
    base=collect(json.loads(args.baseline_report.read_text()),args.baseline)
    updated=collect(json.loads(args.candidate_report.read_text()),args.candidate)
    print(json.dumps(compare(base,updated),indent=2,allow_nan=False))
