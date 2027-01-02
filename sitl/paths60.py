"""Compact SIH ground-truth tracks for the offline, direct crossing replay."""
import argparse
import json
import math
from pathlib import Path
import sys

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
import lateral_exercise as lateral
import trials60 as trials
import vertical_report as vertical
from campaign60 import check, digest, read

FILE=HERE/'paths60.json'
LIFE=trials.cross.LIFE
TOPIC='vehicle_global_position_groundtruth'


def project(fixture,side,samples):
    """Align the map with the initial track. Right is positive across track."""
    start=fixture['t']
    dt=fixture['straight_s']
    ve,vn=fixture['velocity']
    re,rn=side*ve/4,side*vn/4
    check(abs(math.hypot(re,rn)-1)<1e-8,'Invalid crossing speed')
    e,n=fixture['origin']
    cx,cy=e+dt*ve,n+dt*vn
    points=[]
    for stamp,east,north in samples:
        x,y=east-cx,north-cy
        points.append((round(stamp-start,6),43-rn*x+re*y,re*x+rn*y))
    check(points and points[0][0]<=0<points[-1][0] and
          all(0<b[0]-a[0]<=.300001 for a,b in zip(points,points[1:])),'Unbracketed encounter')
    end=min(points[-1][0],LIFE)
    # Interpolate just the boundary fixes. Never extend the measured trajectory.
    frames=[(0.,*lateral._position(points,0.)),*(p for p in points if 0<p[0]<end),
            (end,*lateral._position(points,end))]
    return [[t,round(x,7),round(y,7)] for t,x,y in frames]


def extract(root,batch,r):
    from pyulog import ULog
    folder=root/batch/('case-'+str(r['case']['id']))/'trial'
    log,=folder.glob('log/*/*.ulg')
    check(digest(log)==r['ulog_sha256'],'Wrong flight log')
    f=r['fixture']
    if not f:
        return []
    d=ULog(str(log),message_name_filter_list=[TOPIC]).get_dataset(TOPIC).data
    points=[(int(t)/1e6,*vertical._PROJECT((float(lat),float(lon)),'SIH truth'))
            for t,lat,lon in zip(d['timestamp'],d['lat'],d['lon'],strict=True)
            if -.35<=int(t)/1e6-f['t']<=LIFE+.3]
    return project(f,r['case']['side'],points)


def closest(points,side,straight_s):
    relative=[(t,x-43,y-side*4*(t-straight_s)) for t,x,y in points]
    return min(lateral._closest(a,b,0.,0.) for a,b in zip(relative,relative[1:]))


def verify(data,tracks):
    check(set(tracks)==trials.logset(data),'Missing or extra tracks')
    for rows in data['crossings'].values():
        for r in rows:
            pts=tracks[r['ulog_sha256']]
            if not r['fixture']:
                check(pts==[] and not r['review'],'Unexpected track')
                continue
            check(len(pts)>=2 and pts[0][0]==0. and pts[-1][0]<=LIFE and
                  all(len(p)==3 and all(map(math.isfinite,p)) for p in pts) and
                  all(0<b[0]-a[0]<=.300001 for a,b in zip(pts,pts[1:])),
                  'Broken recording')
            if r['review']:
                distance,t=closest(pts,r['case']['side'],r['fixture']['straight_s'])
                check(pts[-1][0]==LIFE and abs(distance-r['review']['minimum_m'])<=.000051
                      and abs(t-r['review']['closest_s'])<.00006,'Clearance does not match flight review')
    return tracks


def collect(root,data):
    return verify(data,{r['ulog_sha256']:extract(root,key,r)
                        for key,rows in data['crossings'].items() for r in rows})


def flown(data,tracks):
    """Signed across-track travel at closest approach on verified passes."""
    shifts=[]
    for rows in data['crossings'].values():
        for r in rows:
            if trials.verified(r):
                points=tracks[r['ulog_sha256']]
                at_pass=lateral._position(points,r['review']['closest_s'])[1]
                shifts.append((at_pass-points[0][2])*r['case']['side'])
    return shifts


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--root',type=Path,help='Reconstruct from the three local crossing batches')
    args=cli.parse_args()
    study=trials.audit(trials.REPEATS)
    if args.root:
        print(json.dumps(collect(args.root,study),allow_nan=False,sort_keys=True,separators=(',',':')))
    else:
        paths=verify(study,read(FILE))
        print(f'{len(paths)} tracks, {sum(bool(p and p[-1][0]==LIFE) for p in paths.values())} full intervals')
        distances=flown(study,paths)
        if distances:
            print(f'Verified lateral travel ranged from {min(distances):.3f} to {max(distances):.3f} m')
