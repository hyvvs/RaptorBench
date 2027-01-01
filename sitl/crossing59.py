"""Extra PX4 SIH flights with one synthetic crossing after the usual fixed post.

This is a local simulator fixture. The second object's motion is fixed once
it appears. The planner only receives a simulated body-frame laser echo.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
import json
import math
from pathlib import Path
from unittest.mock import patch

import numpy as np
import flight55
import lateral_exercise
import mission
import sweep55
import vertical_report

STANDARD=mission.limits
START=14.
LIFE=8.
PAD=4.


def schedule():
    return [dict(id=1001+i,group='crossing',seed=590100+i,wind=wind,vertical=False,
                 airframe=False,camera=False,surface=None,payload_kg=0.,slope_deg=0.,
                 ambient_c=20,cycles=0,survey_s=30,sim_speed=4.,side=side)
            for i,(wind,side) in enumerate((w,s) for w in sweep55.WINDS for s in (-1,1))]


def placement(p,side,t):
    course=np.array([p.east_mps,p.north_mps])
    speed=float(np.linalg.norm(course))
    ahead=course/speed
    right=side*np.array([ahead[1],-ahead[0]])
    # Cross the initial ground track when a straight flight at unchanged
    # speed would arrive. Do not follow any subsequent aircraft motion.
    distance=43.
    velocity=4.*right
    origin=np.array([p.east,p.north])+distance*ahead-distance/speed*velocity
    return dict(t=t,origin=origin.tolist(),velocity=velocity.tolist(),
                straight_s=distance/speed,ground_speed=speed)


def position(fixture,t):
    return np.array(fixture['origin'])+np.array(fixture['velocity'])*(t-fixture['t'])


def midpoint(first,last,t):
    """Bracket the exposure using successive timestamped aircraft poses."""
    if not first or not first.stamp<=t<=last.stamp or not 0<last.stamp-first.stamp<=.25:
        raise ValueError('Missing midpoint bracket')
    f=(t-first.stamp)/(last.stamp-first.stamp)
    values={k:getattr(first,k)+f*(getattr(last,k)-getattr(first,k))
            for k in ('east','north','roll','pitch')}
    return replace(last,stamp=t,yaw=first.yaw+f*math.remainder(last.yaw-first.yaw,math.tau),**values)


class Crossing(mission.Synthetic):
    align=False
    def update(self):
        before=self.frame
        super().update()
        if self.frame==before or self.experiment is None or not self.channel.active:
            return
        elapsed=self.last-self.channel.activated
        if elapsed<START-1.:
            return
        before_pose=getattr(self,'recent',None)
        p=self.recent=self.pilot._pose()
        if elapsed<START:
            return
        mid=self.cloud.received-self.cloud.span_s/2.
        if not hasattr(self,'crossing'):
            self.crossing=placement(p,self.experiment['side'],mid)
            # lateral.json is written by the simulator even on a refusal.
            self.lateral['crossing']=self.crossing
        if mid-self.crossing['t']>LIFE:
            return
        if self.align:
            p=midpoint(before_pose,p,mid)
            east,north=position(self.crossing,mid)-np.array([p.east,p.north])
        else:
            east,north=position(self.crossing,mid)-np.array([p.east,p.north])+self.cloud.span_s/2.*np.array([p.east_mps,p.north_mps])
        c,s=math.cos(p.yaw),math.sin(p.yaw)
        hit=np.array([east*s+north*c,east*c-north*s,0.])@mission.rotate(p.roll,p.pitch)
        self.cloud=replace(self.cloud,points=np.vstack((self.cloud.points,hit*[1.,-1.,-1.])),
                           tags=np.append(self.cloud.tags,np.uint8(0)))


def clearance(fixture,trajectory):
    """Minimum segment distance in the moving frame, clipped to contact lifetime."""
    start=fixture['t']
    end=start+LIFE
    if not trajectory or trajectory[0][0]>start or trajectory[-1][0]<end:
        raise ValueError('Missing crossing truth')
    segments=[]
    for a,b in zip(trajectory,trajectory[1:]):
        if not 0<b[0]-a[0]<=.3 or not all(map(math.isfinite,(*a,*b))):
            raise ValueError('Broken truth')
        if a[0]>=end or b[0]<=start:
            continue
        def relative(t):
            xy=np.array(a[1:])+(np.array(b[1:])-a[1:])*((t-a[0])/(b[0]-a[0]))
            return (t,*(xy-position(fixture,t)))
        segments.append(lateral_exercise._closest(relative(max(a[0],start)),
                                                  relative(min(b[0],end)),0.,0.))
    return min(segments)


def audit(work,record):
    from pyulog import ULog
    log_file,=(work/'log').glob('*/*.ulg')
    if sweep55.digest(log_file)!=record['ulog_sha256']:
        raise ValueError('Unrecognized ULog')
    fixture=json.loads((work/'lateral.json').read_text())['crossing']
    start=fixture['t']
    end=start+LIFE
    log=ULog(str(log_file),message_name_filter_list=['vehicle_global_position_groundtruth','fixed_wing_lateral_setpoint'])
    points=vertical_report._series(log,'vehicle_global_position_groundtruth',('lat','lon'),start,end+.3)
    trajectory=[(t,*vertical_report._PROJECT((lat,lon),'SIH truth')) for t,lat,lon in points]
    distance,closest=clearance(fixture,trajectory)
    requests=vertical_report._series(log,'fixed_wing_lateral_setpoint',('course',),start,end)
    rows=[r for r in map(json.loads,(work/'sortie.jsonl').read_text().splitlines())
          if r.get('bridge')=='ACTIVE' and r.get('sent_s') is not None]
    echoes=[r for r in rows if start<=r['scan_mid_s']<closest and
            lateral_exercise._echo(r,*position(fixture,r['scan_mid_s']))]
    motion=[r for r in echoes if r['feedback']['turn_vetoes'].get('moving_contact',0)]
    matched=[r for r in echoes if r['command']['state']=='AVOID' and r['feedback']['candidates_checked']>1
             and any(r['sent_s']<=t<min(closest,r['sent_s']+.15) and
                     abs(math.remainder(c-r['command']['course'],math.tau))<1e-4 for t,c in requests)]
    follow=next((r['sent_s'] for r in rows if closest<r['sent_s']<end+3.
                 and r['command']['state']=='FOLLOW'),None)
    return dict(fixture=fixture,minimum_m=round(float(distance),4),closest_s=round(closest-start,4),
                observed=len(echoes),motion_veto_scans=len(motion),matched_requests=len(matched),
                first_match_s=round(matched[0]['sent_s']-start,4) if matched else None,
                follow_after_s=round(follow-closest,4) if follow else None)


def attempt(build,out,case,instance,error,align):
    limits=replace(STANDARD(),uncertainty_m=error)
    with patch.object(mission,'Synthetic',Crossing), patch.object(mission,'limits',return_value=limits), patch.object(Crossing,'align',align):
        row=sweep55.attempt(build,out,case,instance,False)
    work=out/f"case-{case['id']:03d}"/'trial'
    trial=dict(case=case,aligned=align,uncertainty_m=error,mission=row['outcome'],phase=row.get('last_phase'),
               ulog_sha256=row.get('ulog_sha256'),px4_sha256=row['px4_sha256'],
               problem=row.get('problem'))
    try:
        trial['review']=audit(work,row)
    except (ValueError,KeyError,FileNotFoundError) as exc:
        trial['audit_error']=str(exc).replace(str(work),'trial')
    sweep55.write(work.parent/'crossing.json',trial)
    print(case['id'],trial['mission'],trial.get('problem'),trial.get('review',trial.get('audit_error')),flush=True)


def worker(build,out,cases,instance,error,align):
    for case in cases:
        attempt(build,out,case,instance,error,align)


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('out',type=Path)
    cli.add_argument('--build',type=Path,required=True)
    cli.add_argument('--jobs',type=int,choices=range(1,6),default=2)
    cli.add_argument('--instance',type=int,default=61)
    cli.add_argument('--uncertainty',type=float,choices=(.25,.5,1.),default=1.)
    cli.add_argument('--align',action='store_true')
    cli.add_argument('--only',type=int,nargs='+')
    args=cli.parse_args()
    cases=[row for row in schedule() if not args.only or row['id'] in args.only]
    if not cases or not 1<=args.instance<=91-args.jobs or not (args.build/'bin/px4').is_file():
        cli.error('Check case selection, instances and SIH build')
    args.out.mkdir(exist_ok=True)
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        jobs=[pool.submit(worker,args.build.resolve(),args.out.resolve(),cases[i::args.jobs],args.instance+i,args.uncertainty,args.align)
              for i in range(args.jobs)]
        for job in jobs:
            job.result()
