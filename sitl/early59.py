"""Experimental early obstacle cue on the SIH test stand only.

Compare the same straight-line encounter, with and without synthetic advance
observations. The second stream cannot extend the LiDAR clearance range.
No link to a real sensor is implemented or assumed.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
import math
from pathlib import Path
from unittest.mock import patch
import json

import numpy as np
import crossing59 as c
from crossing59 import mission, sweep55
from avoidance_motion import Echo, MotionMap

PACE=mission.local_guidance.AirMotion.pace
PLACE=c.placement
LEAD=3.0


def earlier(p,side,t):
    point=PLACE(p,side,t)
    # Put the crossing three seconds farther along the initial tangent.
    origin=np.array(point['origin'])
    origin+=LEAD*(np.array([p.east_mps,p.north_mps])-point['velocity'])
    point.update(origin=origin.tolist(),straight_s=point['straight_s']+LEAD)
    return point


class Warning:
    """One contact, disjoint from the primary cloud and all flight checks."""
    def __init__(self):
        self.map=MotionMap()
        self.side=None
        self.first=None
        self.observed=0
        self.activated=None
        self.requests=[]

    def observe(self,p,t,x,y):
        if self.first is None:
            self.first=t
        self.observed+=1
        self.map.update(t,[Echo(x,y,1.)],t,5.)
        if not self.map.shadows:
            return
        vx,vy=self.map.shadows[-1].velocity
        de,dn=x-p.east,y-p.north
        ve,vn=vx-p.east_mps,vy-p.north_mps
        if ve*ve+vn*vn<1.:
            return
        approach=-(de*ve+dn*vn)/(ve*ve+vn*vn)
        miss=math.hypot(de+approach*ve,dn+approach*vn)
        aircraft_speed=math.hypot(p.east_mps,p.north_mps)
        transverse=(vx*p.north_mps-vy*p.east_mps)/aircraft_speed
        offset=(de*p.north_mps-dn*p.east_mps)/aircraft_speed
        if (self.activated is None and .5<approach<9. and miss<12.
                and abs(transverse)>1. and transverse*offset<0):
            self.activated=t
            self.until=t+approach
            self.course=math.atan2(p.east_mps,p.north_mps)
            self.side=math.copysign(1.,offset)

    def preference(self,t,preferred,line):
        if self.activated is None or t>self.until:
            return preferred
        # The test changes only the preferred bearing inside the existing
        # tracking cone. The ordinary smoothing and planner checks run next.
        delta=math.remainder(self.course+.49*self.side-line,math.tau)
        bias=min(.35,max(-.35,delta))
        self.requests.append(t)
        return line+bias


def fly(out,build,case,instance,alert):
    advisory=Warning()
    class Experiment(c.Crossing):
        align=True
        def update(self):
            before=self.frame
            previous=getattr(self,'recent',None)
            super().update()
            if before==self.frame or not hasattr(self,'crossing'):
                return
            t=self.cloud.received-.5*self.cloud.span_s
            if t-self.crossing['t']>c.LIFE:
                return
            at=c.midpoint(previous,self.recent,t)
            # Supply a separate exact observation only in the outer annulus.
            # Remove the point appended by Crossing outside native range.
            vector=self.cloud.points[-1]
            dist=float(np.linalg.norm(vector))
            if dist>45.:
                self.cloud=replace(self.cloud,points=self.cloud.points[:-1],tags=self.cloud.tags[:-1])
                if dist<=95.:
                    e,n,h=mission.rotate(at.roll,at.pitch)@(vector*[1.,-1.,-1.])
                    si,co=math.sin(at.yaw),math.cos(at.yaw)
                    advisory.observe(at,t,at.east+si*e+co*n,at.north+co*e-si*n)

    def with_warning(self,preferred,line,course,p,*args):
        nominal=PACE(self,preferred,line,course,p,*args)
        return advisory.preference(p.stamp,nominal,line) if alert else nominal

    folder=out/('advance' if alert else 'standard')
    with patch.object(c,'placement',earlier),patch.object(mission,'Synthetic',Experiment),\
            patch.object(mission.local_guidance.AirMotion,'pace',with_warning),patch.object(c,'LIFE',11.):
        raw=sweep55.attempt(build,folder,case,instance,False)
        path=folder/f"case-{case['id']:03d}"
        work=path/'trial'
        row=dict(id=case['id'],wind=case['wind'],side=case['side'],alert=alert,
                 mission=raw['outcome'],phase=raw.get('last_phase'),problem=raw.get('problem'),
                 ulog_sha256=raw.get('ulog_sha256'),px4_sha256=raw['px4_sha256'],
                 trace=raw.get('sortie.jsonl_sha256'),observations=advisory.observed,
                 activated=advisory.activated,preferences=len(advisory.requests))
        try:
            row['review']=c.audit(work,raw)
        except (ValueError,KeyError,FileNotFoundError) as exc:
            row['audit_error']=str(exc).replace(str(work),'trial')
        sweep55.write(path/'advance.json',row)
        print(row['id'],alert,row['mission'],row['preferences'],row['problem'],
              row.get('review',row.get('audit_error')),flush=True)


def worker(out,build,rows,instance):
    for case,alert in rows:
        fly(out,build,case,instance,alert)


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('out',type=Path)
    cli.add_argument('--build',type=Path,required=True)
    cli.add_argument('--jobs',type=int,choices=range(1,5),default=2)
    cli.add_argument('--instance',type=int,default=61)
    cli.add_argument('--only',type=int,nargs='+')
    a=cli.parse_args()
    pairs=[(row,on) for row in c.schedule() if not a.only or row['id'] in a.only for on in (True,False)]
    if not pairs or not 1<=a.instance<=91-a.jobs or not (a.build/'bin/px4').is_file():
        cli.error('Check fixture, build and instances')
    with ProcessPoolExecutor(max_workers=a.jobs) as pool:
        tasks=[pool.submit(worker,a.out.resolve(),a.build.resolve(),pairs[i::a.jobs],a.instance+i)
               for i in range(a.jobs)]
        for task in tasks:
            task.result()
