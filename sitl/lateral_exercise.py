"""SIH-only lateral diversion fixture and independent first-pass checks."""
import json
import math
from pathlib import Path

import numpy as np


# The 5.1 point was 10 m abeam. It could be comfortably outside the screened
# path. Put the point nearer the incoming track but still on its right side
# and give the model more time to turn. Ground track, not yaw, sets the axis.
FORWARD_M = 39.
RIGHT_M = 6.
APPEAR_S = 5.
PAD_M = 4.  # 3 m horizontal margin plus 1 m scan uncertainty in mission.limits
MIN_LEFT_M = .25  # Distinguish an actual diversion from straight flight in this fixture.


def _require(test,message):
    if not test:
        raise ValueError(message)


def _point(x,y,ve,vn):
    speed=math.hypot(ve,vn)
    _require(math.isfinite(speed) and speed>0,'Missing SIH ground track')
    return (x+(ve*FORWARD_M+vn*RIGHT_M)/speed,
            y+(vn*FORWARD_M-ve*RIGHT_M)/speed)


def place(pose,elapsed,now):
    """Create one stationary, full-height post at the first qualifying sweep."""
    origin=tuple(map(float,(pose.east,pose.north,pose.east_mps,pose.north_mps)))
    point=_point(*origin)
    return np.array(point),dict(east_m=point[0],north_m=point[1],
                                origin_en_velocity_en=origin,elapsed_s=float(elapsed),
                                monotonic_s=float(now))


def _echo(row,x,y):
    """Match the logged, level FRU return to this post in the map frame."""
    p=row['pose']
    c,s=math.cos(p['yaw']),math.sin(p['yaw'])
    # Undo the fixture's half-sweep translation. The app can consume a
    # slightly newer pose than the one used when generating the echo.
    for f,r,u,tag in row['environment']['samples_fru_cm_tag']:
        if tag or u or not 0<math.hypot(f,r)<=4500:
            continue
        east=p['east']-.049*p['east_mps']+(f*s+r*c)/100.
        north=p['north']-.049*p['north_mps']+(f*c-r*s)/100.
        if math.hypot(east-x,north-y)<=1.5:
            return True
    return False


def _closest(a,b,x,y):
    """Minimum horizontal distance on the segment between logged truth fixes."""
    t0,x0,y0=a
    t1,x1,y1=b
    dx,dy=x1-x0,y1-y0
    length2=dx*dx+dy*dy
    fraction=min(1.,max(0.,((x-x0)*dx+(y-y0)*dy)/length2)) if length2 else 0.
    return (math.hypot(x0-x+fraction*dx,y0-y+fraction*dy),t0+fraction*(t1-t0))


def _position(truth,stamp):
    """Interpolate SIH fixes using the same segments as the clearance check."""
    for (t0,x0,y0),(t1,x1,y1) in zip(truth,truth[1:]):
        if t0<=stamp<=t1:
            f=(stamp-t0)/(t1-t0)
            return x0+f*(x1-x0),y0+f*(y1-y0)
    raise ValueError('Missing lateral truth at requested time')


def _check(point,commands,setpoints,truth,activated):
    start=point['monotonic_s']
    elapsed=point['elapsed_s']
    x,y=point['east_m'],point['north_m']
    origin=point['origin_en_velocity_en']
    _require(APPEAR_S<=elapsed<APPEAR_S+.25 and abs(start-activated-elapsed)<1e-5
             and math.dist((x,y),_point(*origin))<1e-5,'Incorrect lateral post time or position')
    _require(commands and commands[0]['sent_s']<start<commands[-1]['sent_s']-4.
             and all(0<b['sent_s']-a['sent_s']<=.35 for a,b in zip(commands,commands[1:])),
             'Incomplete lateral guidance history')
    _require(truth and truth[0][0]<start and truth[-1][0]>=commands[-1]['sent_s']-.3
             and all(0<b[0]-a[0]<=.3 for a,b in zip(truth,truth[1:])),
             'Incomplete lateral truth history')
    segments=[_closest(a,b,x,y) for a,b in zip(truth,truth[1:]) if b[0]>=start]
    minimum=min(d for d,_ in segments)
    _require(minimum>PAD_M,'Padded horizontal clearance lost at the lateral post')
    end=min(start+6.,commands[-1]['sent_s'])
    horizontal,closest=min((d,t) for d,t in segments if start<=t<=end)
    _require(start+.25<closest<end-.25 and horizontal<FORWARD_M/2,
             'Missing completed first pass of the lateral post')

    echoes=[r for r in commands if start<=r['sent_s']<closest and r['nearest_m']<45.
            and _echo(r,x,y)]
    _require(echoes and echoes[0]['sent_s']-start<.35,'Missing lateral post observation')
    # AVOID during visual ambiguity, at a later vertical reflector, or in a
    # later orbit cannot stand in for rejecting the preferred lateral route.
    diversions=[r for r in echoes if r['command']['state']=='AVOID'
                and r['feedback']['candidates_checked']>1
                and r['feedback']['vertical_action'] is None]
    _require(diversions,'No lateral diversion during observed approach')
    before=next(course for t,course in reversed(setpoints) if t<start)
    ve,vn=origin[2:]
    track=math.atan2(ve,vn)
    changes=[]
    for r in diversions:
        command=r['command']['course']
        for t,course in setpoints:
            if (r['sent_s']<=t<=min(closest,r['sent_s']+.15)
                    and abs(math.remainder(course-command,math.tau))<1e-4):
                # This post is always on the right. A turn toward the post
                # or a return to the original track cannot count as avoidance.
                left=math.remainder(before-course,math.tau)
                if left>1e-4 and 1e-4<math.remainder(track-course,math.tau)<math.pi/2:
                    changes.append((t,left))
                break
    _require(changes,'Missing matching leftward PX4 course change before pass')
    # Straight flight could clear the padded post without any steering.
    # Measure leftward displacement against the incoming ground track from
    # appearance and again from the first matching uORB request.
    xp,yp=_position(truth,closest)
    def left_to_pass(stamp):
        x0,y0=_position(truth,stamp)
        return ((yp-y0)*ve-(xp-x0)*vn)/math.hypot(ve,vn)
    offset=left_to_pass(start)
    response=left_to_pass(changes[0][0])
    _require(min(offset,response)>MIN_LEFT_M,'Missing flown leftward diversion before pass')
    _require(any(closest<r['sent_s']<start+10 and r['command']['state']=='FOLLOW'
                 for r in commands),'Missing return to tracking after the lateral pass')
    return dict(forward_m=FORWARD_M,right_m=RIGHT_M,appearance_s=round(elapsed,3),
                observed_approach_scans=len(echoes),requests_before_pass=len(diversions),
                first_request_delay_s=round(diversions[0]['sent_s']-start,3),
                matched_course_requests=len(changes),
                peak_course_change_deg=round(math.degrees(max(delta for _,delta in changes)),3),
                left_at_pass_m=round(offset,3),left_after_request_m=round(response,3),
                seconds_to_pass=round(closest-start,3),horizontal_at_pass_m=round(horizontal,3),
                padded_horizontal_m=PAD_M,minimum_horizontal_m=round(minimum,3))


def report(work,log):
    """Require the post, contemporaneous diversion, PX4 response and SIH pass."""
    if __package__:
        from .vertical_report import _series,_PROJECT
    else:
        from vertical_report import _series,_PROJECT
    work=Path(work)
    point=json.loads((work/'lateral.json').read_text())
    activated=json.loads((work/'target.json').read_text())['activated_s']
    with (work/'sortie.jsonl').open() as stream:
        rows=[r for line in stream if (r:=json.loads(line)).get('bridge')=='ACTIVE']
    start=point['monotonic_s']
    _require(rows,'Missing lateral commands')
    setpoints=_series(log,'fixed_wing_lateral_setpoint',('course',),start,rows[-1]['sent_s'])
    topic='vehicle_global_position_groundtruth'
    times=log.get_dataset(topic).data['timestamp']
    _require(len(times),'Missing lateral truth')
    truth=[(t,*_PROJECT((lat,lon),'SIH truth')) for t,lat,lon in
           _series(log,topic,('lat','lon'),start,int(times[-1])/1e6)]
    return _check(point,rows,setpoints,truth,activated)
