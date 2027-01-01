"""Diagnostic only. Was *any* turn admissible at the last measured pose?

The planner requires clearance for a path with the full response delay.
At distance s on that path, the displacement of any tangent turn and
rollout lies in a box with longitudinal bounds [ymin, s] and lateral
bounds [-xmax,xmax]. Maximal steering gives the extrema up to 90 degrees.
The straight segment gives the largest possible longitudinal displacement.
If every point in that box is inside one inflated shadow disc, testing
additional angles at this pose cannot produce clearance.
"""
import ast
import math


def echo_in_band(row,point):
    """Approximate association for this synthetic scene. Never used for steering.

    The logged return has been levelled using the current attitude. A
    midpoint-corrected point can consequently show a nonzero vertical
    component. Require it inside the tested height and slant range.
    """
    p=row['pose']
    env=row['environment']
    c,s=math.cos(p['yaw']),math.sin(p['yaw'])
    for f,r,u,tag in env['samples_fru_cm_tag']:
        if (tag or abs(u)>100*env['half_height_m']
                or not 0<math.hypot(f,r,u)<=100*env['limit_m']):
            continue
        # As in the original fixture, allow 1.5 m for motion and timing
        # between the centre of the 98 ms sweep and the logged pose.
        e=p['east']-.049*p['east_mps']+(f*s+r*c)/100.
        n=p['north']-.049*p['north_mps']+(f*c-r*s)/100.
        if math.hypot(e-point[0],n-point[1])<=1.5:
            return True
    return False


def timeline(rows,fixture,setpoints):
    """Record early evidence even for trials that stopped before closest approach."""
    origin=fixture['t']
    evidence={}
    for r in rows:
        dt=r['scan_mid_s']-origin
        if not 0<=dt<=8.:
            continue
        point=[x+dt*v for x,v in zip(fixture['origin'],fixture['velocity'],strict=True)]
        if echo_in_band(r,point):
            evidence.setdefault('echo_s',round(dt,5))
        flags=r.get('route_review',r.get('feedback',{})).get('turn_vetoes',{})
        if flags.get('moving_contact'):
            evidence.setdefault('motion_veto_s',round(dt,5))
        sent=r.get('sent_s')
        if sent is not None and r.get('command',{}).get('state')=='AVOID':
            evidence.setdefault('avoid_s',round(sent-origin,5))
            for t,course in setpoints:
                if (sent<=t<sent+.15 and
                        abs(math.remainder(course-r['command']['course'],math.tau))<1e-4):
                    evidence.setdefault('px4_course_s',round(t-origin,5))
                    break
    return evidence


def read_timeline(folder,rows,fixture):
    from pyulog import ULog
    path,=(folder/'trial').glob('log/*/*.ulg')
    stream='fixed_wing_lateral_setpoint'
    d=ULog(str(path),message_name_filter_list=[stream]).get_dataset(stream).data
    samples=[(int(t)/1e6,float(yaw)) for t,yaw in zip(d['timestamp'],d['course'],strict=True)
             if fixture['t']<=int(t)/1e6<=fixture['t']+8.2]
    if not samples or any(b[0]<a[0] for a,b in zip(samples,samples[1:])):
        raise ValueError('Missing or unordered lateral setpoints')
    return timeline(rows,fixture,samples)


def capture(folder,row):
    prefix='Projected exclusions '
    line,=[v[len(prefix):] for v in (folder/'console.log').read_text().splitlines() if v.startswith(prefix)]
    (velocity,bounds),=ast.literal_eval(line)
    pose=row['pose']
    return dict(velocity=velocity,bounds=bounds,pose=[pose[k] for k in ('east','north','east_mps','north_mps')])


def prove(data,limits):
    vx,vy=data['velocity']
    x0,y0,x1,y1=data['bounds']
    e,n,ve,vn=data['pose']
    # The forecast is the hull of two discs. In each world axis the
    # width is max(2*r1, r0+r1+abs(v)*dt), using circumradii. The final
    # radius r1 exceeds r0. Equal widths with unequal axis speeds imply
    # both extremes come from the end disc, up to rounding. Abstain for
    # ambiguous bounds rather than guessing which disc sets the width.
    if (not all(math.isfinite(x) for x in (vx,vy,x0,y0,x1,y1,e,n,ve,vn))
            or abs(abs(vx)-abs(vy))<.01 or min(x1-x0,y1-y0)<=0.
            or abs((x1-x0)-(y1-y0))>1.e-7 or math.hypot(ve,vn)<=0):
        raise ValueError('Ambiguous forecast geometry')
    radius=min(x1-x0,y1-y0)*.5*math.cos(math.pi/48)
    course=math.atan2(ve,vn)
    de,dn=(x0+x1)/2-e,(y0+y1)/2-n
    x=de*math.cos(course)-dn*math.sin(course)
    y=de*math.sin(course)+dn*math.cos(course)
    lead,R=limits.lead,limits.radius_m
    def bound(s):
        angle=(s-lead)/R
        xmax=R*(1.-math.cos(angle))
        ymin=lead+R*math.sin(angle)
        d=math.hypot(abs(x)+xmax,max(abs(ymin-y),abs(y-s)))
        # Leave 2 cm uncredited for chord and floating-point deviations.
        return radius+limits.margin_m-d-.02
    end=min(limits.horizon_m,lead+R*math.pi/2)
    if not end>lead:
        raise ValueError('No valid arc')
    best,s=max((bound(i/10.),i/10.) for i in range(math.ceil(lead*10),math.floor(end*10)+1))
    return dict(proved=best>0.,station_m=s,overlap_lower_bound_m=round(best,4),
                radius_m=round(radius,4),along_m=round(y,4),across_m=round(x,4))
