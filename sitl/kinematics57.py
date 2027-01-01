"""Wind, delay, turn and obstacle exercises for the real planner in a small plant.

Coordinates in metres, headings clockwise from north. This is a geometric
integrator, not PX4, a motor simulation or a measured bird trajectory.
"""
from collections import deque
from dataclasses import replace
import math
import random
from statistics import mean

from test_guidance_flight import DT, advance, scan
from test_local_guidance import area, camera, cfg, g, limits, pose


def image(p, bird, i, hidden):
    if hidden:
        return replace(camera(i,t=p.stamp), state='ambiguous')
    e, n, z = bird[0]-p.east, bird[1]-p.north, p.alt-bird[2]
    f, r = e*math.sin(p.yaw)+n*math.cos(p.yaw), e*math.cos(p.yaw)-n*math.sin(p.yaw)
    c, s = math.cos(p.roll), math.sin(p.roll)
    r, z = r*c+z*s, -r*s+z*c
    if f<=abs(r) or abs(z)>.55*f:
        return camera(i,t=p.stamp)
    return camera(i,(f,r,z),p.stamp)


def advance_in_wind(p, command, wind, new_wind, ceiling, lim):
    # The plant receives a desired ground course. A steady crosswind
    # requires a wind-relative nose angle. Bound roll via the same level
    # turn integrator as the existing geometric regression suite.
    e, n = wind
    airspeed = min(ceiling,command.eas)
    lateral = e*math.cos(command.course)-n*math.sin(command.course)
    crab = math.asin(max(-1.,min(1.,lateral/airspeed)))
    q = advance(p,replace(command,eas=airspeed,course=command.course-crab),lim)
    de, dn = new_wind
    climb = max(-lim.max_climb,min(lim.max_climb,(command.altitude-p.alt)/.6))
    return replace(q,east=q.east+DT*(e+de)/2, north=q.north+DT*(n+dn)/2,
                   east_mps=q.east_mps+de,north_mps=q.north_mps+dn,
                   alt=p.alt+climb*DT,climb=climb)


def run(group, seed, *, stable_encounter=False):
    if group not in ('distance','wind','bird','obstacle','combined'):
        raise ValueError('Unknown geometry group')
    randomizer = random.Random(seed)
    uniform = randomizer.uniform
    mixed = group=='combined'
    speed = uniform(8.,10.) if group!='obstacle' else 9.
    turn = uniform(-.8,.8) if group=='bird' or mixed else 0.
    climb = uniform(-.8,.8) if group=='bird' or mixed else 0.
    amplitude = uniform(.1,.45) if group=='wind' or mixed else 0.
    cross = uniform(-.85,.85) if amplitude else 0.
    along = uniform(-1.15,1.15) if amplitude else 0.
    phase = uniform(0.,2*math.pi)
    def wind(t):
        return (cross+amplitude*math.sin(t+phase),
                along+amplitude*math.sin(.5*t+phase))
    lim = limits()
    settings = cfg()
    settings.desired = uniform(49.,68.) if group=='distance' or mixed else 55.
    obstacle = (uniform(-4.,4.),uniform(23.,31.)) if group=='obstacle' or mixed else None
    gap = uniform(-7.,9.) if not obstacle else uniform(-1.,6.)
    omitted = randomizer.choice([None,55,72]) if mixed else None
    ceiling = uniform(9.3,11.) if mixed else lim.max_eas
    planner = g.Planner(area(),lim,settings)
    bird = (0.,settings.desired+gap,100.)
    w = wind(0.)
    p = pose(east_mps=w[0],north_mps=9.+w[1])
    last = g.Command(0.,100.,9.,'INITIAL',None,None,'')
    queue = deque([last]*randomizer.randint(0,4))
    error = []
    minimum = math.inf
    recovered = diverted = False
    closest = math.inf
    reason = None
    for i in range(101):
        t = i*DT
        hidden = omitted is not None and omitted<=i<omitted+3
        obs = image(p,bird,i,hidden)
        if stable_encounter and obs.state=='tracking':
            # Separate sensitivity experiment only. Ideal encounter evidence
            # for the same synthetic bird. Never supply a fix during loss.
            obs = replace(obs,encounter=1)
        r = math.dist((p.east,p.north,p.alt),bird)
        minimum = min(minimum,r)
        if obstacle:
            closest = min(closest,math.dist((p.east,p.north),obstacle))
        # Deduct one full step of travel from the sampled clearances.
        if r - (lim.max_ground+math.hypot(speed,climb))*DT <= settings.minimum:
            reason = 'bird margin'
            break
        if closest - lim.max_ground*DT <= lim.margin_m:
            reason = 'obstacle margin'
            break
        try:
            cmd = planner.step(p,scan(p,obstacle),obs,p.stamp)
        except ValueError as exc:
            reason = 'rejected: '+str(exc)
            break
        if not (lim.min_eas<=cmd.eas<=lim.max_eas and
                abs(cmd.eas-last.eas)<=lim.slew*DT+1.e-7 and
                abs(cmd.altitude-last.altitude)<=lim.max_climb*DT+1.e-7 and
                math.isfinite(cmd.course)):
            reason = 'command envelope'
            break
        if cmd.state=='FOLLOW':
            if hidden or obs.state!='tracking':
                reason = 'unsupported tracking'
                break
            error.append(abs(r-settings.desired))
            recovered |= omitted is not None and i>=omitted+3
        diverted |= cmd.state=='AVOID'
        if i==100:
            break
        queue.append(cmd)
        last = cmd
        p = advance_in_wind(p,queue.popleft(),wind(t),wind(t+DT),ceiling,lim)
        heading = turn*min(1.,max(0.,(t+DT/2-2.)/3.))
        bird = (bird[0]+speed*DT*math.sin(heading),bird[1]+speed*DT*math.cos(heading),
                bird[2]+DT*(climb if 2.<=t<6. else 0.))
    if not reason:
        if cmd.state!='FOLLOW' or not error:
            reason = 'tracking not restored'
        elif omitted is not None and not recovered:
            reason = 'interruption not recovered'
        elif obstacle and p.north<=obstacle[1]+lim.horizon_m:
            reason = 'post not passed'
        elif group=='distance' and mean(error[-10:])>3.:
            reason = 'final second over 3 m'
    return dict(passed=not reason,scenario=group,detail=reason or 'complete',
                ticks=i+1,range_mae_m=round(mean(error),4) if error else None,
                closest_bird_m=round(minimum,4),
                closest_post_m=round(closest,4) if obstacle else None,
                diverted=diverted,interruption=omitted is not None,recovered=recovered,
                goal_m=round(settings.desired,3))
