"""Reproducible mixed sensor stress tests. No PX4 process, ROS or vehicle link.

The scanner sees only first intersections with the scene, never the object's
geometry or future course. Score its current level-band support independently
of the full planner's decision and of the trajectory outcome.
"""
import argparse
from collections import Counter, deque
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
import itertools
import json
import math
from pathlib import Path
import sys

import numpy as np
import shapely

HERE = Path(__file__).resolve().parent
for d in (HERE, HERE.parent/'app'):
    if str(d) not in sys.path:
        sys.path.insert(0,str(d))
import horizon_scan
import livox_input
from kinematics57 import DT, advance_in_wind, image
from test_local_guidance import area, cfg, g, limits, pose

ARCHIVE = HERE/'sensing58.json'
MODES = ('clear','partial','objects','combined')
# At most two azimuth columns per five-degree bin are required by the fixture.
_AZ = np.deg2rad(np.repeat(np.arange(72)*5.,2) + np.tile([-1.25,1.25],72))
_ANGLE = np.repeat(_AZ,21)
_DZ = np.tile(np.linspace(-.20,.20,21),len(_AZ))
_BINS = np.repeat(np.arange(72),42)
_SCORING = np.arange(-12,13)
_DIRECTION = np.deg2rad(5.*_SCORING[:,None]+np.linspace(-2.5,2.5,11))
_MATRICES = ('occupied_open','occupied_blocked','occupied_unknown',
             'clear_open','clear_blocked','clear_unknown')


@dataclass(frozen=True)
class Scenario:
    mode: str
    direction: int
    start: int
    speed: float
    crossing_s: float
    masked_bin: int | None

    @property
    def objects(self):
        return self.mode in ('objects','combined')

    def mask(self, i):
        if self.mode not in ('partial','combined') or not self.start <= i < self.start+4:
            return ()
        centre = self.masked_bin
        return tuple(j%72 for j in range(centre-1,centre+2))

    def crossing(self, t):
        # A two-metre tall screen moves east or west across north = 43 m.
        return self.direction*self.speed*(t-self.crossing_s)

    @property
    def ridge(self):
        # Opposite the approach side of the crossing screen.
        return 4.*self.direction


def schedule():
    scenes=[]
    for mode in MODES:
        movement=(list(itertools.product((-1,1),(4.,6.),(2.,4.7)))
                  if mode in ('objects','combined') else [(0,0.,0.)])
        masks=(-8,-4,0,4,8) if mode in ('combined','partial') else (None,)
        for (direction,speed,crossing_s),start,mask in itertools.product(movement,(10,14,18),masks):
            scenes.append(Scenario(mode,direction,start,speed,crossing_s,mask))
    return scenes


def _slab(origin, direction, low, high):
    """Intervals of ray distance for one axis of an extruded rectangle."""
    parallel = np.abs(direction) < 1.e-12
    safe = np.where(parallel,1.,direction)
    x, y = (low-origin)/safe, (high-origin)/safe
    inside = low <= origin <= high
    return (np.where(parallel,-np.inf if inside else np.inf,np.minimum(x,y)),
            np.where(parallel,np.inf if inside else -np.inf,np.maximum(x,y)))


def scan_cloud(scene,p,i):
    """Synthetic first-return FLU cloud, with pose at scan midpoint."""
    t=i*DT
    rad = np.full(len(_ANGLE),46.)
    if scene.objects:
        de, dn = np.sin(_ANGLE+p.yaw), np.cos(_ANGLE+p.yaw)
        with np.errstate(divide='ignore',invalid='ignore'):
            along = (43.-p.north)/dn
            offset = p.east+de*along-scene.crossing(t)
            height = p.alt+along*_DZ
            screen = ((along>0)&(np.abs(offset)<=.65)&(height>=99.)&(height<=101.))
            rad[screen]=np.minimum(rad[screen],along[screen])
        # Synthetic wedge rises linearly from z=95 at n=31 to 99.5 at n=40.
        # Intersect its side edges and ends as well as the sloping top.
        east = _slab(p.east,de,scene.ridge-2.,scene.ridge+2.)
        north = _slab(p.north,dn,31.,40.)
        # Ray input is below the top when z - .5*(n-31) <= 95.
        top = _slab(p.alt-.5*(p.north-31.),_DZ-.5*dn,-np.inf,95.)
        first = np.maximum(0.,np.maximum.reduce([east[0],north[0],top[0]]))
        last = np.minimum.reduce([east[1],north[1],top[1]])
        hit = (first<=last)&(first>0)
        rad[hit]=np.minimum(rad[hit],first[hit])
    f, right, up = rad*np.cos(_ANGLE),rad*np.sin(_ANGLE),rad*_DZ
    c,s = math.cos(p.roll), math.sin(p.roll)
    pts = np.column_stack((f, -right*c+up*s, right*s+up*c))
    mask = scene.mask(i)
    if mask:
        pts = pts[~np.isin(_BINS,mask)]
    return livox_input.Cloud(pts,np.zeros(len(pts),np.uint8),p.stamp+.05,
                             1_000_000_000+i*100_000_000,.098,i+1,0,.001,i+1)


def measure(raw,p,lim):
    return horizon_scan.evidence(raw,roll=p.roll,pitch=p.pitch,now=raw.received,
                                 max_m=lim.scan_range_m,half_height_m=lim.half_height_m,
                                 cell_m=lim.cell_m,uncertainty_m=lim.uncertainty_m,
                                 start_m=lim.mapped_m)


def truth(scene,p,t,lim,*,visible=None):
    """Independent plan-view intersections with geometry inside the level band."""
    occupied=np.zeros(len(_SCORING),dtype=bool)
    if not scene.objects:
        return occupied
    pts=np.empty((len(_SCORING),_DIRECTION.shape[1]+1,2))
    pts[:,0]=p.east,p.north
    a=_DIRECTION+p.yaw
    pts[:,1:,0]=p.east+lim.horizon_m*np.sin(a)
    pts[:,1:,1]=p.north+lim.horizon_m*np.cos(a)
    wedges=shapely.polygons(pts)
    if visible is not None:
        wedges=shapely.intersection(wedges,visible)
    if abs(p.alt-100.)<=lim.half_height_m+1.:
        e=scene.crossing(t)
        screen=shapely.LineString([(e-.65,43.),(e+.65,43.)])
        occupied |= shapely.intersects(wedges,screen)
    cut=max(31.,31.+2.*(p.alt-lim.half_height_m-95.))
    if cut<=40.:
        terrain=shapely.box(scene.ridge-2.,cut,scene.ridge+2.,40.)
        occupied |= shapely.intersects(wedges,terrain)
    return occupied


def classify(occupied,layer,lim):
    """The live 3D planner may still veto an instantaneous open sector."""
    stats=Counter()
    for k,hit in zip(_SCORING,occupied,strict=True):
        if layer.ranges[k]>=lim.horizon_m:
            state='open'
        elif (layer.hits[k] is not None and layer.hits[k]<=lim.horizon_m) or k%72 in layer.span_veto:
            state='blocked'
        else:
            state='unknown'
        stats[('occupied_' if hit else 'clear_')+state]+=1
    return stats


def obstacle_distance(scene,p,t):
    """Horizontal separation to each footprint, including any overflight."""
    a=max(0.,abs(p.east-scene.crossing(t))-.65)
    screen=math.hypot(a,p.north-43.)
    b=max(0.,abs(p.east-scene.ridge)-2.)
    terrain=math.hypot(b,max(0.,31.-p.north,p.north-40.))
    return screen, terrain


def run(scene):
    lim=limits()
    options=cfg()
    planner=g.Planner(area(),lim,options)
    p=pose()
    prior=None
    queue=deque([g.Command(0.,100.,9.,'INITIAL',None,None,'')]*2)
    result='complete'
    counts=Counter()
    vetoes={}
    overlaps=0
    min_bird=min_screen=min_terrain=math.inf
    lost=tracked=avoided=climbed=forecasted=returned=view_lost=False
    for i in range(71):
        t=i*DT
        gap=scene.start<=i<scene.start+4
        bird=(0.,55.+9.*t,100.)
        view=image(p,bird,i,gap)
        min_bird=min(min_bird,math.dist((p.east,p.north,p.alt),bird))
        if min_bird<=options.minimum:
            result='bird margin'
            break
        if scene.objects:
            screen,terrain=obstacle_distance(scene,p,t)
            min_screen=min(min_screen,screen)
            min_terrain=min(min_terrain,terrain)
            if screen<=lim.margin_m and abs(p.alt-100.)<=lim.half_height_m+1.:
                result='screen margin'
                break
            if terrain<=lim.margin_m:
                upper=min(99.5,95.+.5*(p.north+lim.margin_m-31.))
                if p.alt-lim.half_height_m<=upper:
                    result='terrain margin'
                    break
        cloud=scan_cloud(scene,p,i)
        horizon_scan.continuity(prior,cloud)
        prior=cloud
        evidence=measure(cloud,p,lim)
        if gap:
            lost=True
            layer=horizon_scan.layer(evidence,0.)
            probes=classify(truth(scene,p,t,lim),layer,lim)
            counts.update(probes)
            if probes['occupied_open']:
                polygon=g._envelope(p,layer,lim)
                overlaps+=classify(truth(scene,p,t,lim,visible=polygon),layer,lim)['occupied_open']
        try:
            cmd=planner.step(p,evidence,view,cloud.received)
        except g.NoLocalRoute:
            vetoes=planner.feedback['turn_vetoes'].copy()
            if sum(vetoes.values())!=planner.feedback['candidates_checked']:
                raise ValueError('Missing candidate rejection')
            result='no route'
            break
        except ValueError as exc:
            if str(exc).startswith('Bird separation unresolved after visual loss'):
                result='separation unresolved'
            elif str(exc).startswith('No current scan coverage'):
                result='no coverage'
            else:
                raise
            break
        view_lost |= i>=scene.start+4 and view.state=='searching'
        if cmd.state=='FOLLOW':
            if gap or view.state!='tracking':
                result='unsupported tracking'
                break
            tracked |= i<scene.start
            returned |= i>=scene.start+4
        avoided |= cmd.state=='AVOID'
        climbed |= planner.feedback.get('vertical_action')=='CLIMB'
        forecasted |= bool(planner.motion.shadows)
        if i==70:
            if not (tracked and lost and returned and cmd.state=='FOLLOW'):
                result='tracking incomplete'
            elif p.north<=43.:
                result='crossing incomplete'
            break
        queue.append(cmd)
        p=advance_in_wind(p,queue.popleft(),(0.,0.),(0.,0.),lim.max_eas,lim)
    return dict(mode=scene.mode,direction=scene.direction,start=scene.start,speed=scene.speed,
                crossing_s=scene.crossing_s,masked_bin=scene.masked_bin,
                outcome=result,steps=i+1,tracked=tracked,gap=lost,recovered=returned,
                lost_view_after_gap=view_lost,visible_conflicts=overlaps,vetoes=vetoes,
                avoided=avoided,climbed=climbed,forecasted=forecasted,
                bird_m=round(min_bird,3),
                screen_m=round(min_screen,3) if scene.objects else None,
                terrain_m=round(min_terrain,3) if scene.objects else None,
                sector_counts=[counts[m] for m in _MATRICES])


def summarize(rows):
    scenes=schedule()
    if len(rows)!=len(scenes):
        raise ValueError('Missing or repeated scenario')
    for s,r in zip(scenes,rows):
        if any(r[k]!=v for k,v in vars(s).items()):
            raise ValueError('Scenario differs from plan')
        counts=r['sector_counts']
        stopped_before_scan=r['outcome'] in ('screen margin','bird margin','terrain margin')
        n=min(4,max(0,r['steps']-s.start-int(stopped_before_scan)))
        if (bool(r['vetoes'])!=(r['outcome']=='no route')
                or any(type(x) is not int or x<=0 for x in r['vetoes'].values())):
            raise ValueError('Missing turn vetoes')
        if (len(counts)!=len(_MATRICES) or any(type(x) is not int or x<0 for x in counts)
                or not 0<=r['visible_conflicts']<=counts[0]
                or sum(counts)!=n*len(_SCORING) or r['gap']!=bool(n)
                or (not s.objects and sum(counts[:3]))):
            raise ValueError('Incomplete sector audit')
        if not (1<=r['steps']<=71 and 0<=r['bird_m']<math.inf
                and all((0<=r[key]<math.inf if s.objects else r[key] is None)
                        for key in ('screen_m','terrain_m'))):
            raise ValueError('Invalid separation evidence')
        if r['outcome'] not in ('complete','no route','separation unresolved','no coverage',
                                'tracking incomplete','crossing incomplete','unsupported tracking',
                                'screen margin','bird margin','terrain margin'):
            raise ValueError('Unknown outcome')
        if r['outcome']=='complete' and not (r['tracked'] and r['recovered'] and r['bird_m']>12.
                                               and r['steps']==71):
            raise ValueError('Unsupported completion')

    def group(part):
        def minimum(key):
            return min((r[key] for r in part if r[key] is not None),default=None)
        vetoes=Counter()
        for row in part:
            vetoes.update(row['vetoes'])
        return dict(visible_conflicts=sum(r['visible_conflicts'] for r in part),vetoes=dict(vetoes),
                    cases=len(part),outcomes=dict(Counter(r['outcome'] for r in part)),
                    sectors=dict(zip(_MATRICES,map(sum,zip(*(r['sector_counts'] for r in part))))),
                    minimum_bird_m=minimum('bird_m'),minimum_screen_m=minimum('screen_m'),
                    minimum_terrain_m=minimum('terrain_m'),
                    **{flag:sum(r[flag] for r in part) for flag in
                       ('gap','tracked','avoided','climbed','forecasted','recovered','lost_view_after_gap')})

    result={mode:group([r for r in rows if r['mode']==mode]) for mode in MODES}
    result['all']=group(rows)
    for crossing in (2.,4.7):
        result[f'crossing_{crossing}']=group([r for r in rows if r['crossing_s']==crossing])
    return result


def package(rows):
    return dict(sector_columns=list(_MATRICES),summary=summarize(rows),runs=rows)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',action='store_true',help='Print a new study to stdout')
    parser.add_argument('--jobs',type=int,choices=range(1,9),default=2)
    args=parser.parse_args()
    if args.run:
        with ProcessPoolExecutor(max_workers=args.jobs) as pool:
            result=package(list(pool.map(run,schedule())))
        print(json.dumps(result,sort_keys=True,allow_nan=False,separators=(',',':')))
    else:
        saved=json.loads(ARCHIVE.read_bytes())
        if saved!=package(saved['runs']):
            raise ValueError('Study or summary mismatch')
        print(json.dumps(saved['summary'],indent=2))


if __name__=='__main__':
    main()
