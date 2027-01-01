"""Re-run the unchanged obstacle scenes and a second set of crossing times."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
from itertools import product
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
ARCHIVE = HERE/'sensing59.json'
SOURCES = ('app/local_guidance.py','app/flight_dynamics.py','app/avoidance_motion.py',
           'app/vertical_guidance.py','app/horizon_scan.py','app/test_guidance_flight.py',
           'app/test_local_guidance.py','sitl/kinematics57.py','sitl/sensing58.py')


def hashes(root):
    return {p:sha256((root/p).read_bytes()).hexdigest() for p in SOURCES}


def shifted(m):
    return [m.Scenario('objects' if mask is None else 'combined', direction, start,
                       speed, crossing, mask)
            for direction, speed, crossing, start, mask in product(
                (-1,1), (3.5,5.5), (2.4,4.2,4.5,5.1), (12,16), (None,-6,6))]


def simulate(m, root, baseline, jobs):
    # Reuse the published original 162 for 5.8 only. Run every other
    # row from the requested tree, including the geometric plant itself.
    if (Path(m.__file__).resolve()!=root/'sitl/sensing58.py' or
            Path(m.g.__file__).resolve()!=root/'app/local_guidance.py'):
        raise ValueError('Wrong source tree')
    sources=hashes(root)
    with ProcessPoolExecutor(max_workers=jobs) as pool:
        original=(json.loads(m.ARCHIVE.read_bytes())['runs'] if baseline
                  else list(pool.map(m.run,m.schedule())))
        other=list(pool.map(m.run,shifted(m)))
    if hashes(root)!=sources:
        raise ValueError('Sources changed during simulation')
    return dict(sources=sources,original=original,shifted=other)


def check_shifted(m, rows):
    scenes=shifted(m)
    if len(rows)!=len(scenes):
        raise ValueError('Missing shifted trial')
    for s,r in zip(scenes,rows):
        if any(r[k]!=v for k,v in vars(s).items()):
            raise ValueError('Different shifted scene or order')
        if not (1<=r['steps']<=71 and
                all(0<=r[k]<float('inf') for k in ('bird_m','screen_m','terrain_m'))):
            raise ValueError('Invalid separation evidence')
        if r['outcome']=='complete' and not (r['steps']==71 and r['tracked'] and
                r['gap'] and r['recovered'] and r['bird_m']>m.cfg().minimum):
            raise ValueError('Incomplete success record')
        if (bool(r['vetoes'])!=(r['outcome']=='no route') or
                any(type(x) is not int or x<=0 for x in r['vetoes'].values())):
            raise ValueError('Missing refusal evidence')
        if r['outcome'] not in ('complete','no route','tracking incomplete','crossing incomplete',
                                 'no coverage','separation unresolved','bird margin','terrain margin',
                                 'screen margin','unsupported tracking'):
            raise ValueError('Unknown outcome')
        before=r['outcome'] in ('bird margin','terrain margin','screen margin')
        frames=max(0,min(4,r['steps']-s.start-int(before)))
        counts=r['sector_counts']
        if (len(counts)!=6 or any(type(x) is not int or x<0 for x in counts)
                or sum(counts)!=25*frames or r['gap']!=bool(frames)
                or not 0<=r['visible_conflicts']<=counts[0]):
            raise ValueError('Invalid sector evidence')


def paired(a,b):
    def group(rows):
        return dict(outcomes=dict(Counter(r['outcome'] for r in rows)),
                    view_lost=sum(r['lost_view_after_gap'] for r in rows),
                    false_open=sum(r['sector_counts'][0] for r in rows),
                    visible_conflicts=sum(r['visible_conflicts'] for r in rows),
                    minimum_m={k:min(r[k] for r in rows if r[k] is not None)
                               for k in ('bird_m','screen_m','terrain_m')})
    changes=Counter(x['outcome']+' to '+y['outcome'] for x,y in zip(a,b,strict=True))
    return dict(pairs=len(a),before=group(a),after=group(b),changes=dict(changes))


def summarize(m,data):
    baseline=json.loads((HERE/'sensing58.json').read_bytes())
    if m.package(baseline['runs'])!=baseline:
        raise ValueError('Original study changed')
    keys=set(SOURCES)
    a,b=data['baseline'],data['candidate']
    if (set(a['sources'])!=keys or set(b['sources'])!=keys or
        any(a['sources'][k]!=b['sources'][k] for k in keys-{'app/local_guidance.py','app/flight_dynamics.py'})):
        raise ValueError('Changed obstacle experiment')
    prior=json.loads((HERE/'qualification58.json').read_bytes())['modules']['trial58b']
    if any(a['sources'][k]!=prior[k] for k in keys.intersection(prior)):
        raise ValueError('Different baseline controller')
    m.summarize(b['original'])
    for item in (a,b):
        check_shifted(m,item['shifted'])
    result={}
    for name,left,right in [('original',baseline['runs'],b['original']),
                            ('shifted',a['shifted'],b['shifted'])]:
        result[name]=paired(left,right)
        for t in sorted({r['crossing_s'] for r in left if r['crossing_s']}):
            result[f'crossing_{t}']=paired(*([r for r in rows if r['crossing_s']==t]
                                              for rows in (left,right)))
    return result


def pack(m,a,b):
    if a['original']!=json.loads((HERE/'sensing58.json').read_bytes())['runs']:
        raise ValueError('Unrecognized baseline')
    data=dict(baseline=dict(sources=a['sources'],shifted=a['shifted']),candidate=b)
    return dict(data,summary=summarize(m,data))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    source=parser.add_mutually_exclusive_group()
    source.add_argument('--simulate',choices=('baseline','candidate'))
    source.add_argument('--pack',nargs=2,type=Path,metavar=('BASELINE','CANDIDATE'))
    parser.add_argument('--root',type=Path,default=HERE.parent)
    parser.add_argument('--jobs',type=int,choices=range(1,9),default=2)
    parser.add_argument('--check-source',action='store_true')
    args=parser.parse_args()
    root=args.root.resolve()
    sys.path.insert(0,str(root/'sitl'))
    import sensing58 as m
    if args.simulate:
        output=simulate(m,root,args.simulate=='baseline',args.jobs)
    elif args.pack:
        output=pack(m,*(json.loads(p.read_bytes()) for p in args.pack))
    else:
        data=json.loads(ARCHIVE.read_bytes())
        output=summarize(m,data)
        if output!=data['summary']:
            raise ValueError('Changed results')
        if args.check_source and hashes(root)!=data['candidate']['sources']:
            raise ValueError('Different controller or fixture')
    print(json.dumps(output,sort_keys=True,allow_nan=False,separators=(',',':')))


if __name__=='__main__':
    main()
