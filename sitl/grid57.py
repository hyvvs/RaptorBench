"""Reproducible, hardware-free component and geometric exercises. No PX4 process."""
import argparse
from collections import Counter
import csv
from concurrent.futures import ProcessPoolExecutor
import hashlib
import io
import json
import math
from pathlib import Path
import statistics
import sys

HERE = Path(__file__).resolve().parent
for d in (HERE, HERE.parent/'app'):
    if str(d) not in sys.path:
        sys.path.insert(0,str(d))

GROUPS = {'distance':500, 'wind':500, 'bird':500, 'obstacle':500,
          'sensor':400, 'recovery':400, 'launch':400, 'battery':300,
          'telemetry':300, 'combined':700}
GEOMETRY = ('distance','wind','bird','obstacle','combined')
FIELDS = ('id','seed','split','scenario','outcome','detail','metrics')
BASE = HERE/'grid57'


def schedule():
    rows = []
    for group,n in GROUPS.items():
        for j in range(n):
            key = len(rows)+1
            rows.append((key,group,5_700_000+key*997,'reserved' if j%5==4 else 'development'))
    return rows


def exercise(item):
    key,group,seed,split = item
    if group in GEOMETRY:
        from kinematics57 import run
    elif group in ('sensor','recovery','telemetry'):
        from fault_grid58 import run
    elif group in ('launch','battery'):
        from flight_grid59 import run
    else:
        raise ValueError('Unknown exercise')
    result = run(group,seed)
    passed = result.pop('passed')
    title = result.pop('scenario')
    detail = result.pop('detail')
    if type(passed) is not bool or not all(isinstance(s,str) and s.strip() for s in (title,detail)):
        raise ValueError(f'Bad evidence for {key}')
    return dict(id=str(key),seed=str(seed),split=split,scenario=title,
                outcome='PASS' if passed else 'FAIL',detail=detail,
                metrics=json.dumps(result,sort_keys=True,allow_nan=False,separators=(',',':')))


def encode(rows):
    stream = io.StringIO(newline='')
    writer = csv.DictWriter(stream,fieldnames=FIELDS,lineterminator='\n')
    writer.writeheader()
    writer.writerows(rows)
    return stream.getvalue().encode()


def report(group, raw):
    rows = list(csv.DictReader(io.StringIO(raw.decode())))
    expected = [r for r in schedule() if r[1]==group]
    if len(rows)!=len(expected) or not rows or encode(rows)!=raw:
        raise ValueError(f'Bad row count or CSV in {group}')
    errors = []
    failed_reasons = Counter()
    scenarios = Counter()
    for r, (key,_,seed,split) in zip(rows,expected):
        if (r['id'],r['seed'],r['split']) != (str(key),str(seed),split):
            raise ValueError('Unexpected trial or split')
        if r['outcome'] not in ('PASS','FAIL') or not r['scenario'] or not r['detail']:
            raise ValueError('Incomplete exercise')
        metrics = json.loads(r['metrics'])
        if not isinstance(metrics,dict):
            raise ValueError('Bad metrics')
        json.dumps(metrics,allow_nan=False)
        if r['outcome']=='FAIL':
            failed_reasons[r['detail']] += 1
        scenarios[r['scenario']] += 1
        if group in GEOMETRY and r['outcome']=='PASS':
            error = metrics['range_mae_m']
            if (not math.isfinite(error) or error<0 or metrics['ticks']!=101 or
                    metrics['closest_bird_m']<=12.0 or
                    (metrics['interruption'] and not metrics['recovered']) or
                    (group in ('combined','obstacle') and metrics['closest_post_m']<=2.)):
                raise ValueError('Unverified passing trajectory')
            errors.append(error)
    result = dict(attempts=len(rows),passed=sum(r['outcome']=='PASS' for r in rows),
                  reserved=sum(r['split']=='reserved' for r in rows),
                  reserved_passes=sum(r['split']=='reserved' and r['outcome']=='PASS' for r in rows),
                  sha256=hashlib.sha256(raw).hexdigest(),
                  failures_by_reason=dict(failed_reasons),scenarios=dict(scenarios))
    if errors:
        result['mean_error_on_passing_tracks_m']=round(statistics.mean(errors),4)
    return result


def summarize(directory):
    groups = {g:report(g,(directory/(g+'.csv')).read_bytes()) for g in GROUPS}
    totals = {k:sum(r[k] for r in groups.values()) for k in ('attempts','passed','reserved','reserved_passes')}
    return dict(scope='Component and geometric simulations. No PX4 flights.',groups=groups,**totals)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,help='Output directory for fresh simulations')
    parser.add_argument('--jobs',type=int,choices=range(1,13),default=2)
    parser.add_argument('--groups',nargs='+',choices=GROUPS,default=list(GROUPS))
    parser.add_argument('--case',type=int,choices=None,help='Repeat one exercise by ID')
    args=parser.parse_args()
    if args.case is not None:
        if not 1<=args.case<=len(schedule()):
            parser.error('Invalid case number')
        actual=exercise(schedule()[args.case-1])
        print(json.dumps(actual,indent=2))
        return
    directory=args.run or BASE
    if args.run:
        directory.mkdir(parents=True,exist_ok=True)
        for group in args.groups:
            path=directory/(group+'.csv')
            if path.exists():
                raise FileExistsError(path)
            todo=[r for r in schedule() if r[1]==group]
            with ProcessPoolExecutor(max_workers=args.jobs) as pool:
                raw=encode(pool.map(exercise,todo,chunksize=8))
            checked=report(group,raw)
            with path.open('xb') as f:
                f.write(raw)
            print(group,checked['passed'],'/',checked['attempts'],flush=True)
        if not all((directory/(g+'.csv')).is_file() for g in GROUPS):
            print('Partial run. Other groups still required.')
            return
    result=summarize(directory)
    content=json.dumps(result,indent=2,sort_keys=True,allow_nan=False)+'\n'
    path=directory/'summary.json'
    if args.run:
        with path.open('x') as out:
            out.write(content)
    elif content!=path.read_text():
        raise ValueError('Summary or trial digest changed')
    print(result['passed'],'of',result['attempts'],'passed, including',
          result['reserved_passes'],'of',result['reserved'],'reserved cases.')
    if result['passed']!=result['attempts']:
        raise SystemExit(1)


if __name__=='__main__':
    main()
