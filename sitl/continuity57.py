"""One-variable sensitivity check. Reuse exactly the 700 combined seeds."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
from collections import Counter
import json
from pathlib import Path
if __package__:
    from . import grid57
else:
    import grid57
import kinematics57


def counterpart(row):
    trial=kinematics57.run('combined',int(row['seed']),stable_encounter=True)
    metrics=json.loads(row['metrics'])
    if trial['interruption']!=metrics['interruption']:
        raise ValueError('Different interruption schedule')
    return dict(id=int(row['id']),original=row['outcome'],alternative='PASS' if trial['passed'] else 'FAIL',
                interruption=metrics['interruption'],detail=trial['detail'])


def summarize(rows):
    expected=[k for k,g,_,_ in grid57.schedule() if g=='combined']
    if [r['id'] for r in rows]!=expected:
        raise ValueError('Incomplete sensitivity test')
    counts=Counter()
    for r in rows:
        counts[r['original']+'_to_'+r['alternative']]+=1
    return dict(cases=len(rows),with_injected_interruption=sum(r['interruption'] for r in rows),
                transitions=dict(counts),changed_ids=[r['id'] for r in rows if r['original']!=r['alternative']],
                alternative_failures={str(r['id']):r['detail'] for r in rows if r['alternative']=='FAIL'})


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--jobs',type=int,default=3,choices=range(1,13))
    args=parser.parse_args()
    file=grid57.BASE/'combined.csv'
    grid57.report('combined',file.read_bytes())
    with file.open(newline='') as stream:
        inputs=list(csv.DictReader(stream))
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        results=list(pool.map(counterpart,inputs,chunksize=8))
    print(json.dumps(summarize(results),indent=2,allow_nan=False))


if __name__=='__main__':
    main()
