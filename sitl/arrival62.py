"""Audit 6.2 turn continuation, actual outcomes, and the same travel proxy as 6.1."""
import argparse
import json
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
import arrival61
import trials62 as trials
from campaign62 import read, digest, check

FILE = HERE/'arrival62.json'


def commands(work, row):
    trace=work/'sortie.jsonl'
    check(digest(trace)==row['trace'],'Unrecognized control trace')
    start=row['fixture']['t'] if row['fixture'] else None
    if start is None:
        return []
    with trace.open() as stream:
        samples=[r for r in map(json.loads,stream) if r.get('sent_s') is not None
                 and 0<=r['sent_s']-start<=8.]
    reviewed=[]
    for i, current in enumerate(samples):
        fb=current['feedback']
        remaining=fb.get('continued_response_s')
        if remaining is None:
            continue
        before=samples[i-3:i]
        check(len(before)==3 and fb['crossing_braking_model'] and
              fb['turn_vetoes'].get('moving_contact',0)>0,'Unconfirmed continuation')
        reviewed.append(dict(offset_s=round(current['sent_s']-start,6),remaining_s=remaining,
                             requests=[dict(t=r['monotonic_s'], course=r['command']['course'],
                                            state=r['command']['state'], pose=r['pose'])
                                       for r in [*before,current]]))
    return reviewed


def validate(data, details):
    check(set(details)==trials.logset(data),'Missing turn evidence')
    holds=0
    for series in details.values():
        for event in series:
            requests=event['requests']
            check(len(requests)==4 and .25<=event['remaining_s']<.35 and
                  0<=event['offset_s']<=8.,'Invalid continuing turn')
            last=requests[-1]['course']
            check(all(r['state']=='AVOID' and abs(math.remainder(r['course']-last,math.tau))
                      <=math.radians(1) for r in requests)
                  and abs(math.remainder(requests[-2]['course']-last,math.tau))<1e-8,
                  'Different requested course')
            check(all(.05<=b['t']-a['t']<=.15 for a,b in zip(requests,requests[1:])),
                  'Interrupted requests')
            holds+=1
    return dict(held_requests=holds,held_flights=sum(bool(v) for v in details.values()))


def collect(root, data):
    raw,incidents,turns={},{},{}
    for batch,rows in data['crossings'].items():
        for r in rows:
            work=root/batch/f"case-{r['case']['id']}"/'trial'
            sha=r['ulog_sha256']
            raw[sha]=arrival61.inspect(work,r)
            if not trials.verified(r):
                incidents[sha]=arrival61.incident(work,r)
            turns[sha]=commands(work,r)
    arrival61.validate_incidents(data,incidents)
    return dict(windows=raw,summary=arrival61.summarize(data,raw),incidents=incidents,
                continued=turns,counts=validate(data,turns))


def verify(data,file=FILE):
    evidence=read(file)
    check(validate(data,evidence['continued'])==evidence['counts'],'Incorrect hold count')
    return dict(**arrival61.verify(data,file),**evidence['counts'])


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--root',type=Path,help='Directory with cross1, cross2 and cross3 raw logs')
    cli.add_argument('--archive',type=Path,default=trials.REPEATS)
    cli.add_argument('--travel',type=Path,default=FILE)
    args=cli.parse_args()
    data=trials.audit(args.archive)
    result=collect(args.root,data) if args.root else verify(data,args.travel)
    print(json.dumps(result,allow_nan=False,sort_keys=True,separators=(',',':')))
