"""Audit the separate advance-warning simulation. These flights do not enter the 900."""
import argparse
import json
from pathlib import Path
import math
import sys
from unittest.mock import patch

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
import campaign59 as main
import early59 as test
import extra59 as extra
from crossing59 import schedule
from sweep55 import digest

ARCHIVE=HERE/'warning_review59.json'
SCRIPTS=('early59.py','crossing59.py')


def collect(root):
    attempts=[]
    for case in schedule():
        for arm in ('standard','advance'):
            folder=root/arm/f"case-{case['id']}"
            raw,rows=extra.inspect(folder,case)
            data=main.read(folder/'advance.json')
            main.check(data['ulog_sha256']==raw['ulog_sha256'] and
                       data['mission']==raw['outcome'] and data['alert']==(arm=='advance')
                       and data['trace']==raw['sortie.jsonl_sha256'],'Different flight')
            if 'review' in data:
                with patch.object(test.c,'LIFE',11.):
                    main.check(test.c.audit(folder/'trial',raw)==data['review'],'Different crossing audit')
            point=main.read(folder/'trial/lateral.json').get('crossing')
            if point:
                main.check(abs((point['straight_s']-test.LEAD)*point['ground_speed']-43.)<1e-5,
                           'Wrong advance time')
            final=rows[-1]
            veto=final.get('route_review',{}).get('turn_vetoes')
            attempts.append(dict(data,fixture=point,vetoes=veto,
                                 refusal_s=round(final['scan_mid_s']-point['t'],5) if veto and point else None))
    return dict(attempts=attempts,modules={k:digest(HERE/k) for k in SCRIPTS})


def summarized(data):
    main.check(len(data['attempts'])==20 and all(data['modules'][k]==digest(HERE/k) for k in SCRIPTS),
               'Wrong attempt count or fixture version')
    logs=set()
    result={}
    for arm,side in (('standard',False),('advance',True)):
        rows=[r for r in data['attempts'] if r['alert']==side]
        main.check(len(rows)==10,'Missing trial')
        for r,c in zip(rows,schedule(),strict=True):
            main.check(all(r[k]==c[k] for k in ('id','wind','side')) and
                     r['px4_sha256']==main.BUILD and main.valid_hash(r['ulog_sha256'])
                     and main.valid_hash(r['trace']) and r['ulog_sha256'] not in logs,'Reused flight')
            logs.add(r['ulog_sha256'])
            main.check(r['mission'] in ('PASS','FAIL') and (r['mission']=='PASS')==(not r['problem'])
                       and (r['alert'] or r['preferences']==0)
                       and (not r['preferences'] or r['activated'] is not None)
                       and bool(r.get('audit_error'))!=bool(r.get('review')),'Missing review')
        result[arm]=dict(attempts=len(rows),passed=sum(r['mission']=='PASS' for r in rows),
                         appeared=sum(bool(r['fixture']) for r in rows),
                         changed=sum(r['preferences']>0 for r in rows),
                         refused=sum(r['refusal_s'] is not None for r in rows),
                         projected=sum('moving_contact' in (r['vetoes'] or {}) for r in rows),
                         observed_clearance=sum(r['mission']=='PASS' and r.get('review') is not None
                            and r['review']['minimum_m']>test.c.PAD and r['review']['follow_after_s'] is not None
                            for r in rows))
    return result


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--root',type=Path)
    args=cli.parse_args()
    data=collect(args.root) if args.root else main.read(ARCHIVE)
    result=summarized(data)
    if not args.root:
        main.check(result==data['summary'],'Outdated results')
    print(json.dumps(dict(**data,summary=result) if args.root else result,indent=2,allow_nan=False))
