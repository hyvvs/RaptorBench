"""Audit the fixed development record and independent PX4 crossing repeats.

The main 900 cases are never included in the extra totals. The original
crossing fixture, command evidence, separation and tracking tests are reused.
"""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import sys

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
import campaign60 as main
import crossing59 as cross
import turn_room59
from campaign60 import read, digest, check

DEVELOPMENT=HERE/'development60.json'
REPEATS=HERE/'crossings60.json'
SCHEDULE={r['id']:r for r in cross.schedule()}
IDS=list(SCHEDULE)
PILOTS={
    'a':[1001,1002,1007,1008], 'b':[1001,1002,1007,1008],
    'c':IDS,'d':IDS[1::2],'e':IDS[1::2],'f':IDS[1::2],
    'g':IDS[1::2],'h':IDS,'i':[1002,1004,1006,1007,1008,1010],
    'j':[1003,1004,1007,1008,1010],
}
TRIALS={i:IDS for i in ('cross1','cross2','cross3')}
SOURCE=['app/avoidance_motion.py','app/local_guidance.py','app/integrated_session.py',
        'sitl/mission.py','sitl/landing_aim60.py','sitl/crossing59.py','sitl/lateral_exercise.py']


def sources(path):
    return {f:digest(path/f) for f in SOURCE}


def verify_raw(work,record):
    log,=(work/'log').glob('*/*.ulg')
    check(digest(log)==record['ulog_sha256'] and
          digest(work/'sortie.jsonl')==record['sortie.jsonl_sha256'],'Different flight evidence')


def crossing(folder,i,audit):
    raw=read(folder/'record.json')
    r=read(folder/'crossing.json')
    check(r['case']==raw['case']==SCHEDULE[i] and r['mission']==raw['outcome']
          and r['phase']==raw.get('last_phase') and r['problem']==raw.get('problem') and
          r['ulog_sha256']==raw['ulog_sha256'] and r['px4_sha256']==raw['px4_sha256']==main.BUILD and
          r['uncertainty_m']==1. and r['aligned'] is False,'Different crossing')
    work=folder/'trial'
    point=read(work/'lateral.json').get('crossing') if (work/'lateral.json').is_file() else None
    row={k:r[k] for k in ('case','mission','phase','problem','ulog_sha256','uncertainty_m','aligned')}
    row.update(trace=raw.get('sortie.jsonl_sha256'),fixture=point,
               review=r.get('review'),audit_error=r.get('audit_error'))
    if audit:
        verify_raw(work,raw)
        main.landing_evidence(dict(id=i,group='crossing',outcome='FAIL'),work,raw)
        if 'review' in r:
            check(cross.audit(work,raw)==r['review'],'Different continuous clearance')
        rows=[s for s in map(json.loads,(work/'sortie.jsonl').read_text().splitlines()) if 'pose' in s]
        if point:
            subset=[s for s in rows if 0<=s['scan_mid_s']-point['t']<=cross.LIFE]
            check(subset,'Missing encounter trace')
            events=turn_room59.read_timeline(folder,subset,point)
            # Do not infer the command from a hint or from a mode change.
            for field,key in [('crossing_lead_rad','hint_s'),('crossing_intercept','intercept_s')]:
                for s in subset:
                    if s.get('feedback',{}).get(field) and s.get('sent_s') is not None:
                        events[key]=round(s['sent_s']-point['t'],5)
                        break
            row.update(events=events,latest_scan_s=round(subset[-1]['scan_mid_s']-point['t'],5),
                       last_vetoes=subset[-1].get('route_review',{}).get('turn_vetoes',{}))
    return row


def replay(root,i,verify=True):
    path=root/'expanded'/f'case-{i:03d}'
    raw=read(path/'record.json')
    work=path/'trial'
    if verify:
        verify_raw(work,raw)
    row=main.prior.extract(main.CASES[i],raw,work)
    main.prior.validate([row],partial=True)
    return {k:row[k] for k in ('id','outcome','phase','problem','ulog_sha256','trace_sha256',
                                'delays_s','range_mae_m','contact_m','stop_m','min_post_m',
                                'min_separation_m','max_command_gap_ms')}


def collect(root,development=False):
    stages=PILOTS if development else TRIALS
    src=root/'candidate60' if development else root.parent/'trial60'
    data=dict(px4=main.BUILD,modules=sources(src),crossings={})
    for key,ids in stages.items():
        path=root/('try60'+key if development else key)
        check(sorted(int(p.name[5:]) for p in path.glob('case-*'))==ids,'Different crossing schedule')
        data['crossings'][key]=[crossing(path/f'case-{i}',i,not development or key=='h') for i in ids]
    if development:
        ids=[i for i,r in main.baseline().items() if r['outcome']!='PASS']
        data.update(replays={k:[replay(root/k,i) for i in ids] for k in ('baseline60','probe60')},
                    aim=[replay(root/'aim60',i,False) for i in (75,104)])
    return data


def verified(r):
    # Identical criteria to extra59.review_motion, not just the mission flag.
    d=r['review']
    return bool(r['mission']=='PASS' and d and d['minimum_m']>cross.PAD
                and d['matched_requests'] and d['observed'] and d['motion_veto_scans']
                and d['follow_after_s'] is not None)


def counts(rows):
    passes=[r for r in rows if verified(r)]
    return dict(attempts=len(rows),appeared=sum(bool(r['fixture']) for r in rows),
                missions=sum(r['mission']=='PASS' for r in rows),
                verified=len(passes),failed=[r['case']['id'] for r in rows if not verified(r)],
                with_clearance=sum(bool(r['review']) and r['review']['minimum_m']>cross.PAD for r in rows),
                minimum_m=min((r['review']['minimum_m'] for r in passes),default=None),
                maximum_m=max((r['review']['minimum_m'] for r in passes),default=None),
                latest_follow_s=max((r['review']['follow_after_s'] for r in passes),default=None))


def logset(data):
    logs=[r['ulog_sha256'] for group in data['crossings'].values() for r in group]
    logs.extend(r['ulog_sha256'] for rows in data.get('replays',{}).values() for r in rows)
    logs.extend(r['ulog_sha256'] for r in data.get('aim',[]))
    check(len(logs)==len(set(logs)) and all(map(main.prior.valid_hash,logs)),'Missing or reused log')
    return set(logs)


def summarize(data,development=False):
    old=main.baseline()
    logs=logset(data)
    check(not logs.intersection(main.prior_logs(old)) and data['px4']==main.BUILD,'Build or log mismatch')
    check(set(data['modules'])==set(SOURCE) and all(map(main.prior.valid_hash,data['modules'].values())),
          'Missing source fingerprints')
    schedule=PILOTS if development else TRIALS
    check(set(data['crossings'])==set(schedule),'Missing batch')
    all_rows=[]
    for key,ids in schedule.items():
        rows=data['crossings'][key]
        for r,i in zip(rows,ids,strict=True):
            check(r['case']==SCHEDULE[i] and r['mission'] in ('PASS','FAIL')
                  and r['aligned'] is False and r['uncertainty_m']==1. and
                  (r['mission']=='FAIL')==bool(r['problem']) and
                  bool(r['audit_error'])!=bool(r['review']) and main.prior.valid_hash(r['trace']),
                  'Invalid crossing evidence')
            point=r['fixture']
            if point:
                check(abs(point['straight_s']*point['ground_speed']-43.)<1.e-5 and
                      abs(math.hypot(*point['velocity'])-4.)<1.e-6,'Different moving point')
            if r['review']:
                d=r['review']
                check(d['fixture']==point and 0<=d['closest_s']<=cross.LIFE and
                      d['minimum_m']>=0 and 0<=d['motion_veto_scans']<=d['observed'] and
                      0<=d['matched_requests']<=d['observed'] and
                      (d['follow_after_s'] is None or 0<=d['follow_after_s']<=cross.LIFE+3),
                      'Invalid crossing review')
            if verified(r):
                check(r['phase']==main.prior.review56.LAND and
                      0<=r['review']['first_match_s']<=r['review']['closest_s'],'Invalid verified pass')
            if (not development or key=='h') and point:
                events=r['events']
                check(all(0<=dt<=8.2 for dt in events.values()) and
                      ('px4_course_s' not in events or events['px4_course_s']>=events['avoid_s'])
                      and (not verified(r) or all(k in events for k in
                           ('echo_s','avoid_s','px4_course_s','motion_veto_s'))),'Missing event evidence')
        all_rows.extend(rows)
    summary=dict(logs=len(logs),batches={k:counts(rows) for k,rows in data['crossings'].items()})
    if development:
        ids=[i for i,r in old.items() if r['outcome']!='PASS']
        check(set(data['replays'])=={'baseline60','probe60'} and len(ids)==19 and len(logs)==99,
              'Missing replays')
        for k,rows in [*data['replays'].items(),('aim',data['aim'])]:
            check([r['id'] for r in rows]==([75,104] if k=='aim' else ids),'Different failure set')
            for r in rows:
                check(r['outcome'] in ('PASS','FAIL') and (r['outcome']=='FAIL')==bool(r['problem'])
                      and main.prior.valid_hash(r['trace_sha256']) and (r['outcome']=='FAIL' or
                      (r['phase']==main.prior.review56.LAND and r['stop_m']<=10
                       and r['contact_m']<=10 and r['min_post_m']>4 and r['min_separation_m']>12)),
                      'Invalid repeat')
            summary[k]=dict(passed=sum(r['outcome']=='PASS' for r in rows),attempts=len(rows))
    else:
        check(len(logs)==30,'Missing confirmation runs')
        summary.update(overall=counts(all_rows),
            by_case={str(i):counts([r for r in all_rows if r['case']['id']==i]) for i in IDS},
            failures=dict(Counter(r['problem'] or r['audit_error'] or 'Unverified evidence'
                                  for r in all_rows if not verified(r))))
    return summary


def audit(file,development=False,check_source=False):
    data=read(file)
    check(data['summary']==summarize(data,development),'Inconsistent comparison')
    if check_source:
        check(data['modules']==sources(HERE.parent),'Different flight source')
    return data


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--root',type=Path,help='Directory containing the three crossing batches')
    cli.add_argument('--development',action='store_true',help='Use historical trial layout for the pre-freeze study')
    cli.add_argument('--check-source',action='store_true')
    a=cli.parse_args()
    if a.root:
        d=collect(a.root,a.development)
        if a.check_source:
            check(d['modules']==sources(HERE.parent),'Different flight source')
        d['summary']=summarize(d,a.development)
        print(json.dumps(d,allow_nan=False,indent=2,sort_keys=True))
    else:
        d=audit(DEVELOPMENT if a.development else REPEATS,a.development,a.check_source)
        print(json.dumps(d['summary'],allow_nan=False,indent=2))
