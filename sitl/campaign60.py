"""Audit the 6.0 PX4 replay of the 900-case matrix against the 5.9 campaign.

Without --root, verify a published archive. With --root, audit the simulator
output. Partial collections are read-only and cannot replace a finished run.
"""
import argparse
import csv
import hashlib
import io
import json
import math
from pathlib import Path
import statistics
import sys

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0,str(HERE))
import campaign59 as prior
import landing_aim60 as aim

DEFAULT = HERE/'records60'
CASES, GROUND = prior.CASES, prior.GROUND
read, check, digest = prior.read, prior.check, prior.digest
BUILD = 'c4e098f4918582c4d1180d30d8c1461ee8e6982e7eb0affc6bb45116bf5262d4'
REFERENCES = {
    'records59/summary.json':'9fb0fcea1aed86bc49482e93bbf3775d3250214a177b84260c242b18418d70ca',
    'extra59.json':'aea013a51621529d503d216968ef197f91f2726343f20f8022fb0fc50a8f61a6',
    'warning_review59.json':'a53be5d65da7fa85180d621a763f1712f838457cbf4c93c2e76b355b5cabd417',
}
# The same pre-upload plan for every flight. Ground injections are separate.
PLAN = 'cc33bfe790f57e16dd9aaa4a37103956caa70c3508b1fccff4bcf690cb45ade5'
LANDING = dict(reference=[47.3962129,8.5479784],command=[47.3962129,8.5479599],lead_m=1.4)
GROUND_FILES = prior.GROUND_FILES
AIR_FILES = prior.AIR_FILES + [
    'sitl/landing_aim60.py','sitl/terrain_report.py','sitl/slide_comparison.py',
    'app/livox_input.py','app/field_plan.py','app/runway_link.py','app/runway_session.py',
    'app/px4_bridge.py','app/guidance_review.py','app/bird_stream.py',
]
SOURCES = {'ground':GROUND_FILES,'flight':AIR_FILES}
EXTRA = ['plan_sha256','aim_lead_m','contact_en_m','stop_en_m']
FIELDS = prior.FIELDS + EXTRA
CSV_FIELDS = (
    'id group wind_kind scenario planned_fault outcome prior_59 phase landed '
    'range_mae_m prior_mae_m paired_delta_m recovered max_delay_s min_separation_m min_post_m '
    'min_air_mps max_air_mps follow_s supported_s shortfall_s max_drop_m contact_m stop_m '
    'slide_m down_10cm_mps prior_contact_m prior_stop_m problem prior_problem').split()


def fingerprint(source,ground):
    roots={'flight':source,'ground':ground}
    return {k:{p:digest(roots[k]/p) for p in paths} for k,paths in SOURCES.items()}


def baseline():
    """Only the fixed 900-case 5.9 run can supply a prior outcome."""
    check(all(digest(HERE/p)==v for p,v in REFERENCES.items()),'Changed 5.9 reference')
    summary=prior.verify(prior.DEFAULT)
    check(summary['px4_sha256']==prior.BUILD==BUILD and summary['attempts']==900
          and summary['passed']==881 and summary['logs']==900,'Different reference or build')
    return {r['id']:r for r in prior.load_rows(prior.DEFAULT)}


def prior_logs(old):
    """Exclude the 85 extra 5.9 attempts as well as the main reference."""
    extra=read(HERE/'extra59.json')
    warnings=read(HERE/'warning_review59.json')
    logs={r['ulog_sha256'] for r in old.values()}
    logs.update(r['ulog_sha256'] for r in extra['fresh']+warnings['attempts'])
    logs.update(r['log'] for k in ('probe','confirm') for r in extra[k])
    logs.update(r['log'] for group in extra['crossings'].values() for r in group)
    check(len(logs)==985 and all(map(prior.valid_hash,logs)),'Incomplete 5.9 log list')
    return logs


def landing_evidence(row,work,raw):
    """Retain the actual aim and signed endpoints whenever the audit reached them."""
    result=dict.fromkeys(EXTRA)
    if row['group'] in GROUND:
        return result
    i=row['id']
    cfg=work/'scenario.json'
    if cfg.is_file():
        scenario=read(cfg)
        command=read(work/'fixture.plan')['mission']['items'][-1]
        plan_hash=digest(work/'fixture.plan')
        check(aim.record()==scenario.get('landing_aim')==LANDING and plan_hash==PLAN
              and command['command']==21 and command['params'][4:]==LANDING['command']+[0.],
              f'Wrong landing aim or mission plan {i}')
        result.update(plan_sha256=plan_hash,aim_lead_m=LANDING['lead_m'])
    flight=raw.get('landing')
    if flight:
        for k in ('contact','stop'):
            result[k+'_en_m']=flight[k] if k in flight else flight[k+'_offset_m_east_north']
    if row['outcome']=='PASS':
        report=read(work/'result.json')
        td=report['touchdown']
        check(flight and report['planned_contact_m_east_north']==[180,-170]
              and report['scenario']['landing_aim']==LANDING
              and td['allowed_radius_m']==35 and td['allowed_slide_m']==65
              and td['inside_touchdown_radius'] and td['inside_slide_limit']
              and abs(td['radial_error_m']-row['contact_m'])<=.0056
              and max(abs(x-y) for x,y in zip(td['offset_m_east_north'],result['contact_en_m'],
                                                strict=True))<=.0056,
              f'Changed touchdown reference or measurement {i}')
    return result


def collect(root,partial=False):
    """The original collector owns case identity, speed, physics and flight scoring."""
    rows=prior.collect(root,partial)
    if not rows:
        return rows
    if rows[0]['group']=='regression':
        regression=read(root/'regression/report.json')['attempt_records']
    for row in rows:
        i=row['id']
        if row['group']=='regression':
            raw=regression[i-1]
            work,=(root/'regression'/f'case-{i:02d}').glob('trial*')
        else:
            folder=root/'expanded'/f'case-{i:03d}'
            work=folder/'trial'
            raw=read(folder/'record.json')
        row.update(landing_evidence(row,work,raw))
    return rows


def checked_rows(rows,old):
    """Validate the additional fields, then pass the original columns to 5.9."""
    forbidden=prior_logs(old)
    core=[]
    for r in rows:
        i=r['id']
        check(set(r)==set(FIELDS),f'Wrong audit columns {i}')
        check(r['ulog_sha256'] not in forbidden,f'Reused 5.9 ULog {i}')
        if r['group'] in GROUND:
            check(all(r[k] is None for k in EXTRA),f'Unexpected ground landing data {i}')
        else:
            recorded=r['scenario_sha256'] is not None
            check((r['plan_sha256'],r['aim_lead_m'])==((PLAN,LANDING['lead_m']) if recorded
                                                     else (None,None)),f'Missing or changed aim {i}')
            check((r['contact_en_m'] is None)==(r['stop_en_m'] is None),f'Partial endpoints {i}')
            for k in ('contact','stop'):
                pair=r[k+'_en_m']
                if pair is None:
                    check(r['outcome']=='FAIL',f'Missing signed {k} {i}')
                    continue
                # Regression stores three decimal places per coordinate and radius.
                radius=math.hypot(*pair)
                if r['group']=='regression':
                    matches=abs(radius-r[k+'_m'])<=.00121
                else:
                    matches=round(radius,3)==r[k+'_m']
                    if r['outcome']=='PASS':
                        check(radius<=10.,f'Unrounded {k} outside 10 m in {i}')
                check(len(pair)==2 and math.isfinite(radius) and matches,f'Wrong signed {k} {i}')
            if r['outcome']=='PASS' and r['scenario']!='blocked_return':
                check(r['padded_m']==4.,f'Changed post margin {i}')
        core.append({k:r[k] for k in prior.FIELDS})
    return core


def recovery(rows):
    delays=sorted(d for r in rows for d in r['delays_s'])
    return dict(count=len(delays),mean_s=round(statistics.mean(delays),5) if delays else None,
                p95_s=delays[math.ceil(.95*len(delays))-1] if delays else None,
                max_s=max(delays,default=None))


def paired(old,rows):
    """Compare only shared passes, keeping both gained and lost cases visible."""
    data=prior.paired(old,rows)
    tracked=[r for r in rows if prior.qualifying(old[r['id']],r)]
    flights=[r for r in rows if r['landed'] and r['outcome']==old[r['id']]['outcome']=='PASS']
    data['landings']={'pairs':len(flights)}
    for name,pick in [('before',lambda r:old[r['id']]),('after',lambda r:r)]:
        subset=[pick(r) for r in flights]
        data['landings'][name]={k:prior.score.stats(subset,k) for k in
                                ('contact_m','stop_m','slide_m','down_10cm_mps')}
        if tracked:
            data[name]['recovery']=recovery([pick(r) for r in tracked])
    return data


def summarize(rows,partial=False,*,old=None):
    if old is None:
        old=baseline()
    # This applies the original limits and also rejects reused 5.5 and focused 5.8 logs.
    result=prior.summarize(checked_rows(rows,old),partial)
    result['vs59']=paired(old,rows)
    groups=result['by_group']
    for k,item in groups.items():
        item['vs59']=paired(old,[r for r in rows if r['group']==k])
    for k,item in result['regression_by_wind'].items():
        item['vs59']=paired(old,[r for r in rows if r['group']=='regression' and r['wind']==k])
    for k,item in result['by_wind_kind'].items():
        item['vs59']=paired(old,[r for r in rows if prior.wind_profile(r)==k])
    failures=[i for i in old if old[i]['outcome']=='FAIL']
    attempts=[r for r in rows if r['id'] in failures]
    result['prior_failures']=dict(
        scheduled=len(failures),attempts=len(attempts),passed=sum(r['outcome']=='PASS' for r in attempts),
        still_failing=[r['id'] for r in attempts if r['outcome']=='FAIL'],
        pending=[i for i in failures if i not in {r['id'] for r in attempts}],
        cases=[dict(id=r['id'],prior_problem=old[r['id']]['problem'],outcome=r['outcome'],
                    problem=r['problem'],landed=r['landed']) for r in attempts])
    result['recovery']=recovery([r for r in rows if r['outcome']=='PASS' and r['range_mae_m'] is not None])
    result['landing_aim']=dict(LANDING,plan_sha256=PLAN,
                               records=sum(bool(r['plan_sha256']) for r in rows))
    return result


def table(rows,old):
    out=io.StringIO()
    writer=csv.DictWriter(out,CSV_FIELDS,extrasaction='ignore',lineterminator='\n')
    writer.writeheader()
    for r in rows:
        a=old[r['id']]
        delta=round(r['range_mae_m']-a['range_mae_m'],4) if prior.qualifying(a,r) else None
        writer.writerow(dict(r,wind_kind=prior.wind_profile(r),prior_59=a['outcome'],
                             prior_mae_m=a['range_mae_m'],prior_problem=a['problem'],
                             prior_contact_m=a['contact_m'],prior_stop_m=a['stop_m'],
                             paired_delta_m=delta,max_delay_s=max(r['delays_s'] or [],default=None)))
    return out.getvalue().encode()


def assets(rows,sources):
    old=baseline()
    summary=summarize(rows,old=old)
    check(set(sources)==set(SOURCES) and all(set(sources[k])==set(paths)
          and all(map(prior.valid_hash,sources[k].values())) for k,paths in SOURCES.items()),
          'Missing or invalid source hashes')
    files={'results60.csv':table(rows,old)}
    for name,i in prior.batches():
        lines=[json.dumps([r[k] for k in FIELDS],allow_nan=False,separators=(',',':'))
               for r in rows[i-1:i+224]]
        files[name]=('{"columns":'+json.dumps(FIELDS)+',"rows":[\n'+',\n'.join(lines)+'\n]}\n').encode()
    meta=dict(summary=summary,modules=sources,references=REFERENCES,
              files={k:hashlib.sha256(v).hexdigest() for k,v in files.items()})
    files['summary.json']=(json.dumps(meta,allow_nan=False,sort_keys=True,indent=2)+'\n').encode()
    return summary,files


def load_rows(folder):
    rows=[]
    for name,i in prior.batches():
        batch=read(folder/name)
        check(batch['columns']==FIELDS and len(batch['rows'])==225 and batch['rows'][0][0]==i,
              f'Partial or reordered batch {name}')
        rows.extend(dict(zip(FIELDS,v,strict=True)) for v in batch['rows'])
    return rows


def verify(folder=DEFAULT,check_source=False):
    sources=read(folder/'summary.json')['modules']
    summary,files=assets(load_rows(folder),sources)
    check(all((folder/name).read_bytes()==v for name,v in files.items()),'Archive or summary mismatch')
    if check_source:
        check(fingerprint(HERE.parent,HERE.parent)==sources,'Changed flight or ground module')
    return summary


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,help='New run with regression, speed.json, expanded')
    parser.add_argument('--partial',action='store_true',help='Only finalized records. Cannot be exported')
    parser.add_argument('--source',type=Path,help='Frozen flight source for export')
    parser.add_argument('--ground-source',type=Path,help='Separate ground snapshot for export')
    parser.add_argument('--export',type=Path,help='New directory for all 900 records')
    parser.add_argument('--archive',type=Path,help='Previously published archive')
    parser.add_argument('--check-source',action='store_true',help='Check source hashes against this checkout')
    args=parser.parse_args()
    if args.root:
        if args.archive or (args.partial and args.export):
            parser.error('Cannot combine --root with --archive or publish a partial collection')
        if args.export and not args.source:
            parser.error('Supply --source when exporting')
        if not args.export and (args.source or args.ground_source or args.check_source):
            parser.error('Use --export to collect source hashes with a new run')
        rows=collect(args.root,args.partial)
        if args.export:
            hashes=fingerprint(args.source,args.ground_source or args.source)
            if args.check_source:
                check(hashes==fingerprint(HERE.parent,HERE.parent),'Source mismatch')
            summary,files=assets(rows,hashes)
            args.export.mkdir()
            for name,data in files.items():
                (args.export/name).write_bytes(data)
            check(summary==verify(args.export,args.check_source),'Archive failed verification')
        else:
            summary=summarize(rows,args.partial)
    else:
        if args.partial or args.export or args.source or args.ground_source:
            parser.error('Use --root to collect new records')
        summary=verify(args.archive or DEFAULT,args.check_source)
    print(json.dumps(summary,allow_nan=False,indent=2,sort_keys=True))


if __name__=='__main__':
    main()
