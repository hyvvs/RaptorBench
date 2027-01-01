"""Audit 45 campaign flights and separate wind, recovery and crossing repeats."""
import argparse
from collections import Counter
import json
from pathlib import Path
import math
import sys

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
import campaign59 as main
import crossing59 as cross
import qualification58 as q
import study58 as wind
import turn_room59

read,check,digest=q.read,q.require,q.digest
EXTRA=HERE/'extra59.json'
SOURCES=['app/local_guidance.py','app/flight_dynamics.py','app/avoidance_motion.py',
         'sitl/mission.py','sitl/crossing59.py','sitl/fresh58.py']
SENSITIVITIES={'crossing':1.,'crossing25':.25,'crossing50':.5,'aligned':1.}


def source(root):
    return {f:digest(root/f) for f in SOURCES[:4]}


def inspect(folder,case):
    raw=read(folder/'record.json')
    work=folder/'trial'
    log,=work.glob('log/*/*.ulg')
    trace=work/'sortie.jsonl'
    check(raw['case']==case and raw['px4_sha256']==q.BIN and
          raw['ulog_sha256']==digest(log) and raw['sortie.jsonl_sha256']==digest(trace),
          'Log mismatch')
    return raw,[r for r in map(json.loads,trace.read_text().splitlines()) if 'pose' in r]


def motion_trial(root,k,c):
    folder=root/k/('case-%03d'%c['id'])
    raw,rows=inspect(folder,c)
    audit=read(folder/'crossing.json')
    check(audit['case']==c and audit['px4_sha256']==q.BIN and audit['mission']==raw['outcome']
          and audit['ulog_sha256']==raw['ulog_sha256'] and audit.get('uncertainty_m',1.)==SENSITIVITIES[k] and audit.get('aligned',False)==(k=='aligned'),
          'Crossing record mismatch')
    item=read(folder/'trial/lateral.json').get('crossing')
    start=item['t'] if item else None
    review=rows[-1].get('route_review',{})
    flags=review.get('turn_vetoes',{})
    check(Counter(a[-1] for a in review.get('rejected_turns',()))==flags and
          sum(flags.values())==review.get('candidates_checked',0),'Incomplete path evidence')
    relevant=[r for r in rows if start is not None and r['scan_mid_s']>=start-1e-6]
    if item:
        check(abs(math.hypot(*item['velocity'])-4.)<1e-6
              and abs(item['straight_s']*item['ground_speed']-43.)<1e-5,'Wrong crossing')
    if 'review' in audit:
        check(audit['review']==cross.audit(folder/'trial',raw),'Crossing review changed')
    return dict(aligned=k=='aligned',id=c['id'],wind=c['wind'],side=c['side'],error_m=SENSITIVITIES[k],
                phase=audit['phase'],mission=audit['mission'],problem=audit['problem'],
                log=raw['ulog_sha256'],trace=raw['sortie.jsonl_sha256'],fixture=item,
                refused_s=round(rows[-1]['scan_mid_s']-start,4) if relevant and flags else None,
                vetoes=flags,avoids=sum(r.get('command',{}).get('state')=='AVOID' for r in relevant),
                events=turn_room59.read_timeline(folder,relevant,item) if item else {},
                final_geometry=turn_room59.capture(folder,rows[-1]) if SENSITIVITIES[k]==1. and flags else None,
                audit_error=audit.get('audit_error'),review=audit.get('review'))


def recovery_trial(folder):
    raw,rows=inspect(folder/'case-767',main.CASES[767])
    relevant=[r for r in rows if abs(r.get('feedback',{}).get('recovery_adjustment_rad',0.))>1.e-6]
    return dict(log=raw['ulog_sha256'],trace=raw['sortie.jsonl_sha256'],
                passed=raw['outcome']=='PASS',problem=raw.get('problem'),
                phase=raw.get('last_phase'),adjusted=len(relevant),
                minimum_m=raw.get('minimum_m'),interruptions=raw.get('interruptions'),
                error_m=raw.get('range',{}).get('mae_m'))


def collect(root):
    reg=root/'regression'
    report=read(reg/'report.json')
    rows=report['attempt_records']
    check(len(rows)==45,'Incomplete regression series')
    flights=[dict(id=i,**wind.attempt(reg/f'case-{i:02d}',r)) for i,r in enumerate(rows,1)]
    variants={k:[motion_trial(root,k,c) for c in cross.schedule()] for k in SENSITIVITIES}
    return dict(regression=flights,probe=[recovery_trial(root.parent/f'probe59-{i}') for i in range(1,6)],
                confirm=[recovery_trial(root/f'confirm{i}') for i in range(1,6)],
                fresh=[q.fresh_trial(root/'fresh'/f'case-{i}',case) for i,case in q.CASES.items()],
                crossings=variants,probe_sources=source(root.parent/'probe59'),binary=q.BIN,
                controller=source(root.parent/'trial59'),baseline=digest(q.ARCHIVE),
                fixture={f:digest(HERE.parent/f) for f in SOURCES[4:]})


def review_motion(rows,error):
    check(len(rows)==10,'Incomplete crossing batch')
    for r,c in zip(rows,cross.schedule(),strict=True):
        check((r['id'],r['wind'],r['side'],r['error_m'])==(c['id'],c['wind'],c['side'],error),
              'Changed crossing fixture')
        check(r['mission'] in ('PASS','FAIL') and bool(r['problem'])==(r['mission']=='FAIL')
              and q.prior.valid_hash(r['trace']) and bool(r['review'])!=bool(r['audit_error'])
              and (r['refused_s'] is None or (r['fixture'] and r['refused_s']>=0 and r['vetoes'])),
              'Invalid crossing outcome')
        ev=r['events']
        check(all(0<=v<=8.2 for v in ev.values()) and (not ev or r['fixture'])
              and ('px4_course_s' not in ev or ev['px4_course_s']>=ev['avoid_s'])
              and ('motion_veto_s' not in ev or r['refused_s'] is None
                   or ev['motion_veto_s']<=r['refused_s']+.00005),'Invalid event times')
    cut=[r for r in rows if r['refused_s'] is not None]
    passed=[r for r in rows if r['mission']=='PASS' and r['review'] and
            r['review']['minimum_m']>cross.PAD and r['review']['matched_requests'] and
            r['review']['observed'] and r['review']['motion_veto_scans'] and
            r['review']['follow_after_s'] is not None]
    estimates={str(r['id']):turn_room59.prove(r['final_geometry'],cross.STANDARD())
               for r in cut if r['final_geometry']}
    check(error!=1. or len(estimates)==len(cut),'Missing projected geometry')
    return dict(turns=estimates,attempts=len(rows),appeared=sum(bool(r['fixture']) for r in rows),
                refused_after_appearance=len(cut),motion_veto=sum('moving_contact' in r['vetoes'] for r in cut),
                started_avoidance=sum(r['avoids']>0 for r in rows),
                with_echo=sum('echo_s' in r['events'] for r in rows),
                with_px4_course=sum('px4_course_s' in r['events'] for r in rows),
                first_motion_veto_at_refusal=sum('motion_veto_s' in r['events'] and
                    abs(r['events']['motion_veto_s']-r['refused_s'])<.0001 for r in cut),
                mission_pass=sum(r['mission']=='PASS' for r in rows),verified=len(passed),
                first_refusal_s=min((r['refused_s'] for r in cut),default=None),
                last_refusal_s=max((r['refused_s'] for r in cut),default=None))


def summarize(data,archive):
    check(data['binary']==q.BIN and digest(q.ARCHIVE)==data['baseline'],'Different PX4 or baseline')
    check(data['controller']=={f:archive['modules']['flight'][f] for f in SOURCES[:4]},
          'Different campaign source')
    before=read(q.ARCHIVE)
    old_wind=read(q.WIND)['attempts']
    seen={r['ulog_sha256'] for r in main.load_rows(main.DEFAULT)}
    seen.update(r['ulog_sha256'] for r in old_wind)
    seen.update(r['ulog_sha256'] for group in before['groups'].values() for r in group)
    def unique(sha):
        check(q.prior.valid_hash(sha) and sha not in seen,'Reused PX4 attempt')
        seen.add(sha)
    for r,case in zip(data['regression'],main.load_rows(main.DEFAULT)[:45],strict=True):
        check(r['id']==case['id'] and r['ulog_sha256']==case['ulog_sha256'] and
              r['outcome']==case['original_outcome'] and r['mode']==main.CASES[r['id']]['mode']
              and r['wind']==main.CASES[r['id']]['wind'],'Mismatched regression campaign')
    check([r['id'] for r in data['fresh']]==list(q.CASES),'Missing extra wind flight')
    for r in data['fresh']:
        unique(r['ulog_sha256'])
        q.check_fresh(r)
    result={'additional_attempts':65}
    for group in ('probe','confirm'):
        check(len(data[group])==5,'Missing repeat')
        for r in data[group]:
            unique(r['log'])
            check(q.prior.valid_hash(r['trace']) and bool(r['problem'])!=r['passed'] and
                  (not r['passed'] or (r['minimum_m']>12 and r['phase']==wind.LANDED and
                                       r['interruptions']>=2 and r['error_m']>=0)),'Invalid recovery')
        result[group]=dict(attempts=5,passed=sum(r['passed'] for r in data[group]),
                           active=sum(r['adjusted']>0 for r in data[group]))
    check(data['crossings'].keys()==SENSITIVITIES.keys(),'Missing sensor comparison')
    result['crossings']={}
    for k,error in SENSITIVITIES.items():
        rows=data['crossings'][k]
        for r in rows:
            unique(r['log'])
        check(all(r['aligned']==(k=='aligned') for r in rows),'Different echo alignment')
        result['crossings'][k]=review_motion(rows,error)
    result['wind']={}
    for key in ('all',*main.sweep55.WINDS):
        def subset(rows):
            return [r for r in rows if key=='all' or r['wind']==key]
        current=subset(data['fresh'])
        # Compare each regression repetition against the single 5.8 run.
        # The baseline reference is reused, not three independent trials.
        result['wind'][key]=dict(standard=wind.group(old_wind,subset(data['regression'])),
                                  fresh=q.paired(subset(before['groups']['new58']),current),
                                  additional=q.old.totals(current))
    return result


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--root',type=Path)
    cli.add_argument('--check-source',action='store_true')
    args=cli.parse_args()
    data=collect(args.root) if args.root else read(EXTRA)
    archive=read(main.DEFAULT/'summary.json')
    result=summarize(data,archive)
    if args.check_source:
        check(data['controller']==source(HERE.parent) and
              all(digest(HERE.parent/p)==sha for p,sha in data['fixture'].items()),'Changed sources')
    if not args.root:
        check(data['summary']==result,'Outdated summary')
    print(json.dumps(dict(**data,summary=result) if args.root else result,allow_nan=False,indent=2))
