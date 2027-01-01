"""Recompute the 5.8 comparison, including the incomplete flights and retries."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import statistics

if __package__:
    from . import qualification57 as old, fresh58, study58, deadline58
else:
    import qualification57 as old, fresh58, study58, deadline58

prior=old.prior
read,require,digest=prior.read,prior.require,prior.digest
HERE=Path(__file__).resolve().parent
WIND=HERE/'wind_study58.json'
ARCHIVE=HERE/'qualification58.json'
BIN=read(old.ARCHIVE)['px4_sha256']
PARTS=('app/flight_dynamics.py app/flight_health.py app/survey_link.py app/flight_input.py '
       'app/local_guidance.py app/integrated_session.py app/route_recovery.py app/vertical_guidance.py '
       'app/horizon_scan.py sitl/sweep55.py sitl/mission.py sitl/flight55.py sitl/fresh58.py').split()
CASES={r['id']:r for r in fresh58.schedule()}
PAIRS=['base58','new58']
PROBES={f'probe58{rev}-{i}':{767 if i<=4 else 662} for rev in 'ab' for i in range(1,7)}
CONFIRM={f'confirm58-{v}-{i}':{767} for v in ('trial57b','trial58b') for i in range(1,4)}
CLOCKS={f'reclock58-{i}':{695} for i in range(1,4)}
GROUPS=dict(main58=prior.FULL|old.CHECK,ground58=prior.GROUND,solo58={59},busy58={59},**PROBES,**CONFIRM,**CLOCKS)


def fresh_trial(folder,case):
    raw=read(folder/'record.json')
    trial=folder/'trial'
    logs=list(trial.glob('log/*/*.ulg'))
    trace=trial/'sortie.jsonl'
    require(raw['case']==case and raw['px4_sha256']==BIN and len(logs)==1
            and digest(logs[0])==raw['ulog_sha256'],'Wrong flight or ULog')
    row=dict(id=case['id'],wind=case['wind'],seed=case['seed'],
             **prior.subset(raw,'outcome ulog_sha256 last_phase problem sortie.jsonl_sha256'))
    if raw['outcome']!='PASS':
        return row
    cfg=read(trial/'scenario.json')
    require(cfg['experiment']==case and cfg['survey_seconds']==case['survey_s']
            and cfg['sim_speed']==4 and cfg['px4_sha256']==BIN and cfg['wind']==case['wind']
            and cfg['desired_m']==55 and cfg['minimum_m']==12 and cfg['weak_track']
            and not cfg['blocked_return'] and cfg['release_check']
            and cfg['vertical_test']==case['vertical']
            and raw['landing']['mission_validation']=='PASS'
            and raw['physics']=='complete' and not raw['airspeed']['below']
            and not raw['airspeed']['above'] and digest(trace)==raw['sortie.jsonl_sha256']
            and digest(trial/'scenario.json')==raw['scenario.json_sha256'],'Invalid trial')
    timeline,goal=study58.clips.guidance_review.read(trace)
    clips=study58.clips.observation60.segments(timeline,goal,tolerance=5.,minimum_s=5.)
    require(goal==55 and len(timeline)==raw['timing']['active_requests'],'Unknown trace')
    return dict(row,mae_m=raw['range']['mae_m'],min_mps=raw['airspeed']['min_mps'],
                max_mps=raw['airspeed']['max_mps'],minimum_m=raw['minimum_m'],
                minimum_horizontal_m=raw['obstacle']['minimum_horizontal_m'],
                padded_horizontal_m=raw['obstacle']['padded_horizontal_m'],
                matched_course_requests=raw['obstacle']['matched_course_requests'],
                interruptions=raw['interruptions'],max_request_interval_ms=raw['timing']['max_request_interval_ms'],
                follow_s=raw['observation']['follow_s'],supported_s=raw['observation']['supported_s'],
                speed_shortfall_s=raw['observation']['speed_shortfall_s'],
                drop_m=raw['response57']['max_drop_m'],qualified_s=clips['qualified_s'],
                active_s=clips['span_s'],clips=clips['count'],vertical=sorted(set(raw['vertical'])),
                stop_m=round(math.hypot(*raw['landing']['stop']),4))


def collect(root):
    sources={rev:{p:digest(root/rev/p) for p in PARTS}
             for rev in ('trial57b','trial58a','trial58b')}
    for path,sha in read(old.ARCHIVE)['modules']['trial57b'].items():
        require(digest(root/'trial57b'/path)==sha,'Different baseline')
    groups={k:prior.compact(root/k,ids,BIN) for k,ids in GROUPS.items()}
    for name in GROUPS:
        for row in groups[name]:
            folder=root/name/f"case-{row['id']:03d}"
            raw=read(folder/'record.json')
            if 'response57' in raw:
                row['response57']=raw['response57']
            if 'rejected' in raw:
                row['rejected']=raw['rejected']
                trace=folder/'trial'/'sortie.jsonl'
                require(digest(trace)==row['sortie.jsonl_sha256'],'Rejection trace changed')
                last=next(r for r in reversed(list(map(json.loads,trace.read_text().splitlines())))
                          if 'rejected' in r)
                row['route_review']=prior.subset(last.get('route_review',{}),
                    'turn_vetoes candidates_checked last_positions_held rejected_turns')
    timings={k:deadline58.review_trace(root/k/'case-059/trial/sortie.jsonl')
             for k in ('solo58','busy58')}
    for name in PAIRS:
        groups[name]=[fresh_trial(root/('base58third' if name=='base58' and i>=911 else name)/
                                  f'case-{i:03d}',case) for i,case in CASES.items()]
    invalid=[]
    for i in range(911,916):
        rec=read(root/'base58'/f'case-{i:03d}'/'record.json')
        require(rec['outcome']=='FAIL' and rec['case']==dict(CASES[i],survey_s=60)
                and 'ulog_sha256' not in rec,'Unaccounted launch')
        invalid.append(dict(id=i,problem=rec['problem']))
    return dict(groups=groups,setup_refusals=invalid,timings=timings,modules=sources,px4_sha256=BIN,
                wind_sha256=digest(WIND),baseline_sha256=digest(old.ARCHIVE))


def check_fresh(r):
    case=CASES[r['id']]
    require(r['wind']==case['wind'] and r['seed']==case['seed'],'Changed wind or seed')
    if r['outcome']!='PASS':
        return
    require(r['minimum_m']>12 and r['matched_course_requests']>0 and
            r['minimum_horizontal_m']>r['padded_horizontal_m']>0 and r['interruptions']>=2
            and 9.1<=r['min_mps']<=r['max_mps']<=20 and 0<r['max_request_interval_ms']<250
            and 0<=r['mae_m']<math.inf and 0<=r['drop_m']<math.inf and 0<=r['stop_m']<=10
            and type(r['clips']) is int and 0<=5*r['clips']<=r['qualified_s']<=r['supported_s']+.0001
            and 0<=r['speed_shortfall_s']<=r['follow_s']-r['supported_s']+.0001
            and 0<r['follow_s']<=r['active_s']<=case['survey_s']+.25
            and (not case['vertical'] or {'CLIMB','DESCEND'}<=set(r['vertical'])),
            'Incomplete paired evidence')


def paired(before,after):
    pairs=prior.paired(before,after)
    for k,source in (('before',before),('after',after)):
        sample=[r for r in source if r['id'] in pairs['ids']]
        if not sample:
            continue
        def total(field):
            return round(math.fsum(r[field] for r in sample),5)
        pairs[k].update(clips=sum(r['clips'] for r in sample),
            qualified_s=total('qualified_s'),active_s=total('active_s'),
            qualified_percent=round(100*total('qualified_s')/total('active_s'),2),
            mean_drop_m=round(statistics.mean(r['drop_m'] for r in sample),4),
            mean_stop_m=round(statistics.mean(r['stop_m'] for r in sample),4))
    return pairs


def summarize(data):
    require(data['baseline_sha256']==digest(old.ARCHIVE) and data['wind_sha256']==digest(WIND)
            and data['px4_sha256']==BIN,'Changed source archive')
    require(set(data['modules'])=={'trial57b','trial58a','trial58b'} and
            all(set(m)==set(PARTS) and all(map(prior.valid_hash,m.values())) for m in data['modules'].values()),
            'Unknown module set')
    baseline=read(old.ARCHIVE)
    old.validate(baseline)
    seen={r['ulog_sha256'] for rows in baseline['trials'].values() for r in rows}
    wind=read(WIND)
    w=study58.verify(wind)
    require(not seen.intersection(study58.check(wind)),'Reused wind flight')
    seen.update(study58.check(wind))
    groups=data['groups']
    require(set(groups)==set(GROUPS)|set(PAIRS),'Missing group')
    require([x['id'] for x in data['setup_refusals']]==list(range(911,916)) and
            all('at least 70 survey seconds' in x['problem'] for x in data['setup_refusals']),
            'Unrecorded configuration error')
    for name,rows in groups.items():
        require(sorted(r['id'] for r in rows)==sorted(GROUPS.get(name,CASES)),'Missing case')
        for r in rows:
            sha=r['ulog_sha256']
            require(prior.valid_hash(sha) and sha not in seen,'Missing or reused log')
            seen.add(sha)
            require(r['outcome'] in ('PASS','FAIL','INCOMPLETE'),'Unknown outcome')
            if name in PAIRS:
                check_fresh(r)
            else:
                require(prior.CASES[r['id']]['seed']==r['seed'],'Changed seed')
            if r['outcome']!='PASS':
                require(r.get('problem'),'Missing failure reason')
                review=r.get('route_review')
                if review:
                    votes=Counter(t[-1] for t in review['rejected_turns'])
                    require(votes==review['turn_vetoes'] and sum(votes.values())==review['candidates_checked'],
                            'Incomplete turn review')
                continue
            require(not r.get('problem') and not r.get('rejected'),'Unexpected failure')
            if name=='ground58':
                require(r['takeoff'] is False and r['validation']=='PASS'
                        and r['release'] in ('WITHHELD','NOT_REQUESTED'),'Missing ground veto')
                continue
            require(r.get('last_phase')==prior.LAND and prior.valid_hash(r['sortie.jsonl_sha256']),
                    'Missing landing or trace')
            if name not in PAIRS:
                prior.check_flight(r)
                require(r['minimum_m']>12 and r['response57']['minimum_margin_ms']>=0
                        and r['response57']['watchdog_samples']>0,'Missing safety evidence')
    require(set(data['timings'])=={'solo58','busy58'},'Missing timing study')
    for name,t in data['timings'].items():
        require(t['sortie_sha256']==groups[name][0]['sortie.jsonl_sha256']
                and 0<=t['maxima']['elapsed_ns']<=deadline58.LIMIT and
                0<=t['reviewed_again']<=t['sent'] and t['sent']>0
                and t['total_read_batches']==sum(len(b['arrivals']) for b in t['batches'])
                and t['truncated']==0,'Missing deadline evidence')
    main=groups['main58']
    before=baseline['trials']['batch57b']
    anomaly=read(HERE/'clock58.json')
    require(any(r['id']==anomaly['case'] and r['outcome']=='FAIL' and
                r['ulog_sha256']==anomaly['ulog_sha256'] for r in main),'Missing clock conflict')
    result={}
    for name,ids in [('difficult',prior.FULL),('separate',old.CHECK),('all',prior.FULL|old.CHECK)]:
        current=[r for r in main if r['id'] in ids]
        base=[r for r in before if r['id'] in ids]
        result[name]=dict(baseline=old.totals(base),candidate=old.totals(current),
                          distance=prior.paired(base,current))
    fresh={}
    for wind_name in ('all',*fresh58.sweep55.WINDS):
        a,b=([r for r in groups[k] if wind_name=='all' or r['wind']==wind_name] for k in PAIRS)
        fresh[wind_name]=dict(baseline=old.totals(a),candidate=old.totals(b),distance=paired(a,b))
    return dict(original=result,fresh=fresh,wind=w,ground=old.totals(groups['ground58']),
                attempts=sum(len(v) for v in groups.values())+w['attempts'],
                clock_repeats=old.totals([row for name in CLOCKS for row in groups[name]]),
                confirmations={rev:old.totals([row for name in CONFIRM if rev in name
                                              for row in groups[name]]) for rev in ('trial57b','trial58b')},
                probes={rev:{str(i):old.totals([row for name in PROBES if name.startswith('probe58'+rev)
                                    for row in groups[name] if row['id']==i]) for i in (662,767)} for rev in 'ab'},
                deadlines={n:old.totals(groups[n]) for n in ('solo58','busy58')})


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path)
    parser.add_argument('--check-source',action='store_true')
    args=parser.parse_args()
    data=collect(args.root) if args.root else read(ARCHIVE)
    report=summarize(data)
    if args.check_source:
        require(all(digest(HERE.parent/p)==sha for p,sha in data['modules']['trial58b'].items()),
                'Changed controller or fixture')
    if not args.root:
        require(report==data['summary'],'Outdated results')
    print(json.dumps(dict(summary=report,**data) if args.root else report,
                     allow_nan=False,indent=2,sort_keys=True))


if __name__=='__main__':
    main()
