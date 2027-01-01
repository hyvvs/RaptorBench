"""Compare SIH wind campaigns using paired flight and observation measurements.

Use --baseline DIR to write the 5.7 reference. Pass a new campaign directory
to compare it with that reference. Use --verify FILE to recheck compact results.
The output contains relative measurements and digests, with every outcome
counted. Observation profiles use common passes in the two tracking modes.
Error is the mean of per-flight reference errors. Qualifying time requires
continuous five-second periods at 55 ± 5 m including reported uncertainty.
The denominator covers all active guidance, including searches and diversions.
Height loss is the largest drop from the first active pose. Charge difference
uses the first and last simulated percentage readings during guidance. The
calibrated airspeed audit spans survey confirmation through Return request.
An airspeed audit problem remains visible alongside the mission outcome.
"""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
from statistics import mean

if __package__:
    from . import clips57 as clips, speed_audit
else:
    import clips57 as clips
    import speed_audit
import observation_time

HERE = Path(__file__).resolve().parent
REFERENCE = HERE/'wind_reference58.json'
MODES = (*clips.MODES, 'blocked_return')
LANDED = 'LANDED AND DISARMED'
SETTINGS = dict(goal_m=55, tolerance_m=5, minimum_s=5)
read, digest, require = clips.read, clips.digest, clips.require


def summarize_trace(path, record, result):
    mode = record['mode']
    timeline, goal = clips.guidance_review.read(path)
    require(len(timeline)==record['timing']['active_requests']
            and Counter(r['state'] for r in timeline)==result['active_requests']
            and round(min(r['actual'] for r in timeline),3)==record['minimum_survey_eas_mps'],
            'Active trace differs from campaign')
    require(all(r['height'] is not None for r in timeline), 'Missing height evidence')
    first, last = timeline[0], timeline[-1]
    metrics = dict(active_s=round(last['t']-first['t'],6),
                   drop_m=round(-min(r['height'] for r in timeline),3),
                   battery_start_pct=first['battery'], battery_end_pct=last['battery'],
                   elapsed_s=result['elapsed_from_start_s'][LANDED])
    if mode=='blocked_return':
        require(not record.get('tracking') and 'FOLLOW' not in result['active_requests']
                and result['recovery']['no_guidance_after_rejection'] is True, 'Invalid blocked return')
        return metrics
    require(goal==SETTINGS['goal_m'] and
            result['range_report']['follow']['sih_reference']==record['tracking']
            and record['interrupted_tracks_reacquired']==3, 'Invalid tracking evidence')
    span=clips.observation60.segments(timeline,goal,tolerance=SETTINGS['tolerance_m'],
                                     minimum_s=SETTINGS['minimum_s'])
    times=observation_time.measure(timeline,goal,tolerance=SETTINGS['tolerance_m'])
    metrics.update(mae_m=record['tracking']['mae_m'],clips=span['count'],
                   qualified_s=span['qualified_s'],follow_s=times['follow_s'],
                   supported_s=times['supported_s'],shortfall_s=times['speed_shortfall_s'])
    return metrics


def attempt(folder, record):
    row = {k:record[k] for k in ('mode','wind','outcome')}
    row['landed'] = record.get('last_phase')==LANDED
    folders = list(folder.glob('trial*'))
    sha = record.get('ulog_sha256')
    rows = list(folder.glob('trial*/log/*/*.ulg'))
    require((not sha and not rows) or (sha and len(rows)==1 and sha==digest(rows[0])),
            'Missing or changed PX4 log')
    row['ulog_sha256'] = sha
    if len(folders)==1:
        trial, = folders
        for key, filename in [('sortie','sortie.jsonl'),('trace','trace.json'),('scenario','scenario.json')]:
            path=trial/filename
            if path.is_file():
                row[key+'_sha256']=digest(path)
    if row['outcome']!='PASS':
        row['reason'] = record.get('problem') or record.get('error') or row['outcome']
        return row
    require(len(folders)==1 and sha and record.get('exit_code')==0, 'Invalid passing flight')
    result=read(trial/'result.json')
    cfg=read(trial/'scenario.json')
    blocked=row['mode']=='blocked_return'
    require(result['validation']=='PASS' and result['scenario']==cfg and result['ulog_sha256']==sha
            and result['telemetry_landed'] is True and result['telemetry_disarmed'] is True
            and cfg['px4_sha256']==record['px4_sha256'] and cfg['wind']==row['wind']
            and cfg['weak_track']==(not blocked) and cfg['blocked_return']==blocked
            and cfg['vertical_test']==(row['mode']=='vertical') and cfg['sim_speed']==4
            and cfg['desired_m']==SETTINGS['goal_m'] and cfg['minimum_m']==12
            and cfg['survey_seconds']==(45 if blocked else 120), 'Inconsistent scenario')
    row.update(summarize_trace(trial/'sortie.jsonl', record, result))
    try:
        air=speed_audit.inspect_case(folder,record)
    except ValueError as exc:
        # Keep the original outcome and record this separate between-request audit.
        row['air_problem']=str(exc)
    else:
        row.update(min_mps=air['min_mps'],max_mps=air['max_mps'],air_samples=air['count'],
                   air_outside=air['below']+air['above'])
    return row


def collect(folder):
    manifest=read(folder/'campaign.json')
    report=read(folder/'report.json')
    records=report['attempt_records']
    binary,_=clips.pins()
    require(report['attempts']==len(records)==len(manifest)==15,'Incomplete campaign')
    rows=[]
    for i,(case,r) in enumerate(zip(manifest,records),1):
        require(case['version']=='5.5' and case['repetition']==1 and case['sim_speed']==4
                and case['px4_sha256']==binary and all(r.get(k)==v for k,v in case.items()),
                'Changed run manifest')
        rows.append(attempt(folder/f'case-{i:02d}',r))
    require(sum(r['outcome']=='PASS' for r in rows)==report['mission_passes'] and
            sum(r['landed'] for r in rows)==report['reported_landed_and_disarmed'],
            'Campaign totals differ')
    return dict(settings=SETTINGS,px4_sha256=binary,campaign_sha256=digest(folder/'campaign.json'),
                report_sha256=digest(folder/'report.json'),attempts=rows)


def key(row):
    return row['mode'], row['wind']


def valid_sha(v):
    return isinstance(v,str) and len(v)==64 and all(c in '0123456789abcdef' for c in v)


def check(data):
    binary,_=clips.pins()
    require(data['settings']==SETTINGS and data['px4_sha256']==binary
            and valid_sha(data['campaign_sha256']) and valid_sha(data['report_sha256']),
            'Invalid wind study settings or source')
    rows=data['attempts']
    require(sorted(map(key,rows))==sorted((m,w) for m in MODES for w in clips.WINDS),
            'Missing or repeated scenario')
    seen=set()
    for r in rows:
        require(type(r['landed']) is bool and r['outcome'] in
                ('PASS','INCOMPLETE','MISSING','AUDIT_FAILED','PROCESS_FAILED'), 'Unknown outcome')
        sha=r['ulog_sha256']
        if sha is not None:
            require(valid_sha(sha) and sha not in seen,'Invalid or reused ULog')
            seen.add(sha)
        if r['outcome']!='PASS':
            require(r.get('reason') and 'mae_m' not in r and 'active_s' not in r,
                    'Failure must retain reason and cannot contribute observations')
            continue
        search=r['mode']=='blocked_return'
        require(r['landed'] and sha and 'reason' not in r and all(valid_sha(r.get(k+'_sha256'))
                for k in ('sortie','trace','scenario')), 'Missing confirmation or evidence')
        require(0<r['active_s']<=(55 if search else 120.25)
                and r['active_s']<r['elapsed_s']<math.inf and 0<=r['drop_m']<math.inf
                and all(v is None or 0<=v<=100 for v in (r['battery_start_pct'],r['battery_end_pct'])),
                'Invalid flight measurements')
        if not r.get('air_problem'):
            require(0<=r['air_outside']<=r['air_samples'] and r['air_samples']>=10
                    and 0<r['min_mps']<=r['max_mps']<math.inf,'Invalid airspeed audit')
        if search:
            require(all(k not in r for k in ('mae_m','clips','qualified_s','follow_s','supported_s')),
                    'No tracking metrics for a search-only flight')
        else:
            require(0<=r['mae_m']<math.inf and type(r['clips']) is int
                    and 0<=SETTINGS['minimum_s']*r['clips']<=r['qualified_s']
                    and (r['clips']==0)==(r['qualified_s']==0)
                    and r['qualified_s']<=r['supported_s']+.0001 and r['shortfall_s']>=0
                    and r['supported_s']+r['shortfall_s']<=r['follow_s']+.0001
                    and 0<r['follow_s']<=r['active_s']+.0001, 'Invalid observation measurements')
    return seen


def check_reference(data):
    check(data)
    _,logs=clips.pins()
    original=read(HERE/'clips57.json')
    clips.verify(original)
    traces={key(r):r for r in original['flights']}
    require(data['report_sha256']==original['report_sha256'], 'Changed 5.7 report')
    for row in data['attempts']:
        require(row['outcome']=='PASS' and logs[key(row)]==row['ulog_sha256'],'Changed 5.7 log')
        if key(row) in traces:
            prior=traces[key(row)]
            require(row['active_s']==prior['span_s'] and all(row[k]==prior[k]
                    for k in ('sortie_sha256','clips','qualified_s')), 'Changed 5.7 observation')


def profile(rows):
    if not rows:
        return None
    def total(k):
        return round(math.fsum(r[k] for r in rows),5)
    air=[r for r in rows if 'air_problem' not in r]
    battery=[r['battery_start_pct']-r['battery_end_pct'] for r in rows if
             None not in (r['battery_start_pct'],r['battery_end_pct'])]
    return dict(mean_flight_mae_m=round(mean(r['mae_m'] for r in rows),4),
                clips=sum(r['clips'] for r in rows),qualified_s=total('qualified_s'),
                active_s=total('active_s'),qualified_pct=round(100*total('qualified_s')/total('active_s'),2),
                follow_s=total('follow_s'),supported_s=total('supported_s'),
                shortfall_s=total('shortfall_s'),mean_drop_m=round(mean(r['drop_m'] for r in rows),4),
                min_mps=min((r['min_mps'] for r in air),default=None),air_audited=len(air),
                battery_pairs=len(battery),mean_battery_drop_pp=round(mean(battery),3) if battery else None)


def group(before,after):
    reference={key(r):r for r in before if r['outcome']=='PASS' and r['mode'] in clips.MODES}
    passed=[r for r in after if r['outcome']=='PASS']
    current=[r for r in passed if key(r) in reference]
    paired=[reference[key(r)] for r in current]
    return dict(attempts=len(after),passed=len(passed),landed=sum(r['landed'] for r in after),
                air_audited=sum('air_problem' not in r for r in passed),
                air_outside_samples=sum(r.get('air_outside',0) for r in passed),
                observation_attempts=sum(r['mode'] in clips.MODES for r in after),
                paired_flights=len(current),before=profile(paired),after=profile(current))


def comparison(data):
    before=read(REFERENCE)
    check_reference(before)
    seen=check(data)
    require(before['campaign_sha256']==data['campaign_sha256'], 'Different wind manifest')
    require(seen.isdisjoint(r['ulog_sha256'] for r in before['attempts']), 'Reused 5.7 ULog')
    old,new=before['attempts'],data['attempts']
    result=dict(all=group(old,new))
    for wind in clips.WINDS:
        result[wind]=group(old,[r for r in new if r['wind']==wind])
    return dict(reference_sha256=digest(REFERENCE),by_wind=result)


def verify(data):
    result=comparison(data)
    require(result==data['summary'],'Wind summary differs')
    return result['by_wind']['all']


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    source=parser.add_mutually_exclusive_group(required=True)
    source.add_argument('campaign',nargs='?',type=Path)
    source.add_argument('--baseline',type=Path)
    source.add_argument('--verify',type=Path)
    args=parser.parse_args()
    if args.baseline:
        data=collect(args.baseline)
        check_reference(data)
    elif args.verify:
        data=verify(read(args.verify))
    else:
        data=collect(args.campaign)
        data['summary']=comparison(data)
    print(json.dumps(data,indent=2,allow_nan=False))


if __name__=='__main__':
    main()
