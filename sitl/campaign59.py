"""Audit a 900-case PX4 run against the frozen 5.5 matrix.

With no arguments rederive the tables from the checked-in compact audit rows.
Use --root on a new run directory. --partial is read-only and cannot publish.
The ground and flight source snapshots may differ, so fingerprint both.
"""
import argparse
from collections import Counter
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
    sys.path.insert(0, str(HERE))
import results55 as score
import review56
import sweep55

DEFAULT = HERE / 'records59'
CASES = review56.CASES
GROUND = sweep55.GROUND
BUILD = score.load(HERE / 'evidence55.json')['px4_sha256']
check, read, digest = score.check, score.load, sweep55.digest
valid_hash = review56.valid_hash
COMMON = ('app/flight_input.py app/flight_health.py app/survey_link.py app/integrated_session.py '
          'sitl/mission.py sitl/sweep55.py sitl/startup_health.py sitl/ulog_timeline.py').split()
GROUND_FILES = COMMON + ['sitl/faults55.py','sitl/sensor_dropout.py']
AIR_FILES = COMMON + (
    'app/avoidance_motion.py app/flight_dynamics.py app/local_guidance.py app/horizon_scan.py '
    'app/route_recovery.py app/vertical_guidance.py app/observation_time.py app/watchdog58.py '
    'sitl/campaign.py sitl/flight55.py sitl/validate.py sitl/speed_audit.py sitl/physics55.py '
    'sitl/lateral_exercise.py sitl/vertical_report.py sitl/range_report.py sitl/long_survey.py '
    'sitl/landing_series.py sitl/performance57.py sitl/camera_loop55.py').split()
FIELDS = (
    'id group seed wind wind_kind scenario planned_fault verified_fault outcome phase landed '
    'problem rejected survey_s to_disarm_s speed_samples min_air_mps max_air_mps max_speed_gap_ms '
    'below_samples above_samples max_command_gap_ms range_mae_m p95_abs_error_m measurement_mae_m '
    'min_separation_m recovered min_post_m visible_s follow_s within_s supported_s longest_supported_s '
    'shortfall_s contact_m stop_m slide_m down_10cm_mps ulog_sha256 trace_sha256 views_sha256 '
    'scenario_sha256 audit_sha256 original_outcome takeoff recovery_reason no_guidance_after_rejection '
    'vertical matched_requests padded_m delays_s max_drop_m minimum_margin_ms').split()
CSV_FIELDS = (
    'id group wind_kind scenario planned_fault outcome prior_55 phase landed '
    'range_mae_m prior_mae_m paired_delta_m recovered max_delay_s min_separation_m min_post_m '
    'min_air_mps max_air_mps follow_s supported_s shortfall_s max_drop_m contact_m stop_m problem').split()


def fingerprint(source, ground):
    return {name: {p:digest(root/p) for p in paths}
            for name, root, paths in [('flight',source,AIR_FILES),('ground',ground,GROUND_FILES)]}


def baseline():
    """Use only the completed replacement run, never the incomplete earlier run."""
    file = HERE/'results55.csv'
    historical = read(HERE/'evidence55.json')
    check(digest(file)==historical['results55.csv_sha256'],'Changed 5.5 reference')
    result = {}
    with file.open(newline='') as stream:
        for c,r in zip(CASES.values(),csv.DictReader(stream),strict=True):
            i = c['id']
            check(int(r['id'])==i and c['group']==r['group'] and c['seed']==int(r['seed']),
                  f'5.5 case mismatch {i}')
            result[i] = dict(id=i, outcome=r['outcome'], ulog_sha256=r['ulog_sha256'],
                             landed=r['landed']=='True', **{k:float(r[k]) if r[k] else None
                              for k in ('range_mae_m','follow_s','supported_s','shortfall_s')})
    check(sum(r['outcome']=='PASS' for r in result.values())==historical['passed'],
          '5.5 outcome count changed')
    return result


def focused():
    ref = read(HERE/'qualification58.json')
    check(ref['px4_sha256']==BUILD,'5.8 binary mismatch')
    return {r['id']:dict(id=r['id'],outcome=r['outcome'],landed=r.get('last_phase')==review56.LAND,
                         ulog_sha256=r['ulog_sha256'],range_mae_m=r.get('mae_m'),follow_s=r.get('follow_s'),
                         supported_s=r.get('supported_s'),shortfall_s=r.get('speed_shortfall_s'))
            for r in ref['groups']['main58']}


def expected(c):
    blocked = c.get('mode')=='blocked_return'
    return dict(desired_m=55, minimum_m=12, px4_sha256=BUILD, version='5.5',
                precision=True, release_check=True, wind=c['wind'], weak_track=not blocked,
                blocked_return=blocked, vertical_test=c.get('vertical',c.get('mode')=='vertical'),
                survey_seconds=c.get('survey_s',45 if blocked else 120),
                experiment=None if c['group']=='regression' else c, sim_speed=c['sim_speed'],
                speed_weight=.4, slowdown_intervals=0, flare_time=.3, flare_pitch=4., flare_height=.6)


def extract(c, raw, work, speed=None):
    """Reuse the 5.5 pass criteria and keep the original outcome before extra audits."""
    i = c['id']
    regression, ground = c['group']=='regression', c['group'] in GROUND
    check(raw['px4_sha256']==BUILD, f'Different PX4 binary {i}')
    if regression:
        check(raw['version']=='5.5' and all(raw[k]==c[k] for k in ('wind','mode','repetition','sim_speed'))
              and speed['case']==i and speed['outcome']==raw['outcome']
              and speed['ulog_sha256']==raw.get('ulog_sha256') and speed['mode']==c['mode']
              and speed['wind']==c['wind'], f'Wrong regression or speed record {i}')
    else:
        check(raw['case']==c and raw['outcome'] in ('PASS','FAIL'), f'Wrong expansion case {i}')
    physics = work/'physics.json'
    row = score.flat(c,raw,speed,read(physics) if physics.exists() else None)
    logs = list(work.glob('log/*/*.ulg'))
    if logs or (regression and raw.get('ulog_sha256')):
        check(len(logs)==1 and digest(logs[0])==raw.get('ulog_sha256'), f'Different log {i}')
    for name in ('scenario.json','sortie.jsonl','views.json','trace.json'):
        file = work/name
        if file.is_file() and not regression:
            check(digest(file)==raw.get(name+'_sha256'), f'Different {name} for {i}')
    cfg = work/'scenario.json'
    trace = work/'sortie.jsonl'
    if regression and trace.is_file():
        row['trace_sha256'] = digest(trace)
    obstacle = raw.get('obstacle') or raw.get('lateral_avoidance') or {}
    response = raw.get('response57',{})
    rec = raw.get('recovery',{})
    audit = work/'result.json'
    row.update(original_outcome=raw['outcome'], takeoff=raw.get('response',{}).get('takeoff'),
               scenario_sha256=digest(cfg) if cfg.exists() else None,
               audit_sha256=digest(audit) if audit.exists() else None,
               recovery_reason=rec.get('reason'), no_guidance_after_rejection=rec.get('no_guidance_after_rejection'),
               vertical=raw.get('vertical',raw.get('vertical_actions')),
               matched_requests=obstacle.get('matched_course_requests'),
               padded_m=obstacle.get('padded_horizontal_m'),
               max_drop_m=response.get('max_drop_m'), minimum_margin_ms=response.get('minimum_margin_ms'))
    if row['outcome']=='PASS' and not ground:
        scenario = read(cfg)
        report = read(audit)
        check(all(scenario.get(k)==v for k,v in expected(c).items())
              and report['scenario']==scenario and report['validation']=='PASS'
              and report['ulog_sha256']==row['ulog_sha256'] and report['recovery']==rec
              and report.get('lateral_avoidance',{})==obstacle, f'Different mission audit {i}')
        if c.get('mode')!='blocked_return':
            row['delays_s'] = report['feedback_metrics']['interruption_to_follow_s']
            check(report['range_report']['follow']['sih_reference']['mae_m']==row['range_mae_m']
                  and len(report['reacquisition'])==row['recovered'], f'Bad observation audit {i}')
        if not regression:
            check(raw['physics']=='complete' and raw['observation']['tolerance_m']==5
                  and response['watchdog_samples']==raw['timing']['active_requests'], f'Missing replay {i}')
    return {k:row.get(k) for k in FIELDS}


def collect(root, partial=False):
    """Incomplete worker output is never a failure substitute or a flight."""
    rows = []
    reg = root/'regression'
    ready = all(p.is_file() and p.stat().st_size for p in (reg/'report.json',root/'speed.json'))
    if not partial or ready:
        report, speeds = read(reg/'report.json'), read(root/'speed.json')
        runs = report['attempt_records']
        check(report['attempts']==len(runs)==len(speeds['cases'])==45
              and sum(r['outcome']=='PASS' for r in runs)==report['mission_passes']
              and speeds['limits_mps']==[9.1,20.]
              and speeds['samples']==sum(v.get('count',0) for v in speeds['cases']),
              'Missing regression or speed cases')
        check({p.name for p in reg.glob('case-*')}=={f'case-{i:02d}' for i in range(1,46)},
              'Unscheduled or missing regression directory')
        for i,(r,s) in enumerate(zip(runs,speeds['cases']),1):
            trials = list((reg/f'case-{i:02d}').glob('trial*'))
            check(len(trials)==1 and r['outcome']!='MISSING', f'Missing regression trial {i}')
            rows.append(extract(CASES[i],r,trials[0],s))
    expanded = root/'expanded'
    scheduled = {f'case-{i:03d}':c for i,c in CASES.items() if i>45}
    check(all(p.name in scheduled for p in expanded.glob('case-*')), 'Unscheduled expansion directory')
    for name,c in scheduled.items():
        path = expanded/name/'record.json'
        if partial and not path.is_file():
            continue
        check(path.is_file(), f'Missing record for {name}')
        rows.append(extract(c,read(path),path.parent/'trial'))
    return rows


def validate(rows, forbidden=(), partial=False):
    """Check compact records without reinterpreting a failed mission as a pass."""
    ids = [r['id'] for r in rows]
    check(ids==sorted(set(ids)) and set(ids)<=set(CASES), 'Duplicate or unknown ID')
    check(partial or ids==list(CASES), 'Incomplete campaign')
    seen = set(forbidden)
    for r in rows:
        i = r['id']
        c = CASES[i]
        check(set(r)==set(FIELDS) and r['group']==c['group'] and r['seed']==c['seed']
              and r['wind']==c.get('wind') and r['wind_kind']==score.wind_kind(c), f'Case mismatch {i}')
        check(r['outcome'] in ('PASS','FAIL') and r['landed']==(r['phase']==review56.LAND),
              f'Invalid outcome or landing {i}')
        sha = r['ulog_sha256']
        if sha is not None:
            check(valid_hash(sha) and sha not in seen, f'Invalid or repeated ULog {i}')
            seen.add(sha)
        for k in ('trace_sha256','scenario_sha256','audit_sha256','views_sha256'):
            check(r[k] is None or valid_hash(r[k]), f'Invalid {k} for {i}')
        if r['outcome']=='FAIL':
            check(r['problem'], f'Failure without reason {i}')
            continue
        check(not r['problem'] and not r['rejected'] and r['original_outcome']=='PASS'
              and sha and r['trace_sha256'], f'Missing pass evidence {i}')
        if r['group'] in GROUND:
            check(r['takeoff'] is False and not r['landed']
                  and r['phase']==('WITHHELD' if r['group']=='sensor' else 'NOT_REQUESTED')
                  and r['planned_fault'] and r['verified_fault']==r['planned_fault'], f'Bad ground veto {i}')
            continue
        check(r['landed'] and r['audit_sha256'] and r['scenario_sha256']
              and r['below_samples']==r['above_samples']==0 and r['speed_samples']>=10
              and 9.1<=r['min_air_mps']<=r['max_air_mps']<=20 and 0<r['max_speed_gap_ms']<=350
              and 0<r['max_command_gap_ms']<250 and 0<=r['contact_m']<=10 and 0<=r['stop_m']<math.inf
              # Historical regression checks contact precision. Expansion also checks stop precision.
              and (r['group']=='regression' or r['stop_m']<=10),
              f'Incomplete flight evidence {i}')
        if c.get('mode')=='blocked_return':
            check(r['scenario']=='blocked_return' and r['no_guidance_after_rejection'] is True
                  and r['recovery_reason']=='No local route during survey' and r['range_mae_m'] is None,
                  f'Blocked return evidence {i}')
            continue
        vertical = c.get('vertical',c.get('mode')=='vertical')
        count = sum(t<c.get('survey_s',120) for t in (2.2,45,86))
        check(r['scenario']==('vertical' if vertical else 'weak_track')
              and (not vertical or {'CLIMB','DESCEND'}<=set(r['vertical']))
              and r['recovery_reason']=='Survey complete' and r['matched_requests']>0
              and r['min_post_m']>r['padded_m']>0 and r['min_separation_m']>12
              and 0<=r['range_mae_m']<math.inf and r['recovered']==len(r['delays_s'])==count
              and all(0<d<=r['survey_s'] for d in r['delays_s']), f'Invalid tracking or avoidance {i}')
        if r['group']!='regression':
            check(0<=r['supported_s']<=r['within_s']<=r['follow_s']<=r['visible_s']<=c['survey_s']+.25
                  and r['follow_s']>0 and r['minimum_margin_ms']>=0
                  and 0<=r['shortfall_s']<=r['follow_s']-r['supported_s']+.00011
                  and (not c['camera'] or r['views_sha256']), f'Bad survey data {i}')


def totals(rows):
    passed = [r for r in rows if r['outcome']=='PASS']
    landed = [r for r in rows if r['landed']]
    ground = sum(r['group'] in GROUND for r in rows)
    checks = sum(r['group'] in GROUND for r in passed)
    return dict(attempts=len(rows), passed=len(passed), ground_attempts=ground, ground_passes=checks,
                flight_attempts=len(rows)-ground, flight_passes=len(passed)-checks, landed=len(landed),
                failed_after_landing=sum(r['outcome']!='PASS' for r in landed),
                logs=sum(bool(r['ulog_sha256']) for r in rows))


def distance(rows):
    if not rows:
        return None
    errors = [r['range_mae_m'] for r in rows]
    # The historical regression summaries carry errors but no time-in-band measurements.
    measured = [r for r in rows if r.get('follow_s') is not None]
    def total(k):
        return round(math.fsum(r[k] for r in measured),5)
    follow, supported = total('follow_s'),total('supported_s')
    return dict(mean_flight_mae_m=round(statistics.mean(errors),4),
                median_flight_mae_m=round(statistics.median(errors),4),
                time_pairs=len(measured), follow_s=follow, supported_s=supported,
                supported_pct=round(100*supported/follow,2) if follow else None,
                speed_shortfall_s=total('shortfall_s'))


def qualifying(a,b):
    return (a['outcome']==b['outcome']=='PASS' and a['range_mae_m'] is not None
            and b['range_mae_m'] is not None)


def paired(old, rows):
    common = [(old[r['id']],r) for r in rows if r['id'] in old]
    pairs = [(a,b) for a,b in common if qualifying(a,b)]
    return dict(attempts=len(common), prior_passed=sum(a['outcome']=='PASS' for a,_ in common),
                passed=sum(b['outcome']=='PASS' for _,b in common),
                gained=[b['id'] for a,b in common if a['outcome']!='PASS' and b['outcome']=='PASS'],
                lost=[b['id'] for a,b in common if a['outcome']=='PASS' and b['outcome']!='PASS'],
                distance_pairs=len(pairs),improved=sum(a['range_mae_m']>b['range_mae_m'] for a,b in pairs),
                unchanged=sum(a['range_mae_m']==b['range_mae_m'] for a,b in pairs),
                before=distance([a for a,_ in pairs]),after=distance([b for _,b in pairs]))


def wind_profile(row):
    """Keep the repeated gust profile distinct from the seeded field gusts."""
    if (row['wind'] or '').startswith('field-'):
        return 'field_'+row['wind_kind']
    return row['wind_kind']


def summarize(rows, partial=False):
    old, last = baseline(), focused()
    validate(rows, {r['ulog_sha256'] for ref in (old,last) for r in ref.values()}, partial)
    failed = [r for r in rows if r['outcome']!='PASS']
    passed = [r for r in rows if r['outcome']=='PASS' and r['landed']]
    trackers = [r for r in passed if r['range_mae_m'] is not None]
    delays = [d for r in trackers for d in r['delays_s']]
    groups = {k:[r for r in rows if r['group']==k] for k in sweep55.GROUPS}
    airborne_winds = {wind_profile(r) for r in rows if r['wind_kind']}
    def compare(data):
        return dict(**totals(data),vs55=paired(old,data))
    return dict(complete=len(rows)==len(CASES),px4_sha256=BUILD,
                **totals(rows), missing_logs=[r['id'] for r in rows if not r['ulog_sha256']],
                failed=[r['id'] for r in failed],
                reasons=dict(Counter(r['problem'] for r in failed)),
                regression_stops_beyond_10m=[r['id'] for r in passed if r['group']=='regression'
                                               and r['stop_m']>10],
                tracking_passes=len(trackers),recoveries=len(delays),
                mean_recovery_s=round(statistics.mean(delays),4) if delays else None,
                longest_recovery_s=max(delays,default=None),
                passed_flight_metrics={k:score.stats(passed,k) for k in
                    ('contact_m','stop_m','slide_m','down_10cm_mps','min_post_m','min_separation_m',
                     'max_command_gap_ms','min_air_mps','max_air_mps','max_drop_m','range_mae_m')},
                vs55=paired(old,rows), vs58_focused=paired(last,rows),
                by_group={k:compare(v) for k,v in groups.items()},
                regression_by_wind={w:compare([r for r in groups['regression'] if r['wind']==w])
                                    for w in sweep55.WINDS},
                by_wind_kind={w:compare([r for r in rows if wind_profile(r)==w])
                              for w in sorted(airborne_winds)})


def table(rows):
    out = io.StringIO()
    writer = csv.DictWriter(out,CSV_FIELDS,extrasaction='ignore',lineterminator='\n')
    writer.writeheader()
    prior = baseline()
    for r in rows:
        a = prior[r['id']]
        delta = round(r['range_mae_m']-a['range_mae_m'],4) if qualifying(a,r) else None
        writer.writerow(dict(r,prior_55=a['outcome'],prior_mae_m=a['range_mae_m'],
                             paired_delta_m=delta,max_delay_s=max(r['delays_s'] or [],default=None)))
    return out.getvalue().encode()


def batches():
    for start in range(1,901,225):
        yield f'cases-{start:03d}-{start+224:03d}.json', start


def assets(rows, sources):
    """Generate compact JSON column headers once per batch. Retain all failed rows."""
    summary = summarize(rows)
    files = {'results59.csv':table(rows)}
    for name,i in batches():
        lines = [json.dumps([r[k] for k in FIELDS], allow_nan=False, separators=(',',':'))
                 for r in rows[i-1:i+224]]
        files[name] = ('{"columns":'+json.dumps(FIELDS)+',"rows":[\n'+',\n'.join(lines)+'\n]}\n').encode()
    for k,paths in [('ground',GROUND_FILES),('flight',AIR_FILES)]:
        check(set(sources[k])==set(paths) and all(map(valid_hash,sources[k].values())), 'Bad source list')
    meta = dict(summary=summary,modules=sources,files={k:hashlib.sha256(v).hexdigest() for k,v in files.items()},
                references={k:digest(HERE/k) for k in ['results55.csv','qualification58.json']})
    files['summary.json'] = (json.dumps(meta,allow_nan=False,sort_keys=True,indent=2)+'\n').encode()
    return summary,files


def load_rows(folder):
    rows = []
    for name,i in batches():
        batch = read(folder/name)
        check(batch['columns']==FIELDS and len(batch['rows'])==225 and batch['rows'][0][0]==i,
              f'Partial or reordered batch {name}')
        rows.extend(dict(zip(FIELDS,v,strict=True)) for v in batch['rows'])
    return rows


def verify(folder, check_source=False):
    sources = read(folder/'summary.json')['modules']
    summary, files = assets(load_rows(folder),sources)
    check(all((folder/name).read_bytes()==v for name,v in files.items()), 'Archive or summary mismatch')
    if check_source:
        check(fingerprint(HERE.parent,HERE.parent)==sources,'Changed flight or ground module')
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,help='Campaign directory containing regression, speed.json, expanded')
    parser.add_argument('--source',type=Path,help='Frozen flight source used by the campaign')
    parser.add_argument('--ground-source',type=Path,help='Separate ground snapshot, if used')
    parser.add_argument('--partial',action='store_true',help='Only finalized records. Cannot be exported')
    parser.add_argument('--export',type=Path,help='Write the completed run to a new directory')
    parser.add_argument('--archive',type=Path,default=DEFAULT,help='Read a published archive')
    parser.add_argument('--check-source',action='store_true',help='Compare source snapshots to this checkout')
    args = parser.parse_args()
    if args.root:
        if not args.export and (args.source or args.ground_source or args.check_source):
            parser.error('Use --export to collect source hashes with a new run')
        if args.partial and args.export:
            parser.error('Partial checks cannot publish')
        rows = collect(args.root,args.partial)
        if args.export:
            if not args.source:
                parser.error('Specify --source for the controller used to run the trials')
            hashes = fingerprint(args.source,args.ground_source or args.source)
            if args.check_source:
                check(hashes==fingerprint(HERE.parent,HERE.parent),'Source mismatch')
            summary,files = assets(rows,hashes)
            args.export.mkdir()
            for name,data in files.items():
                (args.export/name).write_bytes(data)
            check(summary==verify(args.export,args.check_source),'Archive failed verification')
        else:
            summary = summarize(rows,args.partial)
    else:
        if args.partial or args.export or args.source or args.ground_source:
            parser.error('Use --root to collect new records')
        summary = verify(args.archive,args.check_source)
    print(json.dumps(summary,allow_nan=False,indent=2,sort_keys=True))


if __name__=='__main__':
    main()
