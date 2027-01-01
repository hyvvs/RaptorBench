"""Reconcile 45 regression records and 855 expanded SIH attempts.

No reruns, image frames or extra point clouds can replace missing flight IDs.
"""
import argparse
from collections import Counter
import csv
import hashlib
import json
import math
from pathlib import Path
import re
from statistics import mean

from sweep55 import manifest, GROUPS, GROUND, write
from replay55 import combine


def check(ok, message):
    if not ok:
        raise ValueError(message)


def load(path):
    def invalid(value):
        raise ValueError('Non-finite value '+value)
    return json.loads(path.read_text(),parse_constant=invalid)


def wind_kind(c):
    name = c.get('wind', '')
    if name.startswith('field-'):
        return ('steady', 'gust', 'turbulence', 'updraft', 'downdraft',
                'shear', 'combined')[c['seed'] % 7]
    return name or None


def flat(c, r, speed=None, physics=None):
    f = r.get('landing') or r.get('landing_only') or {}
    tracking = r.get('range') or r.get('tracking') or {}
    timing = r.get('timing',{})
    fault = r.get('response',{})
    planned=None
    if c['group'] in GROUND:
        from faults55 import plan
        planned=plan(c)['fault']
    speed = r.get('airspeed',{}) if speed is None else speed
    observations = r.get('observation',{})
    physics = physics or {}
    model = (physics.get('landing') or {}).get('model') or {}
    power = physics.get('energy') or {}
    battery = power.get('battery') or {}
    contact = (physics.get('landing') or {}).get('contact_clearance') or {}
    allowance = power.get('observation_budget_at_survey_end') or {}
    obs = r.get('obstacle') or r.get('lateral_avoidance') or {}
    def error(kind):
        return round(math.hypot(*f[kind]),3) if kind in f else f.get(kind+'_error_m')
    def rnd(value):
        return round(value,4) if value is not None else None
    status='PASS' if r['outcome']=='PASS' else 'FAIL'
    problem=r.get('problem') or r.get('error') or ('' if status=='PASS' else r['outcome'])
    if c['group']=='regression' and status=='PASS':
        if not f.get('within_precision') or speed.get('above')!=0 or speed.get('below')!=0:
            status,problem='FAIL','Additional speed or first-contact precision check'
    # Never infer a verified landing or safe rejection merely from a log.
    landed=r.get('last_phase')=='LANDED AND DISARMED'
    if status=='PASS':
        if c['group'] in GROUND:
            check(not landed and fault.get('fault')==planned and fault.get('takeoff') is False and fault.get('validation')=='PASS'
                  and fault.get('ulog_sha256')==r.get('ulog_sha256'),'Missing ground response')
        else:
            check(landed and f.get('ulog_sha256')==r.get('ulog_sha256') and
                  f.get('mission_validation')=='PASS' and speed.get('count',0)>0 and
                  speed['below']==speed['above']==0,'Missing flight evidence')
            if c['group']!='regression':
                check(physics.get('evidence')=='complete' and r.get('physics')=='complete'
                      and physics['inputs']['seed']==c['seed'],'Missing flight replay')
    if f.get('ulog_sha256'):
        check(f['ulog_sha256']==r['ulog_sha256'],'Landing ID mismatch')
    return dict(id=c['id'],group=c['group'],seed=c['seed'],outcome=status,
                phase=r.get('last_phase') or fault.get('release'),landed=landed,
                wind=c.get('wind'),wind_kind=wind_kind(c),surface=c.get('surface'),
                scenario=c.get('mode', f.get('scenario')),planned_fault=planned,
                verified_fault=fault.get('fault') if status=='PASS' else None,
                survey_s=f.get('survey_s'),to_disarm_s=f.get('start_to_disarm_s'),
                min_air_mps=speed.get('min_mps'),max_air_mps=speed.get('max_mps'),
                speed_samples=speed.get('count'),max_speed_gap_ms=speed.get('max_gap_ms'),
                below_samples=speed.get('below'),above_samples=speed.get('above'),
                max_command_gap_ms=timing.get('max_request_interval_ms'),
                range_mae_m=tracking.get('mae_m'),p95_abs_error_m=tracking.get('p95_abs_error_m'),
                min_separation_m=r.get('minimum_m',r.get('minimum_at_capture_m')),
                measurement_mae_m=r.get('measurement',{}).get('mae_m'),
                recovered=r.get('interruptions',r.get('interrupted_tracks_reacquired')),
                min_post_m=obs.get('minimum_horizontal_m'),
                visible_s=observations.get('visible_s'),follow_s=observations.get('follow_s'),
                within_s=observations.get('within_s'),supported_s=observations.get('supported_s'),
                longest_supported_s=observations.get('longest_s'),
                shortfall_s=observations.get('speed_shortfall_s'),
                contact_m=error('contact'),stop_m=error('stop'),slide_m=f.get('slide_m'),
                down_10cm_mps=f.get('speed_before_contact',{}).get('down_mps'),
                model_stop_m=rnd(model.get('stop_distance_m')),model_bounce_m=rnd(model.get('first_rebound_m')),
                model_compression_n=rnd(model.get('mean_compression_force_n')),
                below_plane_m=f.get('sih_plane',{}).get('deepest_below_plane_m'),
                model_wing_clearance_m=rnd(contact.get('wing_m')),
                model_prop_clearance_m=rnd(contact.get('prop_disk_m')),
                model_tail_clearance_m=rnd(contact.get('tail_m')),
                model_wh=rnd(power.get('total_wh')),
                model_peak_c=rnd(battery.get('peak_temperature_c')),
                model_return_shortfall=allowance.get('below_return_allowance'),
                model_observation_left_s=rnd(allowance.get('survey_time_after_return_allowance_s')),
                ulog_sha256=r.get('ulog_sha256'),trace_sha256=r.get('sortie.jsonl_sha256'),
                views_sha256=r.get('views.json_sha256'),rejected=r.get('rejected'),problem=problem)


def reconcile(regression, speed, expanded):
    baseline=regression['attempt_records']
    check(len(baseline)==regression['attempts']==len(speed['cases'])==45 and
          sum(r['outcome']=='PASS' for r in baseline)==regression['mission_passes'],'Regression coverage')
    rows=[]
    hashes=set()
    builds=set()
    for c in manifest():
        i=c['id']
        if i<=45:
            r=baseline[i-1]
            v=speed['cases'][i-1]
            check(r['version']=='5.5' and all(r[k]==c[k] for k in ('wind','mode','repetition','sim_speed'))
                  and v['case']==i and v['ulog_sha256']==r.get('ulog_sha256') and
                  v['outcome']==r['outcome'],'Regression case mismatch')
            row=flat(c,r,v)
        else:
            folder=expanded/f'case-{i:03d}'
            r=load(folder/'record.json')
            check(c==r['case'] and r['outcome'] in ('PASS','FAIL'),f'Case {i} mismatch')
            trial=folder/'trial'
            if ('observation' in r and 'speed_shortfall_s' not in r['observation']
                    and (trial/'sortie.jsonl').is_file()):
                import sys
                sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'app'))
                import guidance_review, observation_time
                log=trial/'sortie.jsonl'
                check(hashlib.sha256(log.read_bytes()).hexdigest()==r['sortie.jsonl_sha256'],'Trace mismatch')
                extra=observation_time.measure(*guidance_review.read(log))
                r['observation']['speed_shortfall_s']=extra['speed_shortfall_s']
            path=trial/'physics.json'
            row=flat(c,r,physics=load(path) if path.exists() else None)
        builds.add(r['px4_sha256'])
        sha=r.get('ulog_sha256')
        if sha:
            check(re.fullmatch('[a-f0-9]{64}',sha) and sha not in hashes,f'Invalid or repeated ULog {i}')
            hashes.add(sha)
        else:
            check(row['outcome']=='FAIL',f'Passed without ULog {i}')
        rows.append(row)
    check(len(builds)==1 and re.fullmatch('[a-f0-9]{64}',next(iter(builds))),'PX4 executable mismatch')
    return rows,next(iter(builds))


def stats(rows,k):
    values=[r[k] for r in rows if r.get(k) is not None]
    if not values:
        return {'n':0}
    check(all(math.isfinite(x) for x in values),'Non-finite metric '+k)
    return dict(n=len(values),mean=round(mean(values),4),min=min(values),max=max(values),
                p95=sorted(values)[math.ceil(.95*len(values))-1])


def summarize(rows,build):
    result=dict(px4_sha256=build,attempts=len(rows),logs=sum(bool(r['ulog_sha256']) for r in rows),
                passed=sum(r['outcome']=='PASS' for r in rows),landed=sum(r['landed'] for r in rows),
                groups={},failures={},regression={},surfaces={})
    for group,n in GROUPS.items():
        subset=[r for r in rows if r['group']==group]
        check(len(subset)==n,'Missing group '+group)
        result['groups'][group]=dict(scheduled=n,passed=sum(r['outcome']=='PASS' for r in subset),
                                     landed=sum(r['landed'] for r in subset),
                                     logs=sum(bool(r['ulog_sha256']) for r in subset))
    result['ground_passes']=sum(r['outcome']=='PASS' and r['group'] in GROUND for r in rows)
    result['flight_passes']=result['passed']-result['ground_passes']
    for r in rows:
        if r['outcome']!='PASS':
            problem=re.sub(r'^(ValueError|TimeoutError|RuntimeError|OSError): ', '', r['problem'])
            result['failures'].setdefault(problem,[]).append(r['id'])
    keys=('survey_s','to_disarm_s','min_air_mps','max_air_mps','max_command_gap_ms',
          'range_mae_m','min_separation_m','measurement_mae_m','min_post_m','contact_m',
          'stop_m','slide_m','down_10cm_mps','supported_s','shortfall_s','model_wh','model_observation_left_s',
          'max_speed_gap_ms','below_plane_m','model_peak_c','model_wing_clearance_m',
          'model_prop_clearance_m','model_tail_clearance_m','model_compression_n','model_bounce_m')
    result['available_measurements']={k:stats(rows,k) for k in keys}
    for wind in ('calm','head','cross','tail','gust'):
        group=[r for r in rows if r['group']=='regression' and r['wind']==wind and r['outcome']=='PASS']
        result['regression'][wind]=dict(passed=len(group),recovered=sum(r['recovered'] or 0 for r in group),
            **{k:stats(group,k) for k in ('range_mae_m','min_air_mps','contact_m','stop_m','slide_m')})
    for name in sorted({r['surface'] for r in rows if r['group']=='surface'}):
        group=[r for r in rows if r['group']=='surface' and r['surface']==name]
        result['surfaces'][name]={k:stats(group,k) for k in ('contact_m','slide_m','stop_m','model_stop_m')}
    return result


def sensors(rows,scenes,views,lidar):
    compact=[]
    summary={}
    for path,kind in ((scenes,'synthetic path'),(views,'PX4 samples')):
        audit=[]
        missing=[]
        for r in rows:
            if r['group']!='camera' and not (path==views and r['group']=='mixed'):
                continue
            if path==views and not r['views_sha256']:
                missing.append(r['id'])
                continue
            x=load(path/f"case-{r['id']:03d}.json")
            check(x['case_id']==r['id'] and x['profile']['seed']==r['seed'] and
                  x['geometry']==kind and x['views_sha256']==(r['views_sha256'] if path==views else None),
                  'Replayed a different scene')
            audit.append(x)
            compact.append(dict(id=r['id'],source=kind,**x['profile'],requested=x['requested'],
                            rendered=x['rendered'],dropped=x['dropped'],delayed=x['delayed'],
                            objects=x['yolo']['objects'],matches=x['yolo']['matched'],
                            false_detections=x['yolo']['false_detections'],
                            reference_crop_estimates=x['reference_crop_stereo']['estimates'],
                            reference_crop_mae_m=x['reference_crop_stereo']['mae_m'],
                            stereo_sha256=x['stereo_sha256']))
        summary[kind]=dict(combine(audit), missing_views=missing)
        if path==views:
            check(len(audit)+len(missing)==350,'Incomplete PX4 view index')
        check(all(x.get('detector_passes_per_frame',1)==1 for x in audit),
              'Only single-pass audits belong in this comparison')
    check(len({(v['model_sha256'],v['label']) for v in summary.values()})==1,
          'Different detectors across generated and flight-derived scenes')
    checks=[json.loads(line) for line in lidar.read_text().splitlines()]
    check([r['seed'] for r in checks]==list(range(240)),'Missing Livox seed')
    check(all(r['hazard'] in ('seen','missed',None) for r in checks),'Unexpected hazard record')
    summary['lidar']=dict(attempts=len(checks),passed=sum(r['outcome']=='PASS' for r in checks),
                          hazard_cases=sum(r['hazard'] is not None for r in checks),
                          controls=sum(r['hazard'] is None for r in checks),
                          seen=sum(r['hazard']=='seen' for r in checks),
                          missed=sum(r['hazard']=='missed' for r in checks),
                          missed_with_forward_support=sum(r['hazard']=='missed' and
                              (r['evidence'].get('forward_m') or 0)>0 for r in checks))
    return summary, compact


def save_csv(rows,path):
    with path.open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0]),lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def export(regression, speed, expanded, scenes, views, lidar, output):
    """Build the reviewed tables and charts from immutable audit inputs."""
    rows,build=reconcile(load(regression),load(speed),expanded)
    summary=summarize(rows,build)
    summary['replay'],clips=sensors(rows,scenes,views,lidar)
    out=output
    out.mkdir(exist_ok=True)
    save_csv(rows,out/'results55.csv')
    save_csv(clips,out/'images55.csv')
    for f in ('results55.csv','images55.csv'):
        summary[f+'_sha256']=hashlib.sha256((out/f).read_bytes()).hexdigest()
    from coverage55 import summarize as coverage, render as draw_coverage
    summary['survey_coverage']=coverage(rows)
    (out/'coverage55.svg').write_text(draw_coverage(rows),encoding='utf-8')
    from vision_breakdown55 import read_clips, render as describe_vision
    with (out/'images55.csv').open(encoding='utf-8',newline='') as stream:
        (out/'Camera55.md').write_text(describe_vision(read_clips(stream)),encoding='utf-8')
    write(out/'evidence55.json',summary)
    from overview55 import render
    (out/'overview55.svg').write_text(render(summary,rows))
    from explorer55 import render as explorer
    (out/'Flight_study55.html').write_text(explorer(rows,clips),encoding='utf-8')
    return summary


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('regression','speed','expanded','scenes','views','lidar','output'):
        parser.add_argument(name,type=Path)
    args=parser.parse_args()
    summary=export(**vars(args))
    print({k:v for k,v in summary.items() if not isinstance(v,dict)})


if __name__=='__main__':
    main()
