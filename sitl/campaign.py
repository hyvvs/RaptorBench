"""Reproducible, sequential SIH wind campaign. Use a new directory per run.

Run every scheduled case exactly once. Preserve all trials, including launch
failures. Results can be rebuilt from the local raw logs via --recheck.
"""
import argparse
from collections import Counter
import hashlib
import itertools
import json
import math
from pathlib import Path
from statistics import mean,median
import subprocess
import sys

from landing_series import read, summarize, positions, approach_speed
from validate import inspect,require,contact

HERE=Path(__file__).resolve().parent
PROFILES=('calm','head','cross','tail','gust')
MODES={'weak_track':['--weak-track','--survey-seconds','120'],
       'vertical':['--vertical-test'],'blocked_return':['--blocked-return']}


def reacquisition(rows):
    """Check each gap separately, including those where AVOID masks ACQUIRE."""
    gaps=[]
    for i,r in enumerate(rows):
        if r['vision']!='ambiguous' or not i or rows[i-1]['vision']=='ambiguous':
            continue
        old=rows[i-1]
        j=i
        while j<len(rows) and rows[j]['vision']=='ambiguous':
            require(rows[j]['generation']>old['generation'] and rows[j]['encounter'] is None,
                    'Old identity carried through an interruption')
            j+=1
        k=next((k for k in range(j,len(rows)) if rows[k]['command']['state']=='FOLLOW'),None)
        require(k is not None,'Missing return to FOLLOW')
        new=rows[j:k+1]
        span=new[-1]['capture_s']-new[0]['capture_s']
        require(len(new)>=4 and span>=.35 and old['encounter'] is not None and
                all(x['vision']=='tracking' and x['encounter']==old['encounter'] and
                    x['generation']==new[0]['generation']>old['generation'] and
                    x['command']['track']==new[0]['command']['track'] is not None for x in new)
                and all(0<b['capture_s']-a['capture_s']<=.35 for a,b in zip(new,new[1:])),
                'Missing fresh continuous tracking evidence')
        gaps.append(dict(fresh_samples=len(new),span_s=round(span,3),
                         acquire_requests=sum(x['command']['state']=='ACQUIRE' for x in new),
                         avoid_requests=sum(x['command']['state']=='AVOID' for x in new)))
    return gaps


def ending_speeds(log,sent_s):
    """Report nearby PX4 samples independently of the companion's last input.

    Ending a test can truncate the ULog. Never infer a precise offending
    packet from these two streams, which have different sample rates.
    """
    import numpy as np
    def samples(topic,fields):
        data=log.get_dataset(topic).data
        t=np.asarray(data['timestamp'],dtype=float)*1.e-6-sent_s
        use=(t>=-.6)&(t<=.4)
        values=[np.asarray(data[f])[use] for f in fields]
        require(np.any(use) and np.all(np.diff(t[use])>0) and
                all(np.isfinite(v).all() for v in values),'Incomplete end-of-survey speed data')
        return t[use],values
    t,(air,)=samples('airspeed_validated',['calibrated_airspeed_m_s'])
    _,(vx,vy,vz)=samples('vehicle_local_position',['vx','vy','vz'])
    ground=np.hypot(vx,vy)
    return dict(last_request_s=sent_s,minimum_calibrated_mps=round(float(air.min()),3),
                minimum_time_from_request_s=round(float(t[air.argmin()]),4),
                ground_range_mps=[round(float(v),3) for v in (ground.min(),ground.max())],
                peak_abs_vertical_mps=round(float(np.max(abs(vz))),3))


def _read_case(folder,result,*,recheck=False):
    """Keep partial evidence even when a later validation raises."""
    logs=list(folder.glob('log/*/*.ulg'))
    if len(logs)==1:
        result.update(ulog_sha256=hashlib.sha256(logs[0].read_bytes()).hexdigest())
    if not (folder/'scenario.json').is_file():
        return dict(result,outcome='INCOMPLETE')
    cfg=json.loads((folder/'scenario.json').read_text())
    mode='vertical' if cfg['vertical_test'] else 'blocked_return' if cfg['blocked_return'] else 'weak_track'
    result['slowdown_reserve']=cfg.get('slowdown_reserve') is True
    # The first reserve experiments predated explicit interval recording.
    intervals=cfg.get('slowdown_intervals',2 if result['slowdown_reserve'] else 0)
    require(intervals in (0,2,4) and bool(intervals)==result['slowdown_reserve'] and
            intervals==result.get('slowdown_intervals',intervals),'Invalid slowdown experiment')
    result['slowdown_intervals']=intervals
    require(result['mode']==mode and result['wind']==cfg['wind'] and cfg['version']=='5.3'
            and cfg['weak_track']==(mode!='blocked_return') and not (cfg['blocked_return'] and cfg['vertical_test'])
            and cfg['flare_time']==result['flare_time'] and cfg.get('speed_weight',1.)==result['speed_weight'],
            'Flight does not match requested scenario')
    if 'startup' in cfg:
        result['preflight_health_samples']=cfg['startup']['health_samples']
    if (folder/'trace.json').is_file():
        trace=json.loads((folder/'trace.json').read_text())
        result.update(armed=any(r['armed'] for r in trace),max_height_m=max((r['height'] for r in trace),default=None))
    if (folder/'sortie.jsonl').is_file():
        rows=list(map(json.loads,(folder/'sortie.jsonl').read_text().splitlines()))
        phases=[r['phase'] for r in rows if 'phase' in r]
        result['last_phase']=phases[-1] if phases else None
        active=[r for r in rows if r.get('bridge')=='ACTIVE' and r.get('sent_s') is not None]
        if active:
            result['minimum_survey_eas_mps']=round(min(r['pose']['eas'] for r in active),3)
            if result['slowdown_reserve']:
                flags=[r['feedback']['slowdown_limited'] for r in active]
                require(all(type(v) is bool for v in flags),'Invalid slowdown flag')
                result['slowdown_limited_requests']=sum(flags)
    if result.get('last_phase')!='LANDED AND DISARMED':
        if len(logs)==1 and result.get('minimum_survey_eas_mps') is not None:
            from pyulog import ULog
            try:
                log=ULog(str(logs[0]),message_name_filter_list=['airspeed_validated','vehicle_local_position'])
                result['end_of_survey']=ending_speeds(log,active[-1]['sent_s'])
            except (OSError,ValueError,KeyError,IndexError,TypeError):
                result['end_of_survey']=None
        return dict(result,outcome='INCOMPLETE')
    if mode!='blocked_return':
        result['fresh_tracks']=reacquisition(active)
        require(len(result['fresh_tracks'])==3,'Expected three distinct interruptions')
    if recheck:
        inspect(folder)
    row=read(folder,require_precision=True)
    data=json.loads((folder/'result.json').read_text())
    require(data['scenario']==cfg and row['scenario']==mode
            and row['ulog_sha256']==result['ulog_sha256'] and row['mission_validation']=='PASS'
            and data['wind_test']['profile']==cfg['wind'],'Incomplete mission verification')
    if result.get('release_check_required',True):
        require(cfg.get('release_check') is True,'Missing sensor release interlock')
    lateral=data.get('lateral_avoidance')
    require(mode=='blocked_return' or (lateral and lateral['matched_course_requests']>0 and
            lateral['minimum_horizontal_m']>lateral['padded_horizontal_m']),'Missing lateral evidence')
    health=data['startup_health']['streams']
    return dict(result,outcome='PASS',flight=row,wind_test=data['wind_test'],
                tracking=data.get('range_report',{}).get('follow',{}).get('sih_reference'),
                minimum_at_capture_m=data.get('minimum_at_capture_m'),
                launch_checks=data['startup_health'],
                worst_startup_gap_ms=max(v['max_gap_ms'] for v in health.values()),
                lateral_avoidance=lateral,
                vertical_actions=[p['action'] for p in data.get('vertical_avoidance',{}).get('encounters',[])],
                interrupted_tracks_reacquired=len(data.get('feedback_metrics',{}).get('interruption_to_follow_s',[])),
                recovery=data['recovery'],flare_height_m=data['terrain']['flare_truth_height_m'],
                flare_before_contact_s=data['terrain']['seconds_from_flare_to_contact'])


def _landing_only(folder):
    """Preserve contact evidence when an unrelated mission check fails."""
    from pyulog import ULog
    log_path,=folder.glob('log/*/*.ulg')
    log=ULog(str(log_path),message_name_filter_list=[
        'vehicle_status','vehicle_land_detected','position_setpoint_triplet',
        'vehicle_global_position_groundtruth','vehicle_local_position_groundtruth'])
    with (folder/'sortie.jsonl').open() as stream:
        review=json.loads(next(stream))
        mode=next(r['mode'] for r in map(json.loads,stream) if r.get('bridge')=='ACTIVE')
    td=contact(log,review)
    plane={}
    first,stop=positions(log,td,mode,diagnostics=plane)
    return dict(contact_error_m=round(math.hypot(*first),3),stop_error_m=round(math.hypot(*stop),3),
                sih_plane=plane,speed_before_contact=approach_speed(log,td['first_ground_sample_us']))


ERRORS=(OSError,ValueError,KeyError,IndexError,StopIteration,TypeError,AttributeError)


def evaluate(folder,case,*,recheck=False):
    partial=dict(case)
    try:
        result=_read_case(folder,partial,recheck=recheck)
    except ERRORS as exc:
        result=dict(partial,outcome='AUDIT_FAILED',problem=str(exc).replace(str(folder),'trial'))
        if result.get('last_phase')=='LANDED AND DISARMED':
            try:
                result['landing_only']=_landing_only(folder)
            except ERRORS as failure:
                result['landing_problem']=str(failure).replace(str(folder),'trial')
    if result.get('exit_code',0)!=0 and result['outcome']=='PASS':
        result['outcome']='PROCESS_FAILED'
    return result


def aggregate(records):
    hashes=[r['ulog_sha256'] for r in records if r.get('ulog_sha256')]
    require(len(hashes)==len(set(hashes)),'Duplicate PX4 log')
    require(records,'Empty campaign')
    key=lambda r:r['mode']+' / '+r['wind']
    completed=[r for r in records if r['outcome']=='PASS']
    result=dict(attempts=len(records),mission_passes=len(completed),
                armed_observed=sum(r.get('armed') is True for r in records),
                reported_landed_and_disarmed=sum(r.get('last_phase')=='LANDED AND DISARMED' for r in records),
                attempted=dict(Counter(map(key,records))),passed=dict(Counter(map(key,completed))),
                all_passed=False)
    if completed:
        flights=[c['flight'] for c in completed]
        summary=summarize(flights,allow_single=True)
        result['landing_summary']=summary
        down=[f['speed_before_contact']['down_mps'] for f in flights]
        result['down_at_10cm_mps']=dict(mean=round(mean(down),3),median=round(median(down),3),worst=max(down))
        result['total_simulated_s']=round(sum(f['start_to_disarm_s'] for f in flights),3)
        result['all_passed']=len(records)==len(completed) and summary['series_passed']
    result['attempt_records']=[{k:v for k,v in c.items() if k!='flight'} for c in records]
    if completed:
        landing=iter(summary.pop('runs'))
        for case in result['attempt_records']:
            if case['outcome']=='PASS':
                case['landing']=next(landing)
    # Include independently checked landings even when survey evidence is
    # inadequate. This cannot turn a failed mission into a campaign pass.
    landed=[c.get('landing') or c.get('landing_only') for c in result['attempt_records']]
    landed=[r for r in landed if r]
    if landed:
        def distribution(seq):
            return dict(mean=round(mean(seq),3),median=round(median(seq),3),worst=max(seq))
        result['measured_landings']=dict(count=len(landed),
            contact_m=distribution([r['contact_error_m'] for r in landed]),
            stop_m=distribution([r['stop_error_m'] for r in landed]),
            down_at_10cm_mps=distribution([r['speed_before_contact']['down_mps'] for r in landed]))
    return result


def launch(build,base,cases,instance):
    for i,case in enumerate(cases,1):
        output=base/f'case-{i:02d}'
        output.mkdir()
        args=[sys.executable,'-u',str(HERE/'mission.py'),str(build),'--instance',str(instance),
              '--tight-descent-test','--higher-approach','--precision','--wind',case['wind'],
              '--flare-time',str(case['flare_time']),'--speed-weight',str(case['speed_weight']),
              '--slowdown-intervals',str(case.get('slowdown_intervals',0)),*MODES[case['mode']]]
        print(output.name,case,flush=True)
        with (output/'console.log').open('w') as stream:
            status=subprocess.run(args,cwd=output,stdout=stream,stderr=subprocess.STDOUT).returncode
        (output/'run.json').write_text(json.dumps(dict(case,exit_code=status),indent=2)+'\n')


def collect(base,cases):
    records=[]
    for i,case in enumerate(cases,1):
        folder=base/f'case-{i:02d}'
        trials=list(folder.glob('trial*'))
        if len(trials)!=1 or not (folder/'run.json').is_file():
            records.append(dict(case,outcome='MISSING'))
            continue
        run=json.loads((folder/'run.json').read_text())
        require(all(run[k]==v for k,v in case.items()),'Invalid trial manifest')
        if run['exit_code']:
            lines=(folder/'console.log').read_text().strip().splitlines()
            run['error']=lines[-1].replace(str(trials[0]),'trial') if lines else 'No console output'
        records.append(evaluate(trials[0],run,recheck=True))
    return aggregate(records)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    op=parser.add_mutually_exclusive_group(required=True)
    op.add_argument('--build',type=Path)
    op.add_argument('--recheck',action='store_true')
    parser.add_argument('--winds',nargs='+',choices=PROFILES,default=PROFILES)
    parser.add_argument('--modes',nargs='+',choices=MODES,default=list(MODES))
    parser.add_argument('--repeat',type=int,default=1)
    parser.add_argument('--instance',type=int,default=0)
    parser.add_argument('--flare-time',type=float,choices=(.3,.5,1.),default=.3)
    parser.add_argument('--speed-weight',type=float,choices=(.4,1.),default=.4)
    parser.add_argument('--slowdown-intervals',type=int,choices=(0,2,4),default=0)
    args=parser.parse_args()
    base=args.directory.resolve()
    manifest=base/'campaign.json'
    if args.build:
        if not 0<=args.instance<=99 or args.repeat<1:
            parser.error('Invalid instance or repetition count')
        cases=[dict(repetition=i,mode=mode,wind=wind,flare_time=args.flare_time,
                    speed_weight=args.speed_weight,slowdown_intervals=args.slowdown_intervals)
               for i,wind,mode in itertools.product(range(1,args.repeat+1),args.winds,args.modes)]
        base.mkdir()
        manifest.write_text(json.dumps(cases,indent=2)+'\n')
        launch(args.build.resolve(),base,cases,args.instance)
    results=collect(base,json.loads(manifest.read_text()))
    path=base/'report.json'
    path.write_text(json.dumps(results,indent=2,allow_nan=False)+'\n')
    print(path)
    return 0 if results['all_passed'] else 1


if __name__=='__main__':
    sys.exit(main())
