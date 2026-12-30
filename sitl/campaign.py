"""Reproducible SIH wind campaign with isolated local instances. Use a new directory per run.

Run every scheduled case exactly once. Preserve all trials, including launch
failures. Results can be rebuilt from the local raw logs via --recheck.
"""
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
import hashlib
import itertools
import json
import math
from pathlib import Path
from statistics import mean,median
import subprocess
import sys

from landing_series import read, summarize, positions, approach_speed
from validate import inspect,require,contact,reacquisition as check_tracks

HERE=Path(__file__).resolve().parent
PROFILES=('calm','head','cross','tail','gust')
MODES={'weak_track':['--weak-track','--survey-seconds','120'],
       'vertical':['--vertical-test'],'blocked_return':['--blocked-return']}


def reacquisition(rows):
    """Retain the compact observation summary for historical comparisons."""
    return check_tracks(rows,strict=False)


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


def check_refinement(active):
    refined=0
    for i,r in enumerate(active):
        n=r['feedback']['refined_columns']
        require(type(n) is int and n>=0,'Invalid column count')
        if n:
            previous=active[i-1]['command']['eas'] if i else r['pose']['eas']
            require(r['command']['state']=='AVOID' and r['command']['eas']<=previous+1e-6,
                    'Acceleration or missing diversion during close clearance check')
            refined+=1
    return refined


def guidance_timing(active):
    """Check original evidence ages, even when waiting for a later pose."""
    waits=[r['alignment_wait_s'] for r in active]
    ages=[r['sent_s']-r['pose']['stamp'] for r in active]
    camera_age=[r['sent_s']-r['capture_s'] for r in active]
    scan_age=[r['sent_s']-r['scan_mid_s'] for r in active]
    scan=[abs(r['pose']['stamp']-r['scan_mid_s']) for r in active]
    frame=[r['capture_s']-r['pose']['stamp'] for r in active if r['vision']=='tracking']
    intervals=[b['sent_s']-a['sent_s'] for a,b in zip(active,active[1:])]
    require(all(0<=d<=.05 for d in waits) and all(0<=d<=.35 for d in ages+camera_age+scan_age)
            and all(d<=.15 for d in scan) and all(math.isfinite(d) and d<=.16 for d in frame)
            and all(0<d<.25 for d in intervals),'Sensor alignment or guidance deadline missed')
    def peak(values):
        return round(max(values,default=0.)*1000,3)
    return dict(active_requests=len(active),waited=sum(t>0 for t in waits),
                max_wait_ms=peak(waits),max_pose_age_ms=peak(ages),max_scan_skew_ms=peak(scan),
                max_frame_age_ms=peak(camera_age),max_scan_mid_age_ms=peak(scan_age),
                max_tracking_frame_lead_ms=peak([0.,*frame]) if frame else None,
                max_request_interval_ms=peak(intervals))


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
    require(result['mode']==mode and result['wind']==cfg['wind'] and cfg['version']==result.get('version','5.3')
            and cfg['weak_track']==(mode!='blocked_return') and not (cfg['blocked_return'] and cfg['vertical_test'])
            and cfg['flare_time']==result['flare_time'] and cfg.get('speed_weight',1.)==result['speed_weight'],
            'Flight does not match requested scenario')
    current=cfg['version'] in ('5.4','5.5')
    if current:
        require(all(cfg[key]==result[key] for key in ('flare_height','flare_pitch','sim_speed')),
                'Landing settings or simulator pacing differ from the campaign manifest')
        result['reference_floor_mps']=cfg['reference_floor_mps']
        if 'px4_sha256' in result:
            require(cfg['px4_sha256']==result['px4_sha256'],'Different PX4 build during campaign')
        if 'pose_wait_s' in result:
            require(result['pose_wait_s']==cfg['pose_wait_s']==.05,'Pose timing configuration mismatch')
    if 'startup' in cfg:
        result['preflight_health_samples']=cfg['startup']['health_samples']
        if 'standby_wait_s' in cfg:
            require(0<=cfg['standby_wait_s']<=5.,'Unbounded PX4 startup wait')
            result['standby_wait_s']=cfg['standby_wait_s']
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
            if current:
                result['minimum_requested_eas_mps']=round(min(r['command']['eas'] for r in active),3)
                if 'pose_wait_s' in cfg:
                    result['timing']=guidance_timing(active)
                if result.get('retain_point_extents'):
                    require(cfg.get('retain_point_extents') is True,'Missing column extent evidence')
                    result['refined_requests']=check_refinement(active)
                if result.get('view_compensation'):
                    require(cfg.get('view_compensation') is True,'Missing view adjustment fixture')
                    corrections=[abs(r['feedback']['view_adjustment_rad']) for r in active]
                    require(all(v<=math.radians(8)+1e-8 and
                                (v==0 or (r['vision']=='tracking' and
                                          r['feedback']['range_rate_mps'] is not None and
                                          r['feedback']['last_positions_held']==0))
                                for v,r in zip(corrections,active)),'Invalid view adjustment')
                    result['view_preferences_adjusted']=sum(v>1.e-8 for v in corrections)
                    result['max_view_adjustment_deg']=round(math.degrees(max(corrections)),3)
            if result['slowdown_reserve'] or current:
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
    if current:
        if result.get('home_filter'):
            require(cfg.get('home_filter') is True,'Missing synchronized altitude fixture')
            result['home_height']=data['home_height']
        gain=data['glide_feedback']
        result['gain_evidence']=gain
        if mode!='blocked_return':
            result['verified_reacquisitions']=data['reacquisition']
            require(len(result['verified_reacquisitions'])==3,'Missing fit evidence')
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
                slide_m=td['post_contact_path_m'],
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
        if all('slide_m' in r for r in landed):
            result['measured_landings']['slide_m']=distribution([r['slide_m'] for r in landed])
    return result


def launch(build,base,cases,instance,jobs=1):
    if type(jobs) is not int or not 1<=jobs<=12 or instance<0 or instance+jobs>100:
        raise ValueError('Choose 1 to 12 isolated SIH instances in the range 0 to 99')
    def single(i,case,slot):
        output=base/f'case-{i:02d}'
        output.mkdir()
        args=[sys.executable,'-u',str(HERE/'mission.py'),str(build),'--instance',str(instance+slot),
              '--tight-descent-test','--higher-approach','--precision','--wind',case['wind'],
              '--flare-time',str(case['flare_time']),'--speed-weight',str(case['speed_weight']),
              '--slowdown-intervals',str(case.get('slowdown_intervals',0)),*MODES[case['mode']]]
        if case.get('version') in ('5.4','5.5'):
            args.extend(['--flare-height',str(case['flare_height']),'--flare-pitch',str(case['flare_pitch']),
                         '--sim-speed',str(case['sim_speed'])])
        print(f'{output.name} {case}',flush=True)
        with (output/'console.log').open('w') as stream:
            status=subprocess.run(args,cwd=output,stdout=stream,stderr=subprocess.STDOUT).returncode
        (output/'run.json').write_text(json.dumps(dict(case,exit_code=status),indent=2)+'\n')
        print(f'{output.name} exit {status}',flush=True)

    def worker(slot):
        # Each worker owns a PX4 instance number. Every mission has fresh
        # processes, sockets, logs, simulated clock and parameter storage.
        for index in range(slot,len(cases),jobs):
            single(index+1,cases[index],slot)
    if jobs==1:
        worker(0)
    else:
        with ThreadPoolExecutor(max_workers=jobs) as pool:
            list(pool.map(worker,range(jobs)))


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


def verify_archive(base, cases, report):
    """Check prior ULog digests before a recheck rewrites any trial results."""
    records=report['attempt_records']
    require(len(records)==report['attempts']==len(cases),'Archived attempt count changed')
    for i,(case,row) in enumerate(zip(cases,records),1):
        require(all(row.get(k)==v for k,v in case.items()),f'Archived case {i} changed')
        digest=row.get('ulog_sha256')
        if digest:
            paths=list((base/f'case-{i:02d}').glob('trial*/log/*/*.ulg'))
            require(len(paths)==1 and hashlib.sha256(paths[0].read_bytes()).hexdigest()==digest,
                    f'Case {i} no longer matches the archived PX4 log')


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
    parser.add_argument('--jobs',type=int,choices=range(1,13),default=1)
    parser.add_argument('--flare-height',type=float,choices=(.5,.6,.7,.75),default=.6)
    parser.add_argument('--flare-pitch',type=float,choices=(2.5,4.),default=4.)
    parser.add_argument('--sim-speed',type=float,choices=(1.,1.25,2.25,4.,6.,8.,12.,16.),default=1.25)
    args=parser.parse_args()
    base=args.directory.resolve()
    manifest=base/'campaign.json'
    if args.build:
        if not 0<=args.instance<=100-args.jobs or args.repeat<1:
            parser.error('Invalid instance or repetition count')
        binary_hash=hashlib.sha256((args.build/'bin/px4').read_bytes()).hexdigest()
        cases=[dict(version='5.5',repetition=i,mode=mode,wind=wind,pose_wait_s=.05,home_filter=True,view_compensation=True,
                    retain_point_extents=True,px4_sha256=binary_hash,flare_time=args.flare_time,
                    flare_height=args.flare_height,flare_pitch=args.flare_pitch,sim_speed=args.sim_speed,
                    speed_weight=args.speed_weight,slowdown_intervals=args.slowdown_intervals)
               for i,wind,mode in itertools.product(range(1,args.repeat+1),args.winds,args.modes)]
        base.mkdir()
        manifest.write_text(json.dumps(cases,indent=2)+'\n')
        launch(args.build.resolve(),base,cases,args.instance,args.jobs)
    path=base/'report.json'
    cases=json.loads(manifest.read_text())
    if args.recheck and path.exists():
        verify_archive(base,cases,json.loads(path.read_text()))
    results=collect(base,cases)
    path.write_text(json.dumps(results,indent=2,allow_nan=False)+'\n')
    print(path)
    return 0 if results['all_passed'] else 1


if __name__=='__main__':
    sys.exit(main())
