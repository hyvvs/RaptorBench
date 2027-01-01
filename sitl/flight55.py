"""Flight and independent evidence checks for sweep55.py."""
import json
import math
from pathlib import Path

import mission
import campaign
import landing_series
import physics55
import speed_audit
import validate
import guidance_review
import observation_time


def assess(work,case,record):
    path = work/'sortie.jsonl'
    events = list(map(json.loads,path.read_text().splitlines())) if path.is_file() else []
    phases = {r['phase']:r['monotonic_s'] for r in events if 'phase' in r}
    record['last_phase'] = next(reversed(phases),None)
    rows = [r for r in events if r.get('bridge')=='ACTIVE' and r.get('sent_s') is not None]
    if rows:
        timeline,goal = guidance_review.read(path)
        record['observation'] = observation_time.measure(timeline,goal)
        record['min_pose_mps'] = min(r['pose']['eas'] for r in rows)
        if 'speed_response_s' in rows[0]['feedback']:
            from performance57 import profile
            record['response57'] = profile(rows)
    # Keep independent landing evidence even when another check fails.
    opened = []
    try:
        audit = validate.inspect(work,log_observer=opened.append)
    except Exception:
        if record['last_phase']=='LANDED AND DISARMED':
            try:
                record['landing_only'] = campaign._landing_only(work)
            except Exception as exc:
                record['landing_problem'] = str(exc).replace(str(work),'trial')
        raise
    flight = landing_series.read(work)
    record.update(landing=flight,ulog_sha256=flight['ulog_sha256'],
                  wind_test=audit['wind_test'],minimum_m=audit['minimum_at_capture_m'],
                  obstacle=audit['lateral_avoidance'],recovery=audit['recovery'],
                  interruptions=len(audit['reacquisition']),
                  vertical=[v['action'] for v in audit.get('vertical_avoidance',{}).get('encounters',[])],
                  range=audit['range_report']['follow']['sih_reference'],
                  measurement=audit['range_report']['observed_minus_reference'])
    cfg = audit['scenario']
    validate.require(cfg['experiment']==case and cfg['version']=='5.5' and cfg['precision']
                     and cfg['weak_track'] and not cfg['blocked_return'] and cfg['release_check']
                     and cfg['px4_sha256']==record['px4_sha256'] and cfg['wind']==case['wind']
                     and cfg['survey_seconds']==case['survey_s'] and cfg['vertical_test']==case['vertical']
                     and cfg['sim_speed']==case['sim_speed'] and cfg['desired_m']==55. and cfg['minimum_m']==12.
                     and flight['mission_validation']=='PASS','Unexpected flight settings')
    record['timing'] = campaign.guidance_timing(rows)
    record['refined'] = campaign.check_refinement(rows)
    log, = opened
    speed = speed_audit.samples(log.get_dataset('airspeed_validated').data,
                                phases['SURVEY CONFIRMED'], phases['RETURN REQUESTED'])
    record['airspeed'] = speed
    diagnostic = physics55.analyse(log,seed=case['seed'], surface=case['surface'] or 'short_grass',
                                    slope_deg=case['slope_deg'],ambient_c=case['ambient_c'],
                                    cycles=case['cycles'],payload_kg=case['payload_kg'],
                                    usable_s=record['observation']['supported_s'],
                                    expected_params=physics55.sih_params(case['seed']) if case['airframe'] else None)
    (work/'physics.json').write_text(json.dumps(diagnostic,indent=2,allow_nan=False)+'\n')
    record['physics'] = diagnostic['evidence']
    validate.require(diagnostic['evidence']=='complete','Unverified replay inputs '+str(diagnostic['missing']))
    obstacle = record['obstacle']
    validate.require(obstacle['matched_course_requests']>0 and
                     obstacle['minimum_horizontal_m']>obstacle['padded_horizontal_m'],'Obstacle clearance')
    validate.require(not speed['below'] and not speed['above'],'Calibrated airspeed outside 9.1–20 m/s')
    validate.require(math.hypot(*flight['contact'])<=landing_series.PRECISION_M and
                     math.hypot(*flight['stop'])<=landing_series.PRECISION_M,'Contact or stop outside 10 m')


def run(build: Path, work: Path, case, instance, record):
    try:
        mission.fly(build,work,descent_test='tight',weak_track=True,higher_approach=True,
                    survey_seconds=case['survey_s'],vertical_test=case['vertical'],instance=instance,
                    precision=True,wind=case['wind'],flare_time=.3,flare_height=.6,flare_pitch=4.,
                    speed_weight=.4,slowdown_intervals=0,sim_speed=case['sim_speed'],experiment=case)
    except Exception:
        path=work/'sortie.jsonl'
        if path.is_file():
            for row in map(json.loads,path.read_text().splitlines()):
                if 'phase' in row:
                    record['last_phase']=row['phase']
                if 'rejected' in row:
                    record['rejected']=row['rejected']
        raise
    assess(work,case,record)
