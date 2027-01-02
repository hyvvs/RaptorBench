"""Read the mission log and an independent flight-controller log. Fail closed."""
from collections import Counter
import csv
import hashlib
from itertools import groupby
import json
import math
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'app'))
from survey_map import _plane
if __package__:
    from . import landing_aim60
else:
    import landing_aim60

PHASES=("HAND LAUNCH REVIEW","MISSION START REQUESTED","HOLD","AIRBORNE REVIEW",
        "SURVEY REQUESTED","SURVEY CONFIRMED","RETURN REQUESTED","RETURN CONFIRMED",
        "LANDED AND DISARMED")

def require(test,reason):
    if not test:
        raise ValueError(reason)

def contact(log,review):
    """Estimate first contact independently of the delayed land detector.

    SIH airplane has a level ground plane at the fixture's patch height.
    Take the first simulated truth fix within 1 cm of that plane after LAND.
    Never apply this assumption to an aircraft log.
    """
    plan,site=landing_aim60.reference(review['plan']),review['site']
    frames=log.get_dataset('position_setpoint_triplet').data
    stamp=next(int(t) for t,v in zip(frames['timestamp'],frames['current.type']) if v==4)
    project=_plane(plan['land'][:2])
    truth=log.get_dataset('vehicle_global_position_groundtruth').data
    samples=[(int(t),float(h)-site['landing_height_m'],project((float(lat),float(lon)),'Truth'))
             for t,h,lat,lon in zip(*(truth[k] for k in ('timestamp','alt','lat','lon'))) if int(t)>=stamp]
    require(len(samples)>2 and samples[0][1]>1. and
            all(0<b[0]-a[0]<500000 for a,b in zip(samples,samples[1:])), 'Missing SIH truth data')
    index=next((i for i,(_,height,_) in enumerate(samples) if height<=.01),None)
    require(index is not None,'No simulated ground contact')
    point=samples[index][2]
    radius=math.hypot(*point)
    slide=sum(math.dist(a[2],b[2]) for a,b in zip(samples[index:],samples[index+1:]))
    return dict(first_ground_sample_us=samples[index][0],
                offset_m_east_north=[round(x,2) for x in point],
                radial_error_m=round(radius,2),allowed_radius_m=site['scatter_m'],
                inside_touchdown_radius=radius<=site['scatter_m'],
                post_contact_path_m=round(slide,2),allowed_slide_m=site['slide_m'],
                inside_slide_limit=slide<=site['slide_m'])

def approach(log,review,work):
    """Evaluate every ULog GPS estimate from LAND selection through disarm.

    A stopped aircraft inside the patch does not imply it flew the approach.
    Use the original survey tangent, not the previous point reported by PX4.
    """
    plan,site=landing_aim60.reference(review['plan']),review['site']
    frames=log.get_dataset('position_setpoint_triplet').data
    active=[i for i,v in enumerate(frames['current.type'])
            if v==4 and frames['current.valid'][i]]
    require(active,'No PX4 LAND setpoint')
    first=active[0]
    stamp=int(frames['timestamp'][first])
    project=_plane(plan['land'][:2])
    angle=math.radians(plan['approach_deg'])
    def axes(lat,lon):
        x,y=project((float(lat),float(lon)),'PX4 log')
        return (x*math.sin(angle)+y*math.cos(angle),x*math.cos(angle)-y*math.sin(angle))
    require(frames['previous.valid'][first],'No previous PX4 setpoint')
    previous=axes(frames['previous.lat'][first],frames['previous.lon'][first])
    offset=math.hypot(previous[0]+plan['approach_m'],previous[1])
    limit=site['approach_width_m']/2-plan['margin_m']
    positions=log.get_dataset('vehicle_global_position').data
    rows=[]
    for t,lat,lon,height in zip(*(positions[k] for k in ('timestamp','lat','lon','alt'))):
        if int(t)<stamp:
            continue
        along,cross=axes(lat,lon)
        rows.append(((int(t)-stamp)/1e6,along,cross,float(height)-site['landing_height_m']))
    require(len(rows)>2 and rows[0][0]<.5 and
            all(0<b[0]-a[0]<.5 for a,b in zip(rows,rows[1:])),'Incomplete approach evidence')
    require(rows[0][1]<-site['patch_before_m'] and rows[-1][1]>-site['patch_before_m'],
            'No approach crossing into the patch')
    peak=max(abs(r[2]) for r in rows)
    with (work/'approach.csv').open('w',newline='') as stream:
        writer=csv.writer(stream,lineterminator='\n')
        writer.writerow(['seconds_from_land_selection','along_m','cross_m','height_over_patch_m'])
        for r in rows:
            writer.writerow([round(x,3) for x in r])
    return dict(ulog_samples=len(rows),previous_point_error_from_tangent_m=round(offset,2),
                lateral_limit_after_margin_m=round(limit,2),peak_abs_cross_track_m=round(peak,2),
                inside_lateral_limit=peak<limit)

def altitude_response(log,contact_us):
    """Check the actual TECS state on final, independently of parameter values."""
    frames=log.get_dataset('position_setpoint_triplet').data
    selection=next(int(t) for t,v,ok in zip(frames['timestamp'],frames['current.type'],
                                             frames['current.valid']) if ok and v==4)
    tecs=log.get_dataset('tecs_status').data
    # This fixture has a long approach. Exclude entry slew and flare.
    samples=[(int(t),float(x)) for t,x in zip(tecs['timestamp'],tecs['altitude_time_constant'])
             if selection+10_000_000<=t<=contact_us-3_000_000]
    base=float(log.initial_parameters['FW_T_ALT_TC'])
    scale=float(log.initial_parameters['FW_LND_THRTC_SC'])
    require(len(samples)>=10 and samples[0][0]-selection<10_500_000
            and contact_us-samples[-1][0]<3_500_000
            and all(0<b[0]-a[0]<500000 for a,b in zip(samples,samples[1:]))
            and all(0<x<math.inf for t,x in samples) and 0<base<math.inf and 0<scale<=1.,
            'Incomplete TECS final approach evidence')
    values=[v for t,v in samples]
    return dict(samples=len(values),base_time_constant_s=round(base,3),expected_s=round(base*scale,3),
                min_s=round(min(values),3),max_s=round(max(values),3),
                matches_requested_scale=all(math.isclose(v,base*scale,abs_tol=.01) for v in values))


def tracking_metrics(rows,goal):
    """Time-series quality. Keep missing observations out of all range statistics."""
    follow=[r for r in rows if r["command"]["state"]=="FOLLOW"]
    require(follow and all(r['vision']=='tracking' and
            r['command']['track'] is not None and
            math.isfinite(r['command']['distance']) for r in follow),'Invalid follow evidence')
    err=[r["command"]["distance"]-goal for r in follow]
    speeds=[r["pose"]["eas"] for r in rows]
    request_error=[abs(r["command"]["eas"]-v) for r,v in zip(rows,speeds)]
    require(all(math.isfinite(v) and v>0 for v in speeds),'Missing measured equivalent airspeed')
    interruptions=[]
    for i,r in enumerate(rows):
        if r["vision"]=="ambiguous" and (not i or rows[i-1]["vision"]!="ambiguous"):
            found=next((v for v in rows[i+1:] if v["command"]["state"]=="FOLLOW"),None)
            require(found is not None,'No follow after interruption')
            interruptions.append(round(found["sent_s"]-r["sent_s"],3))
    return dict(observed_follow_samples=len(err),
                follow_mean_signed_error_m=round(sum(err)/len(err),3),
                peak_absolute_follow_error_m=round(max(map(abs,err)),3),
                interruption_to_follow_s=interruptions,
                observed_survey_eas_proxy_mps=[round(v,2) for v in (min(speeds),max(speeds))] if speeds else None,
                mean_absolute_request_minus_observed_eas_mps=round(sum(request_error)/len(request_error),3))


def reacquisition(rows,*,strict=True):
    """Distinguish a fresh visual fit from an obstacle override of ACQUIRE.

    The planner publishes a range rate only after a fit on new observations.
    AVOID can replace the displayed guidance state before or after that fit.
    Strict checks apply to 5.4. The compact 5.3 campaign summary is retained
    for old archives, which had a separate explicit-state validation.
    """
    gaps=[]
    for i,r in enumerate(rows):
        if r['vision']!='ambiguous' or not i or rows[i-1]['vision']=='ambiguous':
            continue
        old=rows[i-1]
        j=i
        while j<len(rows) and rows[j]['vision']=='ambiguous':
            require(rows[j]['generation']>old['generation'] and rows[j]['encounter'] is None,
                    'Old identity carried through an interruption')
            if strict:
                require(rows[j]['feedback']['range_rate_mps'] is None,
                        'Motion estimate during visual interruption')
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
        gap=dict(fresh_samples=len(new),span_s=round(span,3),
                 acquire_requests=sum(x['command']['state']=='ACQUIRE' for x in new),
                 avoid_requests=sum(x['command']['state']=='AVOID' for x in new))
        if strict:
            gap.update(_motion_evidence(rows,i,j,k))
        gaps.append(gap)
    return gaps


def _motion_evidence(rows,i,j,k):
    old=rows[i-1]
    new=rows[j:k+1]
    key=new[0]['command']['track']
    require(old['vision']=='tracking' and old['command']['track'] and key and
            key[0]==new[0]['generation'] and key[1:]==old['command']['track'][1:] and
            all(a['frame']<b['frame'] and a['capture_s']<b['capture_s']
                for a,b in zip(rows[i-1:k],rows[i:k+1])) and
            all(0<=x['sent_s']-x['capture_s']<=.35 for x in new),
            'Stale or changed reacquisition frames')
    first_fit=None
    for index,x in enumerate(new):
        state=x['command']['state']
        f=x['feedback']
        rate=f['range_rate_mps']
        if rate is None:
            require(first_fit is None and state in ('ACQUIRE','AVOID')
                    and f['last_positions_held']>0,
                    'Reacquisition lost its fit or previous position')
        else:
            require(math.isfinite(rate) and state in ('AVOID','FOLLOW'),
                    'Invalid post-loss motion evidence')
            if first_fit is None:
                first_fit=index
        if state=='AVOID':
            require(f['candidates_checked']>1 or f['vertical_action'] in ('CLIMB','DESCEND'),
                    'Unverified avoidance during reacquisition')
    require(first_fit is not None and first_fit>=3 and
            .35<=new[first_fit]['capture_s']-new[0]['capture_s']<=1.2,
            'No independent post-loss motion fit')
    for x in rows[k:]:
        if (x['vision']!='tracking' or x['encounter']!=old['encounter']
                or x['command']['track']!=key):
            break
        if x['command']['state']=='FOLLOW' and x['feedback']['last_positions_held']==0:
            return dict(samples_to_fit=first_fit+1,
                        fit_span_s=round(new[first_fit]['capture_s']-new[0]['capture_s'],3),
                        avoidance_masked_acquisition=all(x['command']['state']=='AVOID'
                                                         for x in new[:first_fit]))
    raise ValueError('Unresolved previous position after track reset')


def review_return(events, phases, rows, fixture):
    blocked=fixture.get('blocked_return',False)
    reason='No local route during survey' if blocked else 'Survey complete'
    require(phases[-3]['reason']==reason,'Unexpected return trigger')
    duration=phases[-3]['monotonic_s']-rows[0]['sent_s']
    if 'survey_seconds' in fixture:
        require(abs(duration-fixture['survey_seconds'])<.4,'Return outside the test window')
    require(all(0<b['sent_s']-a['sent_s']<=.25 for a,b in zip(rows,rows[1:])),
            'Missing or out-of-order survey requests')
    audit=dict(reason=reason,first_active_send_to_return_s=round(duration,3))
    if blocked:
        rejected=[r for r in events if 'rejected' in r]
        require(len(rejected)==1 and rejected[0]['rejected'].startswith('No local path meets'),
                'Missing local-route exhaustion')
        failure=rejected[0]
        require(0<failure['sampled_sectors']<72 and failure['nearest_m']>45. and
                rows[-1]['sent_s']<failure['monotonic_s']<=phases[-3]['monotonic_s'] and
                not any('seq' in r for r in events[events.index(failure)+1:]) and
                duration<fixture['duration_s']-5.,'Unverified blocked-route handover')
        audit.update(supported_sectors_at_rejection=failure['sampled_sectors'],
                     rejected_sweep=failure['sweep'],
                     no_guidance_after_rejection=True,
                     scheduled_limit_s=fixture['duration_s'],
                     return_confirmation_s=round(phases[-2]['monotonic_s']-phases[-3]['monotonic_s'],3))
    return audit


def home_height(log,review):
    """Check all home changes from takeoff through disarm, plus the value at takeoff."""
    home=log.get_dataset('home_position').data
    status=log.get_dataset('vehicle_status').data
    stamps={int(v) for v in status['takeoff_time'] if v}
    require(len(stamps)==1 and min(stamps)>0,'Missing or ambiguous takeoff time')
    takeoff,=stamps
    times=list(map(int,home['timestamp']))
    require(times and times[0]<=takeoff and all(b>=a for a,b in zip(times,times[1:]))
            and len(times)==len(home['alt'])==len(home['valid_alt']),'Invalid home chronology')
    first=max(i for i,t in enumerate(times) if t<=takeoff)
    heights=list(map(float,home['alt'][first:]))
    start=review['plan']['start'][2]
    tol=review['site']['height_error_m']
    require(all(home['valid_alt'][first:]) and start==488. and tol==3.
            and log.initial_parameters['COM_HOME_EN']==1,'Invalid home height reference')
    errors=[abs(v-start) for v in heights]
    require(all(v<=tol for v in errors),'Logged home elevation outside the reviewed band')
    return dict(launch_amsl_m=start,tolerance_m=tol,peak_error_m=round(max(errors),4),
                changes=sum(a!=b for a,b in zip(heights,heights[1:])))


def inspect(work,*,baseline_50=False,log_observer=None):
    from pyulog import ULog
    events=[json.loads(line) for line in (work/'sortie.jsonl').read_text().splitlines()]
    phases=[r for r in events if 'phase' in r and r['phase']!='LAUNCH EVENT']
    require(tuple(r['phase'] for r in phases)==PHASES,'Missing, duplicate or out of order flight phase')
    require([r['detector'] for r in events if 'detector' in r and r['detector']!='waiting']
            ==['detected','enabled'],'Missing detector evidence')
    packets=[r for r in events if 'seq' in r]
    require([r['seq'] for r in packets]==list(range(1,1+len(packets))),'Guidance sequence gap')
    accepted=[r for r in packets if r['bridge']=='ACTIVE']
    counts=Counter(r['command']['state'] for r in accepted)
    scenario=work/'scenario.json'
    fixture=json.loads(scenario.read_text()) if scenario.is_file() else {}
    blocked=fixture.get('blocked_return',False)
    current=fixture.get('version') in ('5.4','5.5')
    gaps54=None
    expected={'SEARCH'} if blocked else {'SEARCH','ACQUIRE','FOLLOW','AVOID'}
    if fixture.get('weak_track'):
        expected.add('LOST')
        lost=[i for i,r in enumerate(accepted) if r['vision']=='ambiguous']
        require(len(lost)>=2 and lost[0]>0,'Missing visual interruption')
        require(all(accepted[i]['command']['distance'] is None and
                    accepted[i]['command']['track'] is None and
                    accepted[i]['feedback']['last_positions_held']>0 and
                    accepted[i]['command']['eas']<=accepted[i-1]['command']['eas']+1e-6
                    for i in lost),'Range, identity or acceleration during visual loss')
        if fixture.get('reset_generation_on_gap'):
            earlier=accepted[lost[0]-1]
            require(earlier['command']['state']=='FOLLOW','No prior follow before visual loss')
            require(all(r['generation']>earlier['generation'] and r['encounter'] is None
                        for r in (accepted[i] for i in lost)), 'Stale track carried through loss')
            require(any(r['generation']>earlier['generation'] and
                        r['command']['state']=='FOLLOW' and
                        r['feedback']['last_positions_held']==0 and r['encounter']==earlier['encounter']
                        for r in accepted[lost[-1]+1:]),'No fresh motion after the track reset')
        if current:
            require(fixture.get('reset_generation_on_gap') is True,'Missing track reset policy')
            gaps54=reacquisition(accepted)
        else:
            after=[r['command']['state'] for r in accepted[lost[-1]+1:]]
            require('ACQUIRE' in after and 'FOLLOW' in after and
                    after.index('ACQUIRE')<after.index('FOLLOW'),'No fresh reacquisition after loss')
    require(set(counts)==expected,f'Incomplete guidance coverage {counts}')
    if fixture:
        require(all(r['environment'] and r['health']['camera_age_ms']>=0 for r in accepted),
                'Missing sensor audit')
        require(all(abs(b['command']['eas']-a['command']['eas'])<=
                    fixture['speed_slew']*(b['sent_s']-a['sent_s']+.05)+1e-6
                    for a,b in zip(accepted,accepted[1:])), 'Airspeed request slope')
    runs=[(state,len(list(group))) for state,group in groupby(accepted,key=lambda r:r['command']['state'])]
    require(blocked or ([state for state,_ in runs[:3]]==['SEARCH','ACQUIRE','FOLLOW'] and runs[-1][0]=='FOLLOW'),
            'No completed search, acquisition and follow after diversion')
    require(len({r['mode'] for r in accepted})==1,'Mode changed')
    ranges=[r['command']['distance'] for r in accepted if r['command']['state']=='FOLLOW']
    speeds=[r['command']['eas'] for r in accepted if r['command']['state']=='FOLLOW']
    if blocked:
        require(all(r['vision']=='searching' and r['command']['distance'] is None
                    and r['command']['track'] is None for r in accepted),'Unexpected bird on search-only return')
    else:
        require(min(ranges)>12. and max(speeds)-min(speeds)>.1,'Follow feedback absent')
    trace=json.loads((work/'trace.json').read_text())
    require(all(math.hypot(p['x'],p['y'])<1500 for p in trace),'Fence excursion')
    require(trace[-1]['landed']==1 and not trace[-1]['armed'] and trace[-1]['speed']<=.5,
            'Final state is not stationary, landed and disarmed')
    logs=list(work.glob('log/*/*.ulg'))
    require(len(logs)==1,'Expected one PX4 log')
    log=ULog(str(logs[0]))
    if log_observer is not None:
        log_observer(log)
    require(not log.dropouts,'Incomplete PX4 log')
    status=log.get_dataset('vehicle_status').data
    nav=list(map(int,status['nav_state']))
    mode=accepted[0]['mode']
    require(3 in nav and mode in nav and 5 in nav and nav.index(3)<nav.index(mode)<nav.index(5),
            'PX4 did not report Mission, selected slot, Return in order')
    require(2 in status['arming_state'] and not any(status['failsafe']),'No arming or PX4 failsafe')
    require(status['arming_state'][-1]==1 and log.get_dataset('vehicle_land_detected').data['landed'][-1],
            'PX4 log does not confirm landing and disarm')
    last_fix=log.get_dataset('vehicle_global_position').data['timestamp'][-1]
    require(abs(int(last_fix)-int(status['timestamp'][-1]))<500000,'Position log ended early')
    require(not any(log.get_dataset('failsafe_flags').data['geofence_breached']),'PX4 fence breach')
    recovery=review_return(events,phases,accepted,fixture)
    survey_start=phases[5]['monotonic_s']
    survey_end=phases[6]['monotonic_s']
    def survey_values(topic,field):
        data=log.get_dataset(topic).data
        values=[float(v) for t,v in zip(data['timestamp'],data[field])
                if survey_start+.25 < t/1e6 < survey_end-.25]
        require(len(values)>10 and all(map(math.isfinite,values)),f'Missing {topic} samples')
        return values
    eas=survey_values('fixed_wing_longitudinal_setpoint','equivalent_airspeed')
    survey_values('fixed_wing_lateral_setpoint','course')
    require(min(eas)>0 and (blocked or max(eas)-min(eas)>.1),'Invalid PX4 airspeed setpoints')
    landing_aim60.confirm(phases[0]['plan'],fixture,log.get_dataset('position_setpoint_triplet').data)
    path=approach(log,phases[0],work)
    ground=contact(log,phases[0])
    failed=[name for name,ok in (('APPROACH_CORRIDOR',path['inside_lateral_limit']),
                                  ('TOUCHDOWN',ground['inside_touchdown_radius']),
                                  ('SLIDE',ground['inside_slide_limit'])) if not ok]
    log_messages=(work/'px4.log').read_text(errors='replace')
    changed='RB_SIH_USE_FINAL_TANGENT' in log_messages
    candidate='RB_RTL_APPROACH_TANGENT' in log_messages
    start=phases[1]['monotonic_s']
    version=fixture.get('version','4.9')
    if baseline_50:
        require(fixture.get('survey_seconds',0)>12 and not blocked and
                all('speed_bias_mps' not in r['feedback'] and
                    'vertical_action' not in r['feedback'] for r in accepted),
                'Unexpected feedback in 5.0 controller comparison')
        version='5.0 controller with the 5.1 extended fixture'
    output=dict(software=f'PX4 v1.17.0, SIH airplane 10041, Raptor Bench {version}',
                scope='One simulated flight, native uORB test adapter. Synthetic release, radio, bird positions and lidar.',
                navigator=('RTL approach tangent candidate' if candidate else
                           'SIH-only tangent experiment' if changed else 'No tangent correction observed'),
                touchdown=ground,
                sih_descent_experiment=not math.isclose(
                    log.initial_parameters['FW_LND_THRTC_SC'],1.,abs_tol=1e-5),
                approach=path,ulog_sha256=hashlib.sha256(logs[0].read_bytes()).hexdigest(),
                px4_external_slot=mode,px4_log_nav_states=list(dict.fromkeys(nav)),
                elapsed_from_start_s={r['phase']:round(r['monotonic_s']-start,3) for r in phases[1:]},
                recovery=recovery,active_requests=dict(counts),consecutive_requests=runs,
                airspeed_requests_while_following_mps=[round(v,2) for v in (min(speeds),max(speeds))] if speeds else None,
                synthetic_bird_range_m=[round(v,2) for v in (min(ranges),max(ranges))] if ranges else None,
                requested_range_m=None if blocked else fixture.get("desired_m",55.),nearest_synthetic_scan_return_m=round(min(r['nearest_m'] for r in accepted),2),
                px4_logged_survey_airspeed_setpoints_mps=[round(v,2) for v in (min(eas),max(eas))],
                max_recorded_height_above_site_m=max(p['height'] for p in trace),
                final_fix_m_east_north=[trace[-1]['x'],trace[-1]['y']],
                planned_contact_m_east_north=[180,-170],telemetry_landed=True,telemetry_disarmed=True)
    if fixture:
        scale=log.initial_parameters['FW_LND_THRTC_SC']
        require(math.isclose(scale,fixture.get('descent_scale',.3 if fixture['descent_test'] else 1.),
                             abs_tol=1e-5),'Unexpected low-height control scale')
        output['sih_altitude_time_constant_scale']=round(float(scale),3)
        output['altitude_response']=altitude_response(log,ground['first_ground_sample_us'])
        if fixture.get('precision'):
            from terrain_report import report as terrain_audit
            from glide_feedback import verify as check_glide
            require(candidate and fixture.get('bounded_glide_lead') and
                    output['altitude_response']['matches_requested_scale'],
                    'Missing landing candidate or incorrect low-height response')
            contact_us=ground['first_ground_sample_us']
            output['terrain']=terrain_audit(log,phases[0],contact_us,bounded_lead=True)
            output['glide_feedback']=check_glide(log,phases[0],survey_start,survey_end,
                                                 contact_us,blocked_return=current and blocked)
            if current:
                feedback=output['glide_feedback']
                feedback['prelanding_phase']='return' if 'return' in feedback else 'survey'
        output['passive_review']=phases[-1].get('approach_review')
        output['scenario']=fixture
        output['approach_orbit_height_m']=round(phases[0]['plan']['approach'][2]-
                                                phases[0]['site']['landing_height_m'],2)
        output['ambiguous_observations']=sum(r['vision']=='ambiguous' for r in accepted)
        output['peak_camera_age_ms']=max(r['health']['camera_age_ms'] for r in accepted)
        output['stationary_obstacle_avoidance_requests']=sum(
            r['command']['state']=='AVOID' and r['nearest_m']<45 for r in accepted)
        if not blocked:
            # Keep the independent landing evidence even when the observed
            # point did not exercise avoidance. Still fail the mission below.
            if not output['stationary_obstacle_avoidance_requests']:
                failed.append('OBSTACLE_COVERAGE')
            goal=fixture['desired_m']
            output['feedback_metrics']=tracking_metrics(accepted,goal)
            output['mean_absolute_follow_error_m']=round(sum(abs(x-goal) for x in ranges)/len(ranges),3)
            if fixture.get('survey_seconds',12)>12:
                from range_report import report
                output['range_report']=report(work,log)
                gaps=output['feedback_metrics']['interruption_to_follow_s']
                require(len(gaps)==sum(t<fixture['survey_seconds'] for t in (2.2,45.,86.)),
                        'Missing long-survey visual interruption or reacquisition')
        if fixture.get('vertical_test'):
            from vertical_report import report
            output['vertical_avoidance']=report(work,log)
        if gaps54 is not None:
            output['reacquisition']=gaps54
        if fixture.get('version') in ('5.3','5.4','5.5'):
            import lateral_exercise
            import startup_health
            import wind_report
            require(fixture.get('precision') is True,'Incomplete wind landing fixture')
            output['startup_health']=startup_health.verify(log,fixture['startup'])
            if fixture.get('home_filter'):
                require('RB_SIH_HOME_FILTER' in (work/'px4.log').read_text(errors='replace'),
                        'Missing simulator home filter marker')
                output['home_height']=home_height(log,events[0])
            if fixture.get('release_check'):
                require(log_messages.count('RB_SIH_RELEASE READY')==1
                        and 'RB_SIH_RELEASE WITHHELD' not in log_messages,
                        'Missing simulated pre-release health check')
            output['wind_test']=wind_report.report(log,fixture,survey_start,survey_end,ground)
            if not blocked:
                output['lateral_avoidance']=lateral_exercise.report(work,log)
                # Check position truth during diversions and interruptions too.
                references=[r['sih_reference'] for r in output['range_report']['by_state'].values()]
                nearest=min(r['min_m'] for r in references if r['samples'])
                require(nearest>fixture['minimum_m'],'Synthetic separation lost at capture')
                output['minimum_at_capture_m']=nearest
    output['validation']='FAIL_'+'_'.join(failed) if failed else 'PASS'
    (work/'result.json').write_text(json.dumps(output,indent=2,allow_nan=False)+'\n')
    require(not failed,f"Failed {failed}. See {work/'result.json'}")
    return output

if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('work',type=Path)
    parser.add_argument('--check-altitude-response',action='store_true',
                        help='Also require the logged TECS response to match the low-height scale.')
    parser.add_argument('--baseline-50',action='store_true',
                        help='Label an extended flight using the original 5.0 app for comparison.')
    args=parser.parse_args()
    result=inspect(args.work,baseline_50=args.baseline_50)
    if args.check_altitude_response:
        require(result.get('altitude_response',{}).get('matches_requested_scale') is True,
                'The requested low-height altitude response was not observed on final')
    print(json.dumps(result,indent=2))
