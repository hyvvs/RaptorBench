"""Audit repeated complete PX4 SIH missions against the original landing point."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
from statistics import mean, median

if __package__:
    from .validate import PHASES, _plane, require
else:
    from validate import PHASES, _plane, require

# mission.plan's LAND point at the 1e-7 degree resolution of the PX4 readback.
# Keep the reference fixed even if the commanded path changes.
PROJECT = _plane((47.3962129, 8.5479784))
GROUND_AMSL = 488.
PRECISION_M = 10.


def approach_speed(log,contact_us):
    """Interpolate velocity at 10 cm AGL on the SIH level plane.

    PX4 logs this local truth stream more often than the global fixes.
    Contact itself can zero the vertical velocity before a global fix.
    """
    samples=log.get_dataset('vehicle_local_position_groundtruth').data
    trajectory=[(int(t),float(z),float(vx),float(vy),float(vz))
                for t,z,vx,vy,vz in zip(*(samples[k] for k in ('timestamp','z','vx','vy','vz')))
                if contact_us-1_000_000 <= int(t) <= contact_us]
    require(len(trajectory)>1 and all(math.isfinite(v) for row in trajectory for v in row)
            and all(0<b[0]-a[0]<=50_000 for a,b in zip(trajectory,trajectory[1:])),
            'Incomplete approach speed history')
    crossing=next(((a,b) for a,b in zip(trajectory,trajectory[1:]) if a[1]<-.1<=b[1]<0),None)
    require(crossing is not None,'Missing airborne speed sample near contact')
    a,b=crossing
    fraction=(-.1-a[1])/(b[1]-a[1])
    vx,vy,vz=(x+fraction*(y-x) for x,y in zip(a[2:],b[2:]))
    return dict(height_m=.1,horizontal_mps=round(math.hypot(vx,vy),3),down_mps=round(vz,3))


def positions(log, touchdown, mode, *, diagnostics=None):
    """Measure first contact and final settled position on the SIH level plane."""
    status = log.get_dataset('vehicle_status').data
    nav = list(map(int,status['nav_state']))
    require(3 in nav and 5 in nav and mode in nav[nav.index(3)+1:nav.index(5)],
            'Missing mission, survey or return')
    require(not log.dropouts and 2 in status['arming_state'] and status['arming_state'][-1] == 1
            and not any(status['failsafe']) and log.get_dataset('vehicle_land_detected').data['landed'][-1],
            'Incomplete log, failsafe or missing disarm')
    triplet = log.get_dataset('position_setpoint_triplet').data
    landing = next((int(t) for t,kind,valid in zip(triplet['timestamp'],triplet['current.type'],
                                                  triplet['current.valid']) if valid and kind == 4), None)
    require(landing is not None, 'Missing LAND segment')
    truth = log.get_dataset('vehicle_global_position_groundtruth').data
    samples = [(int(t), float(z)-GROUND_AMSL, PROJECT((float(lat),float(lon)), 'SIH'))
               for t,z,lat,lon in zip(*(truth[k] for k in ('timestamp','alt','lat','lon')))
               if int(t) >= landing]
    require(samples and samples[0][1] > 1 and samples[0][0]-landing < 500000
            and all(math.isfinite(height) for _,height,_ in samples)
            and abs(samples[-1][0]-int(status['timestamp'][-1])) < 500000
            and all(0 < b[0]-a[0] < 500000 for a,b in zip(samples,samples[1:])),
            'Incomplete SIH landing trajectory')
    first = next((s for s in samples if s[1] <= .01), None)
    require(first and first[0] == touchdown['first_ground_sample_us']
            and [round(x,2) for x in first[2]] == touchdown['offset_m_east_north']
            and round(math.hypot(*first[2]),2) == touchdown['radial_error_m'],
            'First contact differs from the original audit')
    # The aircraft may slide after first contact. Measure the endpoint
    # independently and require slow motion throughout the final half second.
    tail = [s for s in samples if samples[-1][0]-s[0] <= 500000]
    # SIH's fixed-wing ground force stops vertical motion without resetting
    # altitude to zero. A stable position can remain below the model plane.
    # Report that independently of whether horizontal motion has stopped.
    levels=[s[1] for s in tail]
    require(tail[-1][0]-tail[0][0] >= 400000 and max(levels)<=.01
            and max(levels)-min(levels)<=.01
            and all(math.dist(a[2],b[2])*1e6 <= .5*(b[0]-a[0]) for a,b in zip(tail,tail[1:])),
            'Missing settled ground position')
    if diagnostics is not None:
        diagnostics.update(stop_above_plane_m=round(levels[-1],4),
                           stop_within_1cm=all(abs(h)<=.01 for h in levels),
                           deepest_below_plane_m=round(max(0.,-min(s[1] for s in samples)),4))
    return first[2], tail[-1][2]


def read(directory,*,require_precision=False):
    from pyulog import ULog
    audit = json.loads((directory/'result.json').read_text())
    touchdown = audit['touchdown']
    times = [audit['elapsed_from_start_s'][phase] for phase in PHASES[1:]]
    require(times[0] == 0. and all(a <= b < math.inf for a,b in zip(times,times[1:]))
            and times[4] < times[5] < times[-1], 'Incomplete mission phases')
    # A missing diversion in a completed survey fails the mission. Retain
    # its landing for the error statistics and propagate failure on exit.
    require(audit['validation'] in ('PASS','FAIL_OBSTACLE_COVERAGE')
            and audit['telemetry_landed'] and audit['telemetry_disarmed']
            and audit['planned_contact_m_east_north'] == [180,-170]
            and audit['approach']['inside_lateral_limit'] and touchdown['allowed_radius_m'] == 35.
            and touchdown['allowed_slide_m']==65. and touchdown['inside_touchdown_radius']
            and touchdown['inside_slide_limit']
            and audit['altitude_response']['matches_requested_scale'],
            'Failed flight audit or changed landing criteria')
    logs = list(directory.glob('log/*/*.ulg'))
    require(len(logs) == 1, 'Expected one PX4 log')
    digest = hashlib.sha256(logs[0].read_bytes()).hexdigest()
    require(digest == audit['ulog_sha256'], 'PX4 log does not match the flight audit')
    log = ULog(str(logs[0]), message_name_filter_list=[
        'vehicle_status','vehicle_land_detected','position_setpoint_triplet',
        'vehicle_global_position_groundtruth','vehicle_local_position_groundtruth'])
    plane={}
    contact, stop = positions(log,touchdown,audit['px4_external_slot'],diagnostics=plane)
    cfg = audit['scenario']
    if audit['validation']=='FAIL_OBSTACLE_COVERAGE':
        require(not cfg.get('blocked_return') and audit['stationary_obstacle_avoidance_requests']==0,
                'Inconsistent obstacle coverage failure')
    if require_precision:
        require(cfg.get('precision') is True and cfg.get('higher_approach') is True
                and audit['approach_orbit_height_m']==34. and audit['sih_altitude_time_constant_scale']==.2
                and cfg['survey_seconds']==(45. if cfg.get('blocked_return') else 120.),
                'Expected a full precision flight with matching approach and survey duration')
    if cfg.get('precision'):
        feedback=audit['glide_feedback']
        phase=feedback['prelanding_phase'] if cfg.get('version') in ('5.4','5.5') else 'survey'
        if phase=='return':
            level=feedback['survey']
            require(cfg.get('blocked_return') and level['median_gain'] is None
                    and 0<=level['samples']<10 and level['level_samples']>10
                    and 0<=level['max_residual_mps']<.01,
                    'Unverified level-search response')
        require(phase in ('survey','return'),'Unknown prelanding gain interval')
        require(cfg.get('bounded_glide_lead') and audit['terrain']['terrain_mode']==2
                and audit['terrain']['glide_reference_distinguished']
                and 0<audit['terrain']['max_glide_lead_m']<=.5
                and abs(feedback['final']['median_gain']-.3)<.025
                and abs(feedback[phase]['median_gain']-.3)<.025,
                'Unverified terrain-relative landing or gain response')
    scenario = ('blocked_return' if cfg.get('blocked_return') else
                'vertical' if cfg.get('vertical_test') else
                'weak_track' if cfg.get('weak_track') else 'standard')
    return dict(ulog_sha256=digest, scenario=scenario,mission_validation=audit['validation'],
                survey_s=audit['recovery']['first_active_send_to_return_s'],
                start_to_disarm_s=audit['elapsed_from_start_s']['LANDED AND DISARMED'],
                speed_before_contact=approach_speed(log,touchdown['first_ground_sample_us']),sih_plane=plane,
                contact=contact, stop=stop, slide_m=touchdown['post_contact_path_m'])


def summarize(flights,*,repeated=False,allow_single=False):
    require(len(flights) >= 2 or (allow_single and len(flights)==1), 'Supply at least two completed missions')
    require(len({f['ulog_sha256'] for f in flights}) == len(flights), 'Duplicate PX4 log')
    counts=Counter(r['scenario'] for r in flights)
    if repeated:
        require(set(counts)=={'weak_track','vertical','blocked_return'}
                and min(counts.values())>=2 and len(set(counts.values()))==1,
                'Repeat each of the three scenarios equally, at least twice')
    def stats(key):
        radii = [math.hypot(*r[key]) for r in flights]
        return dict(mean_m=round(mean(radii),3), median_m=round(median(radii),3),
                    worst_m=round(max(radii),3),
                    mean_offset_m_east_north=[round(mean(axis),3) for axis in zip(*(r[key] for r in flights))])
    runs = []
    for i,flight in enumerate(flights,1):
        row = dict(flight, run=i, within_precision=math.hypot(*flight['contact']) <= PRECISION_M)
        for key in ('contact','stop'):
            xy = row.pop(key)
            row[key+'_offset_m_east_north'] = [round(v,3) for v in xy]
            row[key+'_error_m'] = round(math.hypot(*xy),3)
        runs.append(row)
    hits = sum(r['within_precision'] for r in runs)
    passed = sum(r['mission_validation']=='PASS' for r in runs)
    return dict(scope='PX4 SIH. Radial errors from the same planned point. Precision applies to first contact.',
                trials=len(runs), by_scenario=dict(counts),missions_passed=passed,
                series_passed=(passed==hits==len(runs)),
                mission_radius_m=35., precision_m=PRECISION_M, within_precision=hits,
                all_within_precision=hits == len(runs), contact=stats('contact'), stop=stats('stop'), runs=runs)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--repeated',action='store_true',
                        help='Require at least two full precision runs of each scenario in equal numbers.')
    parser.add_argument('trials', nargs='+', type=Path)
    args=parser.parse_args()
    try:
        report = summarize([read(d,require_precision=args.repeated) for d in args.trials],
                           repeated=args.repeated)
    except (OSError,ValueError,KeyError,IndexError) as exc:
        parser.error(str(exc))
    print(json.dumps(report,indent=2,allow_nan=False))
    raise SystemExit(0 if report['series_passed'] else 1)
