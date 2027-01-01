"""Reproduce the 5.6 focused comparison from the original SIH run directories.

With no arguments, validate and summarize the published compact evidence.
Only common passes are included in paired accuracy statistics. Failures are
retained and reported independently, including those that reached landing.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import statistics

if __package__:
    from .sweep55 import manifest, WINDS
else:
    from sweep55 import manifest, WINDS


INCOMPLETE = {108, 221, 257, 662, 683, 685, 704, 720, 725, 767, 812, 816, 828, 830, 851, 892}
POST = {622, 813, 643, 774}
RANGE = {879, 753, 46, 795, 653, 88, 858, 758}
EXTRA = {900, 49, 146, 246, 521, 621, 648, 651, 711, 672}
FULL = INCOMPLETE | POST | RANGE | EXTRA
TURN = {648, 662, 683, 704, 720, 725, 767, 812, 816, 828, 830, 851}
GROUND = {381, 385, 388, 421, 471}
LAND = 'LANDED AND DISARMED'
CASES = {row['id']: row for row in manifest()}
ARCHIVE = Path(__file__).with_name('comparison56.json')
GROUPS = {'baseline56': FULL, 'follow56a': FULL, 'follow56b': FULL,
          'follow56c': TURN, 'follow56d': FULL, 'ground56b': GROUND, 'ground56d': GROUND}
REGRESSIONS = {'blockedOld56': ['blocked_return'], 'blockedNew56': ['blocked_return'],
               'extra56b': ['weak_track', 'vertical'],
               'winds56d': ['weak_track', 'vertical', 'blocked_return']}
MODULES = ('app/avoidance_motion.py app/flight_dynamics.py app/horizon_scan.py '
           'app/local_guidance.py app/vertical_guidance.py app/flight_input.py '
           'app/integrated_session.py sitl/faults55.py sitl/physics55.py '
           'sitl/sensor_dropout.py sitl/ulog_timeline.py').split()


def require(condition, message):
    if not condition:
        raise ValueError(message)


def digest(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def read(path):
    return json.loads(path.read_text(encoding='utf-8'))


def subset(row, keys):
    return {key: row[key] for key in keys.split() if key in row}


def compact(root, ids, binary):
    paths = sorted(root.glob('case-*/record.json'))
    require({p.parent.name for p in paths} == {f'case-{i:03d}' for i in ids},
            f'Unexpected or missing trials in {root}')
    result = []
    for path in paths:
        raw = read(path)
        case = raw['case']
        i = case['id']
        require(case == CASES[i] and path.parent.name == f'case-{i:03d}'
                and raw['px4_sha256'] == binary, f'Fixture mismatch in {path}')
        work = path.parent/'trial'
        logs = list(work.glob('log/*/*.ulg'))
        if logs:
            require(len(logs) == 1 and digest(logs[0]) == raw['ulog_sha256'], f'Bad ULog {i}')
        row = dict(id=i, seed=case['seed'], **subset(raw, 'outcome ulog_sha256 last_phase problem'))
        if i in GROUND:
            row.update(subset(raw.get('response', {}),
                              'group fault release validation takeoff disarm_reason'))
        else:
            require(digest(work/'scenario.json') == raw['scenario.json_sha256'], f'Bad scenario {i}')
            cfg = read(work/'scenario.json')
            require(cfg['experiment'] == case and cfg['px4_sha256'] == binary
                    and cfg['desired_m'] == 55 and cfg['minimum_m'] == 12
                    and cfg['weak_track'] and not cfg['blocked_return'] and cfg['release_check']
                    and cfg['sim_speed'] == 4 and cfg['wind'] == case['wind']
                    and cfg['survey_seconds'] == case['survey_s']
                    and cfg['vertical_test'] == case['vertical'], f'Unexpected settings {i}')
            row.update(subset(raw, 'interruptions minimum_m sortie.jsonl_sha256'))
            row.update(subset(raw.get('range', {}), 'mae_m max_abs_error_m samples'))
            row.update(subset(raw.get('observation', {}),
                              'follow_s supported_s speed_shortfall_s tolerance_m'))
            row.update(subset(raw.get('obstacle', {}),
                              'minimum_horizontal_m padded_horizontal_m matched_course_requests'))
            row.update(subset(raw.get('airspeed', {}), 'min_mps max_mps'))
            row.update(subset(raw.get('timing', {}),
                              'max_request_interval_ms max_pose_age_ms max_scan_skew_ms'))
        result.append(row)
    return result


def campaign(path, binary):
    rows = []
    for r in read(path/'report.json')['attempt_records']:
        require(r['px4_sha256'] == binary and r['sim_speed'] == 4 and r['repetition'] == 1,
                f'Unexpected configuration in {path}')
        row = subset(r, 'mode wind outcome last_phase ulog_sha256 recovery error problem '
                        'interrupted_tracks_reacquired vertical_actions')
        row.update(subset(r.get('tracking') or {}, 'mae_m'))
        row.update(subset(r.get('lateral_avoidance') or {},
                          'minimum_horizontal_m padded_horizontal_m matched_course_requests'))
        rows.append(row)
    return rows


def collect(root):
    binary = read(root/'baseline56/case-046/record.json')['px4_sha256']
    trials = {name: compact(root/name, ids, binary) for name, ids in GROUPS.items()}
    for name in REGRESSIONS:
        trials[name] = campaign(root/name, binary)
    modules = {}
    for version in 'abcd':
        source = root/f'trial56{version}'
        modules[version] = {m: digest(source/m) for m in MODULES}
    return dict(px4_sha256=binary, modules=modules, trials=trials)


def valid_hash(value):
    return isinstance(value, str) and bool(re.fullmatch('[0-9a-f]{64}', value))


def check_flight(row):
    require(row['last_phase'] == LAND and row['interruptions'] > 0
            and row['samples'] > 0 and 0 <= row['mae_m'] <= row['max_abs_error_m'] < math.inf
            and row['matched_course_requests'] > 0
            and row['minimum_horizontal_m'] > row['padded_horizontal_m'] > 0
            and 9.1 <= row['min_mps'] <= row['max_mps'] <= 20
            and 0 < row['max_request_interval_ms'] <= 250
            and row['tolerance_m'] == 5 and 0 < row['follow_s'] <= CASES[row['id']]['survey_s']
            and min(row['supported_s'], row['speed_shortfall_s']) >= 0
            and row['supported_s'] + row['speed_shortfall_s'] <= row['follow_s'] + .00011,
            f'Incomplete passing evidence for {row["id"]}')


def checked(data):
    trials = data['trials']
    require(valid_hash(data['px4_sha256']) and set(trials) == set(GROUPS) | set(REGRESSIONS),
            'Missing or unexpected runs')
    require(set(data['modules']) == set('abcd') and
            all(set(snapshot) == set(MODULES) and all(map(valid_hash, snapshot.values()))
                for snapshot in data['modules'].values()), 'Invalid source fingerprint')
    seen = set()
    for name, rows in trials.items():
        for r in rows:
            key = r['ulog_sha256']
            require(valid_hash(key) and key not in seen, f'Missing or repeated ULog in {name}')
            seen.add(key)
            require(r['outcome'] in ('PASS', 'FAIL', 'INCOMPLETE'), 'Unknown outcome')
        if name in GROUPS:
            require(sorted(r['id'] for r in rows) == sorted(GROUPS[name]), f'Wrong case set {name}')
            for r in rows:
                require(r['seed'] == CASES[r['id']]['seed'], 'Case seed changed')
                if r['outcome'] != 'PASS':
                    continue
                require('problem' not in r, 'Unexpected failure detail')
                if r['id'] in GROUND:
                    require(r['validation'] == 'PASS' and r['takeoff'] is False
                            and r['release'] in ('WITHHELD', 'NOT_REQUESTED'), 'Ground release')
                else:
                    check_flight(r)
        else:
            expected = [(mode, wind) for mode in REGRESSIONS[name] for wind in WINDS]
            require(sorted((r['mode'], r['wind']) for r in rows) == sorted(expected), 'Wind matrix')
            for r in rows:
                if r['outcome'] != 'PASS':
                    continue
                require(r['last_phase'] == LAND, 'No landing confirmation')
                if r['mode'] == 'blocked_return':
                    recover = r['recovery']
                    require(recover['reason'] == 'No local route during survey'
                            and recover['no_guidance_after_rejection'] is True
                            and 0 <= recover['first_active_send_to_return_s'] < recover['scheduled_limit_s']
                            and 0 <= recover['return_confirmation_s'] < math.inf, 'Unverified return')
                else:
                    require(r['interrupted_tracks_reacquired'] == 3 and r['matched_course_requests'] > 0
                            and r['minimum_horizontal_m'] > r['padded_horizontal_m'], 'Missed recovery')
                    if r['mode'] == 'vertical':
                        require(set(r['vertical_actions']) == {'CLIMB', 'DESCEND'}, 'Vertical actions')
    return trials


def metrics(rows):
    if not rows:
        return None
    def total(key):
        return round(math.fsum(r[key] for r in rows), 4)
    errors = [r['mae_m'] for r in rows]
    return dict(mean_flight_mae_m=round(statistics.mean(errors), 4),
                median_flight_mae_m=round(statistics.median(errors), 4),
                follow_s=total('follow_s'), supported_s=total('supported_s'),
                supported_percent=round(100*total('supported_s')/total('follow_s'), 2),
                speed_shortfall_s=total('speed_shortfall_s'),
                minimum_obstacle_m=min(r['minimum_horizontal_m'] for r in rows),
                minimum_calibrated_mps=min(r['min_mps'] for r in rows),
                maximum_interval_ms=max(r['max_request_interval_ms'] for r in rows),
                interruptions=sum(r['interruptions'] for r in rows))


def paired(left, right):
    def passing(rows):
        return {r['id']: r for r in rows if r['outcome'] == 'PASS'}
    a, b = passing(left), passing(right)
    common = sorted(a.keys() & b.keys())
    return dict(ids=common, improved=sum(a[i]['mae_m'] > b[i]['mae_m'] for i in common),
                unchanged=sum(a[i]['mae_m'] == b[i]['mae_m'] for i in common),
                before=metrics([a[i] for i in common]), after=metrics([b[i] for i in common]))


def summarize(data):
    trials = checked(data)
    report = {}
    for name, rows in trials.items():
        passed = [r for r in rows if r['outcome'] == 'PASS']
        record = dict(attempted=len(rows), passed=len(passed))
        if name in GROUPS:
            record['failed'] = sorted(r['id'] for r in rows if r['outcome'] != 'PASS')
            if GROUPS[name] != GROUND:
                record['passing_metrics'] = metrics(passed)
                record['prior_incompletes_passed'] = sum(r['id'] in INCOMPLETE for r in passed)
        if GROUPS.get(name) != GROUND:
            record['landed'] = sum(r.get('last_phase') == LAND for r in rows)
        report[name] = record
    report['paired'] = paired(trials['baseline56'], trials['follow56d'])
    report['prior_revision'] = paired(trials['baseline56'], trials['follow56b'])
    report['turn_experiment'] = paired(trials['follow56b'], trials['follow56c'])
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, help='Rebuild from the named trial folders')
    parser.add_argument('--check-source', action='store_true', help='Require the published controller revision')
    parser.add_argument('--ids', action='store_true', help='Print the 38 case numbers and exit')
    args = parser.parse_args()
    if args.ids:
        print(*sorted(FULL))
        return
    data = collect(args.root) if args.root else read(ARCHIVE)
    summary = summarize(data)
    if args.check_source:
        base = Path(__file__).resolve().parents[1]
        require(data['modules']['d'] == {m: digest(base/m) for m in MODULES},
                'Controller or audit modules have changed since the experiment')
    if args.root:
        result = dict(summary=summary, **data)
    else:
        require(summary == data['summary'], 'Summary mismatch')
        result = summary
    print(json.dumps(result, indent=2, sort_keys=True, allow_nan=False))


if __name__ == '__main__':
    main()
