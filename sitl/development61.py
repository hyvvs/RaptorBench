"""Verify the development attempts separately from the 900 cases and 30 crossings.

Collection reads the retained JSON measurements, manifests and source snapshots.
It does not decompress or re-interpret binary logs. Log hashes come from the
original scoring records. A flight with a partial trajectory stays unverified.
"""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import campaign61 as main
from campaign61 import BUILD, check, digest, read
import trials60
import trials61

FILE = HERE / 'development61.json'
PILOTS = {k: (trials60.IDS if k in 'abm' else [1002, 1004, 1006, 1007, 1008, 1010]
              if k in 'cd' else [1002, 1004, 1008]) for k in 'abcdefghijklm'}
PROBES = {'probe61': [20, 66, 69, 91, 686, 738, 769, 797, 848, 873],
          'probe61b': [66, 686, 738]}
GROUND = [i for i, c in main.CASES.items() if c['group'] in main.GROUND]
MODULES = {k: ['app/local_guidance.py', 'app/avoidance_motion.py'] for k in PILOTS}
MODULES.update({k: main.AIR_FILES for k in PROBES}, preflight61=main.GROUND_FILES)
CORE = 'id group seed outcome phase problem ulog_sha256 trace_sha256'.split()
METRICS = ('scenario wind min_post_m min_separation_m range_mae_m contact_m stop_m '
           'min_air_mps max_air_mps speed_samples max_speed_gap_ms max_command_gap_ms').split()


def sources(root):
    paths = {k: root / ('variant61'+k) for k in PILOTS}
    paths.update({k: root / k for k in PROBES}, preflight61=root / 'preflight_source61')
    return {k: {p: digest(paths[k] / p) for p in paths_for_run}
            for k, paths_for_run in MODULES.items()}


def folders(path, ids):
    check({d.name for d in path.glob('case-*')} == {f'case-{i:03d}' for i in ids},
          f'Missing or extra attempts in {path.name}')


def expanded(path, ids):
    """Keep the original flight or ground grade, including launch check failures."""
    folders(path, ids)
    rows = []
    for i in ids:
        folder = path / f'case-{i:03d}'
        r = read(folder / 'record.json')
        c = main.CASES[i]
        manifest = read(folder / 'case.json')
        check(r['case'] == manifest['case'] == c and r['px4_sha256'] == manifest['px4_sha256'] == BUILD,
              f'Different test settings for {i}')
        replay = folder / 'trial' / 'physics.json'
        row = main.prior.score.flat(c, r, physics=read(replay) if replay.exists() else None)
        fields = ['planned_fault', 'verified_fault'] if i in GROUND else METRICS
        rows.append({k: row[k] for k in CORE + fields})
    return rows


def regression20(path):
    """The one-case speed audit numbers its only row 1. Match the original settings."""
    folder = path / 'regression'
    config, = read(folder / 'campaign.json')
    report = read(folder / 'report.json')
    record, = report['attempt_records']
    speed = read(path / 'speed.json')
    measured, = speed['cases']
    case = main.CASES[20]
    check(report['attempts'] == 1 and config['px4_sha256'] == BUILD and
          all(record[k] == v for k, v in config.items()) and
          all(config[k] == case[k] for k in ('mode', 'repetition', 'wind', 'sim_speed')) and
          speed['limits_mps'] == [9.1, 20.] and measured['case'] == 1 and
          all(measured[k] == record[k] for k in ('ulog_sha256', 'outcome', 'wind', 'mode')),
          'Incorrect one-case campaign or speed record')
    row = main.prior.score.flat(case, record, measured)
    result, = (folder / 'case-01').glob('trial*/result.json')
    audit = read(result)
    check(audit['ulog_sha256'] == row['ulog_sha256'] and
          all(audit['scenario'].get(k) == v for k, v in main.prior.expected(case).items()),
          'Unexpected case 20 evidence')
    return {k: row[k] for k in CORE + METRICS}, config, speed


def collect(root):
    data = dict(px4=BUILD, modules=sources(root), crossings={}, probes={},
                preflight=expanded(root / 'preflight61/expanded', GROUND))
    for k, ids in PILOTS.items():
        path = root / ('pilot61'+k)
        folders(path, ids)
        data['crossings'][k] = [trials60.crossing(path / f'case-{i}', i, False) for i in ids]
    for k, ids in PROBES.items():
        data['probes'][k] = expanded(root / k / 'expanded', [i for i in ids if i > 45])
    first, data['config20'], data['speed20'] = regression20(root / 'probe61')
    data['probes']['probe61'].insert(0, first)
    data['summary'] = summarize(data)
    return data


def logset(data):
    rows = [r for key in ('crossings', 'probes') for group in data[key].values() for r in group]
    logs = [r['ulog_sha256'] for r in rows + data['preflight']]
    check(len(logs) == len(set(logs)) == 254 and all(map(main.prior.valid_hash, logs)),
          'Missing or repeated development log')
    return set(logs)


def check_crossing(r, i):
    check(r['case'] == trials60.SCHEDULE[i] and r['uncertainty_m'] == 1. and r['aligned'] is False
          and r['mission'] in ('PASS', 'FAIL') and (r['mission']=='FAIL') == bool(r['problem'])
          and main.prior.valid_hash(r['trace']) and bool(r['review']) != bool(r['audit_error']),
          'Changed pilot record')
    f, d = r['fixture'], r['review']
    check(abs(f['straight_s']*f['ground_speed']-43.) < 1.e-5 and
          abs(math.hypot(*f['velocity'])-4.) < 1.e-6, 'Changed crossing geometry')
    if d:
        check(d['fixture'] == f and 0 <= d['closest_s'] <= trials60.cross.LIFE and
              0 <= d['motion_veto_scans'] <= d['observed'] and
              0 <= d['matched_requests'] <= d['observed'] and d['minimum_m'] >= 0 and
              (d['follow_after_s'] is None or 0 <= d['follow_after_s'] <= trials60.cross.LIFE+3),
              'Invalid crossing review')
    if trials60.verified(r):
        check(r['phase'] == main.prior.review56.LAND and
              0 <= d['first_match_s'] <= d['closest_s'], 'Missing PX4 turn or landing')


def check_rows(rows, ids):
    for r, i in zip(rows, ids, strict=True):
        c = main.CASES[i]
        check(r['id'] == i and r['group'] == c['group'] and r['seed'] == c['seed'] and
              r['outcome'] in ('PASS', 'FAIL') and (r['outcome']=='FAIL') == bool(r['problem']) and
              (main.prior.valid_hash(r['trace_sha256']) or i == 20 and r['trace_sha256'] is None),
              f'Changed development record {i}')
        if i in GROUND:
            check(r['planned_fault'] and ((r['outcome']=='PASS') == (r['verified_fault']==r['planned_fault'])),
                  'Unverified fault response')
        elif r['outcome'] == 'PASS':
            check(r['phase'] == main.prior.review56.LAND and r['wind'] == c['wind'] and
                  r['min_post_m'] > 4 and r['min_separation_m'] > 12 and r['contact_m'] <= 10
                  and (i == 20 or r['stop_m'] <= 10) and 0 < r['max_command_gap_ms'] < 250 and
                  r['speed_samples'] >= 10 and 0 < r['max_speed_gap_ms'] <= 350 and
                  9.1 <= r['min_air_mps'] <= r['max_air_mps'] <= 20, 'Missing flight evidence')


def counts(rows):
    return dict(attempts=len(rows), passed=sum(r['outcome']=='PASS' for r in rows),
                failed=[r['id'] for r in rows if r['outcome']=='FAIL'])


def summarize(data):
    old = main.baseline()
    logs = logset(data)
    used = main.prior_logs(old) | main.previous.prior_logs(main.previous.baseline())
    used.update(r['ulog_sha256'] for d in (main.prior.baseline(), main.prior.focused()) for r in d.values())
    check(logs.isdisjoint(used) and data['px4'] == BUILD, 'Older log or wrong PX4')
    mods = data['modules']
    check(set(mods) == set(MODULES) and all(set(mods[k]) == set(fields)
          and all(map(main.prior.valid_hash, mods[k].values())) for k, fields in MODULES.items()),
          'Missing source hashes')
    cross, probes, ground = data['crossings'], data['probes'], data['preflight']
    check(set(cross) == set(PILOTS) and set(probes) == set(PROBES) and
          [i for i in old if old[i]['outcome']=='FAIL'] == PROBES['probe61'], 'Changed development schedule')
    all_crossings = []
    for key, ids in PILOTS.items():
        for r, i in zip(cross[key], ids, strict=True):
            check_crossing(r, i)
            all_crossings.append(r)
    for k, ids in PROBES.items():
        check_rows(probes[k], ids)
    check_rows(ground, GROUND)
    r = probes['probe61'][0]
    cfg = data['config20']
    speed, = data['speed20']['cases']
    check(all(cfg[k] == main.CASES[20][k] for k in ('wind', 'mode', 'repetition', 'sim_speed'))
          and cfg['px4_sha256'] == BUILD and speed['case'] == 1 and
          speed['mode'] == r['scenario'] == cfg['mode'] and speed['wind'] == cfg['wind']
          and speed['outcome'] == r['outcome'] and speed['ulog_sha256'] == r['ulog_sha256']
          and data['speed20']['all_in_bounds'] and data['speed20']['limits_mps'] == [9.1, 20.]
          and speed['below'] == speed['above'] == 0
          and data['speed20']['samples'] == speed['count'] == r['speed_samples']
          and speed['max_gap_ms'] == r['max_speed_gap_ms'] and speed['min_mps'] == r['min_air_mps']
          and speed['max_mps'] == r['max_air_mps'], 'Changed case 20 speed evidence')
    return dict(logs=len(logs), batches={k: trials60.counts(v) for k, v in cross.items()},
                pilots=trials60.counts(all_crossings),
                issues=dict(Counter(r['problem'] or r['audit_error'] or 'Unverified review'
                                    for r in all_crossings if not trials60.verified(r))),
                probes={k: counts(v) for k, v in probes.items()}, preflight=counts(ground),
                by_group={k: counts([r for r in ground if r['group']==k]) for k in main.GROUND})


def audit(path=FILE):
    data = read(path)
    check(summarize(data) == data['summary'], 'Development summary mismatch')
    return data


def check_interruption(report, logs):
    """Keep aborted processes separate from completed and assessed flights."""
    check(report['assessed_after_restart'] == [55,56,58,60,62], 'Unexpected resumed assessments')
    expected = {f'expanded/case-{i:03d}': i for i in
                [63,66,68,70,611,612,613,615,616,617,618,619,620,624]}
    expected['cross3/case-1010'] = 1010
    aborted = report['interrupted']
    check({k: r['case'] for k, r in aborted.items()} == expected, 'Missing interrupted attempt')
    partial = set()
    for row in aborted.values():
        sha = row['partial_ulog_sha256']
        check(row['last_phase'] != 'LANDED AND DISARMED', 'Completed attempt was excluded')
        if sha is not None:
            check(main.prior.valid_hash(sha) and sha not in logs and sha not in partial,
                  'Interrupted log reused')
            partial.add(sha)
    check(len(partial) == 14, 'Missing interrupted log identifiers')
    return len(aborted)


def joint(folder=main.DEFAULT, repeats=trials61.REPEATS, path=FILE):
    logs = logset(audit(path))
    data = trials61.audit(repeats)
    result = trials61.joint(folder, data)
    check(logs.isdisjoint(trials61.logset(data)) and
          all(r['ulog_sha256'] not in logs for r in main.load_rows(folder)), 'Development flight reused')
    ids = logs | trials61.logset(data) | {r['ulog_sha256'] for r in main.load_rows(folder)}
    interrupted = check_interruption(read(HERE / 'interrupted61.json'), ids)
    return dict(result, development_logs=len(logs), total_unique_logs=result['unique_logs']+len(logs),
                interrupted=interrupted)


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    source = cli.add_mutually_exclusive_group()
    source.add_argument('--root', type=Path, help='Rebuild from the development work directory')
    source.add_argument('--joint', action='store_true', help='Check disjoint logs across all 6.1 studies')
    args = cli.parse_args()
    output = collect(args.root) if args.root else joint() if args.joint else audit()['summary']
    print(json.dumps(output, allow_nan=False, sort_keys=True, indent=1))
