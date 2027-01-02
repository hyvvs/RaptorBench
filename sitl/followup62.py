"""Keep supplementary PX4 trials distinct from development and the two scored studies."""
import argparse
import difflib
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import campaign62 as main
import development62 as dev
import trials62 as direct
from campaign62 import check, digest, read

FILE = HERE/'followup62.json'
REPEATS = {'clearance': 3, 'reserve': 5, 'rollout': 5}
MODULE = 'app/local_guidance.py'
MARKER = '00da496fd3a0826184c63071adf73cd84c24b7423eb8e1f02e21dabd470a7b5b'
CASES = [532, 533, 773]
PATCH = HERE.parent/'px4'/'landing-marker62.patch'


def evidence(work, row):
    root = main.TrialPath(work)
    log, = root.glob('log/*/*.ulg')
    check(digest(log)==row['ulog_sha256'], 'Different PX4 evidence')
    expected = row.get('trace') or row.get('trace_sha256')
    check(digest(root/'sortie.jsonl')==expected, 'Different control trace')


def navigator(folder):
    from pyulog import ULog
    import failures62
    rows = []
    dev.prior.folders(folder, CASES)
    for i in CASES:
        case = folder/f'case-{i:03d}'
        raw = read(case/'record.json')
        manifest = read(case/'case.json')
        check(raw['px4_sha256']==manifest['px4_sha256']==MARKER and
              raw['case']==manifest['case']==main.CASES[i], 'Wrong marker trial')
        work = case/'trial'
        physics = work/'physics.json'
        row = main.prior.score.flat(main.CASES[i], raw, physics=read(physics) if physics.exists() else None)
        entry = {k: row[k] for k in dev.prior.CORE + dev.prior.METRICS}
        evidence(work, entry)
        with failures62.streams(work) as trial:
            log, = trial.glob('log/*/*.ulg')
            ulog = ULog(str(log), message_name_filter_list=['position_setpoint_triplet','mission_result'])
            d = ulog.get_dataset('position_setpoint_triplet').data
            t = [int(v) for v in d['timestamp']]
            entry['setpoints_us'] = t
            entry['next_type'] = [int(v) for v in d['next.type']]
            entry['current_type'] = [int(v) for v in d['current.type']]
            m = ulog.get_dataset('mission_result').data
            entry['mission'] = [[int(stamp),int(seq),int(reached)] for stamp,seq,reached in
                                zip(m['timestamp'],m['seq_current'],m['seq_reached'],strict=True)
                                if seq in (2,3)]
            entry['conflicts'] = failures62.triplets(log)
        rows.append(entry)
    return dict(binary=MARKER, patch=digest(PATCH), cases=rows)


def collect(root):
    original = direct.audit(check_source=True)
    data = dict(px4=main.BUILD, base=original['modules'][MODULE], variants={})
    for name, count in REPEATS.items():
        folder = root/name
        sources = direct.sources(folder)
        check({p for p, sha in sources.items() if sha!=original['modules'][p]}=={MODULE},
              'Unexpected source changes')
        diff = difflib.unified_diff((HERE.parent/MODULE).read_text().splitlines(True),
                                    (folder/MODULE).read_text().splitlines(True),
                                    'a/'+MODULE, 'b/'+MODULE)
        rows = []
        check({p.name for p in folder.glob('repeat*') if p.is_dir()} ==
              {f'repeat{i+1}' for i in range(count)}, 'Different number of trials')
        for n in range(count):
            trial = folder/f'repeat{n+1}'
            dev.prior.folders(trial, [1004])
            path = trial/'case-1004'
            row = direct.crossing(path, 1004, False)
            evidence(path/'trial', row)
            rows.append(row)
        data['variants'][name] = dict(patch=''.join(diff), sha256=sources[MODULE], flights=rows)
    data['marker'] = navigator(root/'marker'/'expanded')
    data['summary'] = verify(data)
    return data


def check_transition(row):
    """The repeated mission index must have no redundant setpoint in these three trials."""
    times = row['setpoints_us']
    seq = row['mission']
    check([event[1:] for event in seq]==[[2, -1], [2, -1], [3, 2]], 'Different mission transition')
    climb, marker, approach = (event[0] for event in seq)
    check(climb in times and climb<marker<approach and marker not in times and
          approach in times and times.index(approach)==times.index(climb)+1 and
          row['next_type'][times.index(approach)]==4 and
          times.index(approach)<row['current_type'].index(4), 'Unexpected marker or approach')


def verify(data, joint=False):
    study = direct.audit()
    check(data['base']==study['modules'][MODULE] and data['px4']==main.BUILD
          and data['variants'].keys()==REPEATS.keys(), 'Unexpected experiment')
    logs, result = [], {}
    for name, n in REPEATS.items():
        item = data['variants'][name]
        rows = item['flights']
        check(len(rows)==n and main.prior.valid_hash(item['sha256']) and
              item['sha256']!=data['base'] and item['patch'].startswith('--- a/'+MODULE+'\n+++ b/'+MODULE+'\n'),
              'Invalid comparison')
        for r in rows:
            dev.prior.check_crossing(r, 1004)
            logs.append(r['ulog_sha256'])
        result[name] = direct.counts(rows)
    marker = data['marker']
    check(marker['binary']==MARKER!=main.BUILD and marker['patch']==digest(PATCH), 'Different PX4 patch')
    dev.prior.check_rows(marker['cases'], CASES)
    for row in marker['cases']:
        logs.append(row['ulog_sha256'])
        times = row['setpoints_us']
        check(len(times)==len(row['next_type'])==len(row['current_type']) and times, 'Missing setpoints')
        if row['outcome']=='PASS':
            check(not row['conflicts'] and all(a<b for a,b in zip(times,times[1:]))
                  and 4 in row['next_type'] and 4 in row['current_type'], 'Missing landing transition')
            check_transition(row)
    result['marker'] = dev.prior.counts(marker['cases'])
    excluded = direct.logset(study) | dev.logset(read(dev.FILE)) | main.prior_logs(main.baseline())
    if joint:
        main.verify()
        excluded.update(r['ulog_sha256'] for r in main.load_rows(main.DEFAULT))
    check(len(logs)==len(set(logs)) and all(map(main.prior.valid_hash, logs))
          and set(logs).isdisjoint(excluded), 'Reused PX4 log')
    return result


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    mode = cli.add_mutually_exclusive_group()
    mode.add_argument('--root', type=Path, help='Directory containing each experiment')
    mode.add_argument('--joint', action='store_true', help='Also reject any scored campaign logs')
    args = cli.parse_args()
    if args.root:
        result = collect(args.root)
    else:
        data = read(FILE)
        result = verify(data, args.joint)
        check(result==data['summary'], 'Different follow-up results')
    print(json.dumps(result, indent=1, allow_nan=False, sort_keys=True))
