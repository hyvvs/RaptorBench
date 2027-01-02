"""Verify three sets of ten direct PX4 crossings and compare each slot to 6.1."""
import argparse
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
import campaign62 as main
from campaign62 import check, digest, read
import paths60
import trials61 as previous
from trials61 import IDS, SCHEDULE, TRIALS, counts, crossing, index, logset, verified

REPEATS = HERE / 'crossings62.json'
PATHS = HERE / 'paths62.json'
SOURCE = main.AIR_FILES + ['sitl/crossing59.py', 'sitl/turn_room59.py']
FAILED_61 = ['cross1/1004', 'cross2/1008']


def sources(root):
    return {f: digest(root / f) for f in SOURCE}


def collect(root, source=None):
    snapshot = source or root.parent / 'trial62'
    data = dict(px4=main.BUILD, modules=sources(snapshot), crossings={})
    for batch, ids in TRIALS.items():
        path = root / batch
        check({p.name for p in path.glob('case-*')} == {f'case-{i}' for i in ids},
              f'Wrong schedule in {batch}')
        data['crossings'][batch] = [crossing(path / f'case-{i}', i, True) for i in ids]
    return data


def summarize(data):
    historical = main.prior_logs(main.baseline())
    historical.update(r['ulog_sha256'] for group in (main.prior.baseline(), main.prior.focused())
                      for r in group.values())
    check(logset(data).isdisjoint(historical), 'Reused 6.1 or historical ULog')
    hashes = data['modules']
    check(set(hashes) == set(SOURCE) and all(map(main.prior.valid_hash, hashes.values())),
          'Missing crossing source fingerprints')
    ref = read(previous.REPEATS)
    check(hashes['sitl/crossing59.py'] == ref['modules']['sitl/crossing59.py'],
          'Changed crossing fixture')
    # Validate exactly the previous schedule, uncertainty, logs and grading rules.
    core = {k: hashes[k] for k in previous.SOURCE}
    summary = previous.summarize(dict(data, modules=core))
    old, new = index(ref), index(data)
    before = {k for k, r in old.items() if verified(r)}
    after = {k for k, r in new.items() if verified(r)}
    check(len(before) == 28 and old.keys() == new.keys()
          and sorted(old.keys()-before) == FAILED_61, 'Unexpected crossing reference')
    summary['vs61'] = dict(prior_verified=len(before), prior_failed=len(old)-len(before),
                           gained=sorted(after-before), lost=sorted(before-after),
                           still_failing=sorted(new.keys()-before-after))
    for name in ('wind', 'side'):
        values = sorted({c[name] for c in SCHEDULE.values()})
        summary['by_'+name] = {
            str(v): {label: counts([r for r in rows.values() if r['case'][name] == v])
                     for label, rows in [('before', old), ('after', new)]}
            for v in values}
    return summary


def audit(file=REPEATS, check_source=False):
    data = read(file)
    check(data['summary'] == summarize(data), 'Inconsistent crossing summary')
    if check_source:
        check(data['modules'] == sources(HERE.parent), 'Different crossing source')
    return data


def joint(folder, data, check_source=False):
    """Check that the 900 cases and 30 crossings are distinct on the same controller."""
    check(data['summary'] == summarize(data), 'Inconsistent crossing summary')
    if check_source:
        check(data['modules'] == sources(HERE.parent), 'Different crossing source')
    summary = main.verify(folder, check_source)
    flight = read(folder / 'summary.json')['modules']['flight']
    check(all(data['modules'][k] == v for k, v in flight.items()), 'Different flight sources')
    logs = logset(data)
    check(all(r['ulog_sha256'] not in logs for r in main.load_rows(folder)), 'ULog used in both studies')
    return dict(campaign=summary['attempts'], crossings=len(logs), unique_logs=summary['logs']+len(logs),
                missing_campaign_logs=summary['missing_logs'])


def cli():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, help='Local directory containing cross1, cross2 and cross3')
    parser.add_argument('--source', type=Path, help='Flight source, defaults to a sibling named trial62')
    parser.add_argument('--archive', type=Path, default=REPEATS, help='Saved crossing file')
    parser.add_argument('--check-source', action='store_true')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--paths', action='store_true', help='Extract or verify clipped position samples')
    mode.add_argument('--joint', action='store_true', help='Check disjoint logs and matching flight sources')
    parser.add_argument('--records', type=Path, default=main.DEFAULT, help='Campaign archive for --joint')
    parser.add_argument('--tracks', type=Path, default=PATHS, help='Position archive for --paths')
    args = parser.parse_args()
    if args.source and (not args.root or args.paths):
        parser.error('Only use --source with --root to collect the crossing records')
    if args.joint and args.root:
        parser.error('Use --joint on the archived results')
    if args.root and not args.paths:
        data = collect(args.root, args.source)
        if args.check_source:
            check(data['modules'] == sources(HERE.parent), 'Different crossing source')
        data['summary'] = summarize(data)
        result = data
    elif args.joint:
        result = joint(args.records, read(args.archive), args.check_source)
    else:
        data = audit(args.archive, args.check_source)
        if args.paths and args.root:
            tracks = paths60.collect(args.root, data)
            print(json.dumps(tracks, allow_nan=False, sort_keys=True, separators=(',', ':')))
            return
        elif args.paths:
            tracks = paths60.verify(data, read(args.tracks))
            shifts = paths60.flown(data, tracks)
            result = dict(recordings=sum(bool(p) for p in tracks.values()),
                          complete=sum(bool(p and p[-1][0] == paths60.LIFE) for p in tracks.values()),
                          verified=len(shifts), min_shift_m=min(shifts, default=None),
                          max_shift_m=max(shifts, default=None))
        else:
            result = data['summary']
    print(json.dumps(result, allow_nan=False, indent=2, sort_keys=True))


if __name__ == '__main__':
    cli()
