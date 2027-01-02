"""Verify the PX4 6.1 campaign against the 900 original case IDs and 6.0 outcomes."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
import campaign60 as previous
from campaign60 import (BUILD, CASES, FIELDS, GROUND, check, collect, digest,
                        load_rows, paired, prior, read)
import trials60

DEFAULT = HERE / 'records61'
REFERENCES = {
    'records60/summary.json': 'ef08610de3f086f6be4a9a7adde2d0fb5c104c0a8991a51900f1ef3f7ba39bd2',
    'crossings60.json': '879c02ca73ac7925033b1541ef7efe1e4892349d2d58e8190523565e595a2b60',
    'development60.json': '85addd95e59caff65ebd4212ce2207b02517104d554759e0b0177ea62cbd548a',
}
GROUND_FILES = previous.GROUND_FILES + ['app/area_guard.py']
AIR_FILES = previous.AIR_FILES + ['app/area_guard.py', 'app/steady61.py', 'sitl/wind_report.py']
SOURCES = {'ground': GROUND_FILES, 'flight': AIR_FILES}


def fingerprint(source, ground):
    roots = {'flight': source, 'ground': ground}
    return {k: {p: digest(roots[k] / p) for p in paths} for k, paths in SOURCES.items()}


def baseline():
    check(all(digest(HERE / p) == v for p, v in REFERENCES.items()), 'Changed 6.0 reference')
    s = previous.verify()
    check(s['px4_sha256'] == BUILD and s['logs'] == s['attempts'] == 900
          and s['passed'] == 890, 'Different 6.0 campaign or PX4 build')
    return {r['id']: r for r in load_rows(previous.DEFAULT)}


def prior_logs(old):
    """Reserve every 6.0 ULog, including the 99 development and 30 crossing runs."""
    logs = {r['ulog_sha256'] for r in old.values()}
    for path in (trials60.DEVELOPMENT, trials60.REPEATS):
        logs.update(trials60.logset(read(path)))
    check(len(logs) == 1029 and all(map(prior.valid_hash, logs)), 'Missing 6.0 logs')
    return logs


def comparison(summary, rows, old):
    """Extend the checked 6.0 report, retaining all original flight grades."""
    forbidden = prior_logs(old)
    check(all(r['ulog_sha256'] not in forbidden for r in rows), 'Reused 6.0 ULog')
    summary['vs60'] = paired(old, rows)
    for name, group in [('by_group', lambda r: r['group']),
                        ('regression_by_wind', lambda r: r['wind'] if r['group']=='regression' else None),
                        ('by_wind_kind', prior.wind_profile)]:
        for key, item in summary[name].items():
            item['vs60'] = paired(old, [r for r in rows if group(r) == key])
    failed = [i for i in old if old[i]['outcome'] == 'FAIL']
    done = {r['id']: r for r in rows if r['id'] in failed}
    summary['prior_failures'] = dict(
        scheduled=len(failed), attempts=len(done), passed=len(summary['vs60']['gained']),
        still_failing=[i for i, r in done.items() if r['outcome'] == 'FAIL'],
        pending=[i for i in failed if i not in done],
        cases=[dict(id=i, prior_problem=old[i]['problem'], outcome=r['outcome'],
                    problem=r['problem'], landed=r['landed']) for i, r in done.items()])
    return summary


def summarize(rows, partial=False):
    # This still checks the 5.5, 5.8 and 5.9 logs, plan, limits and landing vectors.
    return comparison(previous.summarize(rows, partial), rows, baseline())


def table(rows, old):
    # The upstream CSV takes an arbitrary baseline but hard-codes its column label.
    head, sep, body = previous.table(rows, old).partition(b'\n')
    check(head.count(b',prior_59,') == 1, 'Unexpected reference column')
    return head.replace(b',prior_59,', b',prior_60,') + sep + body


def assets(rows, sources):
    check(set(sources) == set(SOURCES) and all(
        set(sources[k]) == set(paths) and all(map(prior.valid_hash, sources[k].values()))
        for k, paths in SOURCES.items()), 'Missing or invalid source hashes')
    # Use the same grading pipeline and the same four compact evidence batches.
    shared = {k: {p: sources[k][p] for p in paths} for k, paths in previous.SOURCES.items()}
    summary, files = previous.assets(rows, shared)
    old = baseline()
    comparison(summary, rows, old)
    del files['summary.json'], files['results60.csv']
    files['results61.csv'] = table(rows, old)
    metadata = dict(summary=summary, modules=sources, references=REFERENCES,
                    files={k: hashlib.sha256(v).hexdigest() for k, v in files.items()})
    files['summary.json'] = (json.dumps(metadata, allow_nan=False, sort_keys=True, indent=2)+'\n').encode()
    return summary, files


def verify(folder=DEFAULT, check_source=False):
    hashes = read(folder / 'summary.json')['modules']
    summary, files = assets(load_rows(folder), hashes)
    check(all((folder / k).read_bytes() == v for k, v in files.items()), 'Archive or summary mismatch')
    if check_source:
        check(hashes == fingerprint(HERE.parent, HERE.parent), 'Changed flight or ground module')
    return summary


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    mode = cli.add_mutually_exclusive_group()
    mode.add_argument('--root', type=Path, help='Simulator output with regression, speed.json, expanded')
    mode.add_argument('--archive', type=Path, help='Previously exported campaign')
    cli.add_argument('--partial', action='store_true', help='Collect only complete records')
    cli.add_argument('--export', type=Path, help='New directory for a complete archive')
    cli.add_argument('--source', type=Path, help='Frozen flight source used for the run')
    cli.add_argument('--ground-source', type=Path, help='Separate ground snapshot if used')
    cli.add_argument('--check-source', action='store_true', help='Compare source hashes to this checkout')
    args = cli.parse_args()
    if args.export:
        if not args.root or not args.source or args.partial:
            cli.error('Export requires --root and --source with a complete campaign')
        hashes = fingerprint(args.source, args.ground_source or args.source)
        if args.check_source:
            check(hashes == fingerprint(HERE.parent, HERE.parent), 'Source mismatch')
        summary, files = assets(collect(args.root), hashes)
        args.export.mkdir()
        for name, data in files.items():
            (args.export / name).write_bytes(data)
        check(verify(args.export, args.check_source) == summary, 'Archive failed verification')
    elif args.source or args.ground_source or (args.partial and not args.root):
        cli.error('Source paths require --export. Partial checks require --root.')
    elif args.root:
        if args.check_source:
            cli.error('Use --export and --source when checking a new run against the checkout')
        summary = summarize(collect(args.root, args.partial), args.partial)
    else:
        summary = verify(args.archive or DEFAULT, args.check_source)
    print(json.dumps(summary, allow_nan=False, indent=2, sort_keys=True))


if __name__ == '__main__':
    main()
