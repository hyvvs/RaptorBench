"""Verify the PX4 6.2 campaign against the 900 original case IDs and 6.1 outcomes."""
import argparse
from contextlib import contextmanager
import hashlib
import json
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
import campaign61 as previous
from campaign61 import (BUILD, CASES, FIELDS, GROUND, check, digest,
                        load_rows, paired, prior, read)
import trials61
import development61

DEFAULT = HERE / 'records62'
REFERENCES = {
    'records61/summary.json': 'a790415d980bc30b29f9cff6294e9e12fb8656c5cbab546ff997749093c89fa9',
    'crossings61.json': '2132ef250555347a8300b575da449b506067959dcc9cf3509a835320d1154152',
    'development61.json': '841a9940049cb7b136114578f58f74079ecd5364340f755eea0b9bd0addc3756',
    'interrupted61.json': '734997fea410e0149d8c44b5d851e20ecff8a2f76410680861e25eb002f3b2fe',
}
FAILED_61 = [207, 301, 319, 365, 390, 650, 738, 744, 773, 809, 830, 883]
# Launch checks and the telemetry clock participate in both ground and flight runs.
LAUNCH = ['app/area_readback.py', 'app/field_area.py', 'app/hand_launch.py',
          'app/launch_event.py', 'app/runway_plan.py']
GROUND_FILES = previous.GROUND_FILES + LAUNCH + [
    'app/field_plan.py', 'app/px4_bridge.py', 'app/runway_link.py', 'app/runway_session.py',
]
AIR_FILES = previous.AIR_FILES + LAUNCH + [
    'app/approach_watch.py', 'app/diversion.py', 'app/identity_guard.py', 'app/observation60.py',
    'app/survey_pace.py', 'sitl/glide_feedback.py', 'sitl/scene55.py', 'sitl/tiles55.py',
    'sitl/vision55.py',
]
SOURCES = {'ground': GROUND_FILES, 'flight': AIR_FILES}


@contextmanager
def decompressed(path):
    """Provide one original byte stream for the unchanged SHA-256 check."""
    with subprocess.Popen(['zstd', '-qdc', '--', str(path)], stdout=subprocess.PIPE) as proc:
        with proc.stdout as stream:
            yield stream
        check(proc.wait() == 0, f'Cannot decompress {path}')


class TrialPath(type(Path())):
    """Read-only adapter for the collector's raw log and trace digest checks."""

    def glob(self, pattern, **options):
        yield from super().glob(pattern, **options)
        if pattern == 'log/*/*.ulg':
            # If both copies exist, the existing single-log check rejects them.
            yield from super().glob(pattern + '.zst', **options)

    def __truediv__(self, name):
        path = super().__truediv__(name)
        if name in ('sortie.jsonl', 'trace.json', 'views.json'):
            packed = super().__truediv__(name + '.zst')
            if packed.is_file():
                check(not path.exists(), f'Duplicate trial evidence {path}')
                return packed
        return path

    def open(self, mode='r', *args, **kwargs):
        if mode == 'rb' and self.suffix == '.zst':
            return decompressed(self)
        return super().open(mode, *args, **kwargs)


def collect(root, partial=False):
    return previous.collect(TrialPath(root), partial)


def fingerprint(source, ground):
    roots = {'flight': source, 'ground': ground}
    return {k: {p: digest(roots[k] / p) for p in paths} for k, paths in SOURCES.items()}


def baseline():
    check(all(digest(HERE / p) == v for p, v in REFERENCES.items()), 'Changed 6.1 reference')
    s = previous.verify()
    check(s['px4_sha256'] == BUILD and s['logs'] == s['attempts'] == 900
          and s['passed'] == 888 and s['failed'] == FAILED_61, 'Different 6.1 campaign or PX4 build')
    return {r['id']: r for r in load_rows(previous.DEFAULT)}


def prior_logs(old):
    """Exclude the 1,184 completed records and 14 interrupted log IDs from 6.1."""
    logs = {r['ulog_sha256'] for r in old.values()}
    logs.update(trials61.logset(read(trials61.REPEATS)))
    logs.update(development61.logset(read(development61.FILE)))
    interrupted = read(HERE / 'interrupted61.json')
    development61.check_interruption(interrupted, logs)
    logs.update(r['partial_ulog_sha256'] for r in interrupted['interrupted'].values()
                if r['partial_ulog_sha256'] is not None)
    check(len(logs) == 1198 and all(map(prior.valid_hash, logs)), 'Missing 6.1 logs')
    return logs


def comparison(summary, rows, old):
    """Extend the checked 6.1 report, retaining all original flight grades."""
    forbidden = prior_logs(old)
    check(all(r['ulog_sha256'] not in forbidden for r in rows), 'Reused 6.1 ULog')
    summary['vs61'] = paired(old, rows)
    for name, group in [('by_group', lambda r: r['group']),
                        ('regression_by_wind', lambda r: r['wind'] if r['group']=='regression' else None),
                        ('by_wind_kind', prior.wind_profile)]:
        for key, item in summary[name].items():
            item['vs61'] = paired(old, [r for r in rows if group(r) == key])
    failed = FAILED_61
    done = {r['id']: r for r in rows if r['id'] in failed}
    summary['prior_failures'] = dict(
        scheduled=len(failed), attempts=len(done), passed=len(summary['vs61']['gained']),
        still_failing=[i for i, r in done.items() if r['outcome'] == 'FAIL'],
        pending=[i for i in failed if i not in done],
        cases=[dict(id=i, prior_problem=old[i]['problem'], outcome=r['outcome'],
                    problem=r['problem'], landed=r['landed']) for i, r in done.items()])
    return summary


def summarize(rows, partial=False):
    # Keep the older disjointness checks, full landing vectors and original limits.
    return comparison(previous.summarize(rows, partial), rows, baseline())


def table(rows, old):
    # Use the same paired measurements and label the reference version explicitly.
    head, sep, body = previous.table(rows, old).partition(b'\n')
    check(head.count(b',prior_60,') == 1, 'Unexpected reference column')
    return head.replace(b',prior_60,', b',prior_61,') + sep + body


def assets(rows, sources):
    check(set(sources) == set(SOURCES) and all(
        set(sources[k]) == set(paths) and all(map(prior.valid_hash, sources[k].values()))
        for k, paths in SOURCES.items()), 'Missing or invalid source hashes')
    # Use the same grading pipeline and the same four compact evidence batches.
    shared = {k: {p: sources[k][p] for p in paths} for k, paths in previous.SOURCES.items()}
    summary, files = previous.assets(rows, shared)
    old = baseline()
    comparison(summary, rows, old)
    del files['summary.json'], files['results61.csv']
    files['results62.csv'] = table(rows, old)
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
