"""Archive complete 5.5 audit batches, or restore them to a new report directory.

These are audit inputs, not ULogs. The original 45 regression records and
their speed audit remain separate. Only finalized expansion cases qualify.
"""
import argparse
from collections import Counter
from itertools import groupby
import json
from pathlib import Path
import re

from results55 import check, flat, load
from sweep55 import digest, manifest, write
from vision55 import _picks


def blocks():
    for _, group in groupby(manifest()[45:], key=lambda row: row['group']):
        cases = list(group)
        for start in range(0, len(cases), 25):
            batch = cases[start:start+25]
            yield f"cases-{batch[0]['id']:03d}-{batch[-1]['id']:03d}.jsonl", batch


def packed(rows):
    return ''.join(json.dumps(r, allow_nan=False, sort_keys=True, separators=(',', ':'))+'\n'
                   for r in rows).encode('utf-8')


def image(case, report, view_hash=None):
    check(report['case_id'] == case['id'] and report['profile']['seed'] == case['seed']
          and report['views_sha256'] == view_hash and report['detector_passes_per_frame'] == 1
          and report['geometry'] == ('PX4 samples' if view_hash else 'synthetic path')
          and report['rendered'] + report['dropped'] == report['requested'],
          f"Invalid replay for {case['id']}")


def validate(case, entry):
    rec = entry['record']
    check(rec['case'] == case and rec['outcome'] in ('PASS', 'FAIL') and
          re.fullmatch('[a-f0-9]{64}', rec['px4_sha256']), f"Incorrect case {case['id']}")
    flat(case, rec, physics=entry.get('physics'))
    view_hash = rec.get('views.json_sha256') if case.get('camera') else None
    if view_hash:
        image(case, entry['replay'], view_hash)
        check(len(entry['samples']) == entry['replay']['requested'] <= 12, 'Invalid sample count')
        _picks(case['seed'], 12, entry['samples'])
    else:
        check(not {'samples', 'replay'}.intersection(entry), 'Unexpected replay')


def collect(case, expanded, views):
    key = f"case-{case['id']:03d}"
    folder = expanded/key
    if not (folder/'record.json').is_file():
        return None
    rec = load(folder/'record.json')
    entry = dict(record=rec)
    trial = folder/'trial'
    if (trial/'physics.json').is_file():
        entry['physics'] = load(trial/'physics.json')
    if case.get('camera') and rec.get('views.json_sha256'):
        replay = views/(key+'.json')
        if not replay.is_file():
            return None
        entry['replay'] = load(replay)
        raw = trial/'views.json'
        if raw.is_file():
            check(digest(raw) == rec['views.json_sha256'], 'Raw views changed')
            entry['samples'] = _picks(case['seed'], 12, load(raw))
        else:
            entry['samples'] = load(trial/'sampled_views.json')
    validate(case, entry)
    return entry


def preserve(path, rows):
    data = packed(rows)
    if path.exists():
        check(path.read_bytes() == data, 'Refusing to replace '+path.name)
        return
    temp = path.with_suffix('.tmp')
    temp.write_bytes(data)
    temp.replace(path)


def checkpoint(directory, expanded, views, scenes):
    directory.mkdir(exist_ok=True)
    ready = Counter()
    for name, batch in blocks():
        rows = [collect(c, expanded, views) for c in batch]
        if all(rows):
            preserve(directory/name, rows)
            ready.update(row['record']['outcome'] for row in rows)
    files = [scenes/f"case-{c['id']:03d}.json" for c in manifest() if c['group'] == 'camera']
    if all(p.is_file() for p in files):
        reports = list(map(load, files))
        for case, report in zip(manifest()[245:345], reports, strict=True):
            image(case, report)
        preserve(directory/'scenes.jsonl', reports)
    return ready


def read(directory, partial=False):
    """Verify all identifiers and the executable before writing any files."""
    rows, seen, binaries = [], set(), set()
    for name, batch in blocks():
        path = directory/name
        if partial and not path.is_file():
            continue
        entries = [json.loads(line) for line in path.read_text().splitlines()]
        for case, entry in zip(batch, entries, strict=True):
            validate(case, entry)
            rec = entry['record']
            binaries.add(rec['px4_sha256'])
            sha = rec.get('ulog_sha256')
            if sha:
                check(sha not in seen and re.fullmatch('[a-f0-9]{64}', sha), 'Invalid or repeated ULog')
                seen.add(sha)
            rows.append(entry)
    check(len(binaries) <= 1, 'Multiple PX4 binaries')
    scenes = [json.loads(s) for s in (directory/'scenes.jsonl').read_text().splitlines()]
    for case, report in zip(manifest()[245:345], scenes, strict=True):
        image(case, report)
    return rows, scenes


def restore(directory, output, partial=False):
    rows, scenes = read(directory, partial)
    output.mkdir()
    for name in ('expanded', 'views', 'scenes'):
        (output/name).mkdir()
    for entry in rows:
        rec = entry['record']
        key = f"case-{rec['case']['id']:03d}"
        folder = output/'expanded'/key
        trial = folder/'trial'
        trial.mkdir(parents=True)
        if 'physics' in entry:
            write(trial/'physics.json', entry['physics'])
        if 'replay' in entry:
            write(trial/'sampled_views.json', entry['samples'])
            write(output/'views'/(key+'.json'), entry['replay'])
        write(folder/'record.json', rec)
    for scene in scenes:
        write(output/'scenes'/f"case-{scene['case_id']:03d}.json", scene)
    return Counter(row['record']['outcome'] for row in rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    save = sub.add_parser('save', help='Add complete blocks without replacing earlier ones')
    for name in ('archive', 'expanded', 'views', 'scenes'):
        save.add_argument(name, type=Path)
    unpack = sub.add_parser('restore', help='Reconstruct report inputs in a new directory')
    unpack.add_argument('archive', type=Path)
    unpack.add_argument('output', type=Path)
    unpack.add_argument('--partial', action='store_true', help='Allow a checkpoint with missing blocks')
    args = parser.parse_args()
    if args.command == 'save':
        counts = checkpoint(args.archive, args.expanded, args.views, args.scenes)
    else:
        counts = restore(args.archive, args.output, args.partial)
    print(f"{sum(counts.values())}/855 expansion records, {counts['PASS']} passed, {counts['FAIL']} failed")


if __name__ == '__main__':
    main()
