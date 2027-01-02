"""Audit an independent three-batch study of the longer turn preference."""
import argparse
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import campaign62 as main
import trials62 as direct
import arrival62 as travel
import followup62 as extra
from campaign62 import check, read

FILE = HERE/'rollout62.json'
PATCH = HERE/'rollout62.patch'


def collect(root, batch, source):
    ids = direct.TRIALS[batch]
    extra.dev.prior.folders(root/batch, ids)
    modules = direct.sources(source)
    rows, tracks, turns = [], {}, {}
    for i in ids:
        path = root/batch/f'case-{i}'
        r = direct.crossing(path, i, True)
        rows.append(r)
        key = r['ulog_sha256']
        tracks[key] = direct.paths60.extract(root, batch, r)
        turns[key] = travel.commands(path/'trial', r)
    return dict(batch=batch, modules=modules, rows=rows, tracks=tracks, continued=turns)


def assemble(root):
    study = dict(px4=main.BUILD, crossings={}, tracks={}, continued={})
    for batch in direct.TRIALS:
        part = read(root/(batch+'.json'))
        check(batch==part['batch'], 'Wrong batch')
        check(study.setdefault('modules', part['modules'])==part['modules'], 'Changed controller')
        study['crossings'][batch] = part['rows']
        for k in ('tracks','continued'):
            study[k].update(part[k])
    study['summary'] = summarize(study)
    return study


def summarize(study, joint=False):
    base = direct.audit()
    pilots = read(extra.FILE)
    extra.verify(pilots, joint)
    variant = pilots['variants']['rollout']
    expected = dict(base['modules'])
    expected[extra.MODULE] = variant['sha256']
    check(study['modules']==expected and PATCH.read_text()==variant['patch'],
          'Unexpected controller or patch')
    recorded = direct.logset(base) | extra.dev.logset(read(extra.dev.FILE))
    recorded.update(row['ulog_sha256'] for v in pilots['variants'].values() for row in v['flights'])
    recorded.update(r['ulog_sha256'] for r in pilots['marker']['cases'])
    if joint:
        recorded.update(r['ulog_sha256'] for r in main.load_rows(main.DEFAULT))
    check(direct.logset(study).isdisjoint(recorded), 'Reused PX4 evidence')
    result = direct.summarize(study)
    tracks = direct.paths60.verify(study, study['tracks'])
    result.update(travel.validate(study, study['continued']))
    result['complete'] = sum(bool(pts and pts[-1][0]==direct.paths60.LIFE) for pts in tracks.values())
    before = {k for k, r in direct.index(base).items() if direct.verified(r)}
    after = {k for k, r in direct.index(study).items() if direct.verified(r)}
    result['vs62'] = dict(gained=sorted(after-before), lost=sorted(before-after),
                          still_failing=sorted(direct.index(base).keys()-before-after))
    return result


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--root', type=Path, help='Confirmation directory')
    cli.add_argument('--batch', choices=direct.TRIALS, help='Extract one batch from raw flight evidence')
    cli.add_argument('--source', type=Path, help='Controller snapshot for this batch')
    cli.add_argument('--joint', action='store_true', help='Check disjointness with all scheduled cases')
    args = cli.parse_args()
    if args.batch:
        if not args.root or args.joint:
            cli.error('Choose a root directory and omit --joint for extraction')
        source = args.source or args.root.parent/'extension62'/'rollout'
        out = collect(args.root, args.batch, source)
    elif args.root:
        if args.joint or args.source:
            cli.error('Omit --joint and --source when combining batches')
        out = assemble(args.root)
    else:
        study = read(FILE)
        out = summarize(study, args.joint)
        check(study['summary']==out, 'Different supplementary summary')
    print(json.dumps(out, sort_keys=True, separators=(',', ':'), allow_nan=False))
