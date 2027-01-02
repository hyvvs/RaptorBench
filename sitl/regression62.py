"""Run the standard 45 PX4 SIH flights in five independently audited batches.

Each batch keeps the original mission, landing and speed checks. Compress only
ULogs, after both audits, and verify the decompressed bytes before removing
the raw copy. Resume completed batches without launching them a second time.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
import campaign
import speed_audit
from campaign62 import AIR_FILES, BUILD, CASES, check, decompressed, digest, read

BATCH = 9
# SHA-256 of the full 6.1 regression/campaign.json, including the final newline.
MANIFEST = '57f6f2ea750a08de14c5b6ddb5298a83f793cc8765e36c100965dcc61a665905'


def encode(data):
    return (json.dumps(data, indent=2, allow_nan=False)+'\n').encode()


def save(path, data):
    """Atomically publish a complete file. Never replace a different result."""
    raw = encode(data)
    if path.exists():
        check(path.read_bytes() == raw, f'Existing file differs: {path}')
        return
    staging = path.with_suffix(path.suffix+'.tmp')
    staging.write_bytes(raw)
    staging.replace(path)


def manifest():
    cases = [dict(version='5.5', repetition=c['repetition'], mode=c['mode'], wind=c['wind'],
                  pose_wait_s=.05, home_filter=True, view_compensation=True,
                  retain_point_extents=True, px4_sha256=BUILD, flare_time=.3, flare_height=.6,
                  flare_pitch=4., sim_speed=c['sim_speed'], speed_weight=.4, slowdown_intervals=0)
             for c in CASES.values() if c['group'] == 'regression']
    check(len(cases) == 45 and hashlib.sha256(encode(cases)).hexdigest() == MANIFEST,
          'Changed regression manifest')
    return cases


def pack(folder, expected):
    """Finish an interrupted compression or check an already packed log."""
    raw = list(folder.glob('trial*/log/*/*.ulg'))
    packed = list(folder.glob('trial*/log/*/*.ulg.zst'))
    if expected is None:
        check(not raw and not packed, f'Unrecorded ULog in {folder}')
        return
    check(len(raw) <= 1 and len(packed) <= 1 and (raw or packed), f'Non-unique log in {folder}')
    dest = raw[0].with_suffix('.ulg.zst') if raw else packed[0]
    check(not packed or packed == [dest], f'Conflicting log paths in {folder}')
    if raw:
        check(digest(raw[0]) == expected, f'Changed PX4 log in {folder}')
    candidate = dest if packed else dest.with_suffix('.zst.tmp')
    if not packed:
        with candidate.open('wb') as stream:
            subprocess.run(['zstd', '-q', '-4', '-c', '--', str(raw[0])], stdout=stream, check=True)
    with decompressed(candidate) as stream:
        check(hashlib.file_digest(stream, 'sha256').hexdigest() == expected,
              f'Compressed log mismatch in {folder}')
    if not packed:
        candidate.replace(dest)
    if raw:
        raw[0].unlink()


def audit(stage, cases):
    report = campaign.collect(stage, cases)
    check(all(r['outcome'] != 'MISSING' for r in report['attempt_records']),
          f'Unfinished launch in {stage}. Keep its files for review.')
    campaign.verify_archive(stage, cases, report)
    save(stage/'report.json', report)
    speed = speed_audit.audit(stage)
    # aggregate() returns rounded coordinates. Recover the exact inputs to
    # aggregate() from the original reader while the audited logs still exist.
    records = []
    for i, record in enumerate(report['attempt_records'], 1):
        row = dict(record)
        if row['outcome'] == 'PASS':
            trial, = (stage/f'case-{i:02d}').glob('trial*')
            row.pop('landing')
            row['flight'] = campaign.read(trial, require_precision=True)
        records.append(row)
    check(campaign.aggregate(records) == report, 'Batch landing audit changed')
    return dict(records=records, speed=speed)


def publish_batch(base, offset, batch, cases):
    """Move local slots 1–9 to their original numbers, including every failure."""
    stage = base/'.batches'/f'{offset+1:02d}'
    records = batch['records']
    speed = batch['speed']
    check(len(records) == len(cases) == len(speed['cases']) == BATCH and
          campaign.aggregate(records) == read(stage/'report.json'), 'Incomplete or changed batch')
    for i, (record, case, sample) in enumerate(zip(records, cases, speed['cases'], strict=True), 1):
        src, dest = stage/f'case-{i:02d}', base/f'case-{offset+i:02d}'
        check(src.is_dir() != dest.is_dir(), f'Unexpected trial layout {offset+i}')
        folder = src if src.is_dir() else dest
        run = read(folder/'run.json')
        check(all(run[k] == record[k] == v for k, v in case.items()) and
              run['exit_code'] == record['exit_code'] and sample['case'] == i and
              all(sample[k] == record.get(k) for k in ('wind','mode','outcome','ulog_sha256')),
              f'Changed case or speed record {offset+i}')
        pack(folder, record.get('ulog_sha256'))
        if folder == src:
            src.rename(dest)


def combine(batches):
    records, samples = [], []
    first = batches[0]['speed']
    for batch in batches:
        speed = batch['speed']
        check(speed['scope'] == first['scope'] and speed['limits_mps'] == [9.1, 20.] and
              speed['samples'] == sum(r.get('count', 0) for r in speed['cases']) and
              speed['all_in_bounds'] == all(r.get('below') == r.get('above') == 0
                                            for r in speed['cases']), 'Changed speed summary')
        for sample in speed['cases']:
            samples.append(dict(sample, case=len(samples)+1))
        records.extend(batch['records'])
    check(len(records) == len(samples) == 45, 'Incomplete campaign')
    report = campaign.aggregate(records)
    speed = dict(scope=first['scope'], limits_mps=first['limits_mps'],
                 samples=sum(r.get('count', 0) for r in samples),
                 all_in_bounds=all(b['speed']['all_in_bounds'] for b in batches), cases=samples)
    return report, speed


def run(out, build, instance=18, resume=False):
    check(0 <= instance <= 100-BATCH, 'Choose nine available SIH instances')
    check(digest(build/'bin/px4') == BUILD, 'Different PX4 build')
    check(shutil.which('zstd'), 'Install zstd before starting the regression')
    cases = manifest()
    base = out/'regression'
    if not resume:
        check(not (out/'speed.json').exists(), 'Existing speed results')
        base.mkdir(parents=True)
        (base/'.batches').mkdir()
    else:
        check((base/'.batches').is_dir() and (base/'campaign.json').is_file(),
              'Missing regression checkpoint')
    save(base/'campaign.json', cases)
    save(base/'.batches'/'source.json', {p: digest(HERE.parent/p) for p in AIR_FILES})
    batches = []
    for offset in range(0, len(cases), BATCH):
        group = cases[offset:offset+BATCH]
        stage = base/'.batches'/f'{offset+1:02d}'
        checkpoint = stage/'checkpoint.json'
        print(f'Regression {offset+1}–{offset+BATCH}', flush=True)
        if not checkpoint.is_file():
            if not stage.exists():
                stage.mkdir()
                campaign.launch(build, stage, group, instance, jobs=BATCH)
            expected = {f'case-{i:02d}' for i in range(1, BATCH+1)}
            check({p.name for p in stage.glob('case-*')} == expected and
                  all((stage/name/'run.json').is_file() for name in expected),
                  f'Interrupted launch in {stage}. Preserve unfinished trials and review before resuming.')
            save(checkpoint, audit(stage, group))
        batch = read(checkpoint)
        publish_batch(base, offset, batch, group)
        batches.append(batch)
        print(f'Checked {offset+BATCH}/45 flights', flush=True)
    report, speed = combine(batches)
    save(base/'report.json', report)
    save(out/'speed.json', speed)
    return report, speed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path, help='Campaign directory containing the regression folder')
    parser.add_argument('--build', type=Path, required=True)
    parser.add_argument('--instance', type=int, default=18)
    parser.add_argument('--resume', action='store_true', help='Check existing batches and continue')
    args = parser.parse_args()
    report, speed = run(args.out.resolve(), args.build.resolve(), args.instance, args.resume)
    print(f"{report['mission_passes']}/45 mission passes, {speed['samples']} calibrated airspeed samples")
    return int(not report['all_passed'] or not speed['all_in_bounds'])


if __name__ == '__main__':
    sys.exit(main())
