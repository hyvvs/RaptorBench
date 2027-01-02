"""Audit 6.2 failed case identifiers, command rejections and PX4 landing transitions."""
import argparse
from contextlib import contextmanager
import json
from pathlib import Path
import re
import shutil
import sys
import tempfile

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import campaign62 as main
from campaign62 import check, digest, read
import post60

FILE = HERE/'failures62.json'


@contextmanager
def streams(work):
    """Expand only one trial at a time. Never modify the source directory."""
    with tempfile.TemporaryDirectory() as name:
        target = Path(name)
        for pattern in ('log/*/*.ulg', 'lateral.json', 'sortie.jsonl', 'scenario.json'):
            for path in [*work.glob(pattern), *work.glob(pattern+'.zst')]:
                dest = target / path.relative_to(work)
                packed = path.suffix == '.zst'
                if packed:
                    dest = dest.with_suffix('')
                dest.parent.mkdir(parents=True, exist_ok=True)
                check(not dest.exists(), 'Ambiguous evidence')
                if packed:
                    with main.decompressed(path) as src, dest.open('wb') as dst:
                        shutil.copyfileobj(src, dst)
                else:
                    dest.symlink_to(path.resolve())
        yield target


def triplets(path):
    import numpy as np
    from pyulog import ULog
    log = ULog(str(path), message_name_filter_list=['position_setpoint_triplet', 'mission_result'])
    data = log.get_dataset('position_setpoint_triplet').data
    mission = log.get_dataset('mission_result').data
    pairs = []
    for i in np.flatnonzero(np.diff(data['timestamp']) == 0):
        at = int(data['timestamp'][i])
        names = sorted(k for k, v in data.items() if not np.array_equal(v[i], v[i+1], equal_nan=True))
        if not names:
            continue
        seq = [[int(mission['seq_current'][j]), int(mission['seq_reached'][j])]
               for j in np.flatnonzero(mission['timestamp'] == at)]
        pairs.append(dict(time_us=at, changed=names, current_alt_m=[
            float(v) if np.isfinite(v) else None for v in data['current.alt'][i:i+2]],
            mission_sequence=seq))
    return pairs


def review(row, work):
    result = dict(ulog_sha256=row['ulog_sha256'], problem=row['problem'], landed=row['landed'])
    console = work.parent/'console.log'
    if console.is_file():
        age = re.search(r'Age (\d+) ns, limit (\d+) ns\.', console.read_text())
        if age:
            result.update(receipt_age_ns=int(age[1]), limit_ns=int(age[2]), console_sha256=digest(console))
    with streams(work) as trial:
        logs = list(trial.glob('log/*/*.ulg'))
        if row['ulog_sha256']:
            check(len(logs)==1 and digest(logs[0])==row['ulog_sha256'], 'Different PX4 log')
        if logs and 'Conflicting position_setpoint_triplet timestamp' in row['problem']:
            result['triplets'] = triplets(logs[0])
        trace = trial/'sortie.jsonl'
        if trace.is_file():
            check(digest(trace)==row['trace_sha256'], 'Different command stream')
            with trace.open() as stream:
                rows = list(map(json.loads, stream))
            result['rejected'] = [[r['monotonic_s'], r['rejected']] for r in rows if r.get('rejected')]
            if 'visual loss' in row['problem']:
                transitions = []
                for item in rows:
                    if 'vision' in item and (not transitions or item['vision']!=transitions[-1][1]):
                        transitions.append([item['monotonic_s'],item['vision']])
                result['vision_changes'] = transitions
            if 'Airspeed ' in row['problem'] and 'outside the approved' in row['problem']:
                result['last_requests'] = [dict(t=r['sent_s'], requested_mps=r['command']['eas'],
                                                measured_mps=r['pose']['eas'], state=r['command']['state'])
                                           for r in rows if r.get('sent_s') is not None
                                           and r.get('command') and r.get('pose')][-20:]
        if (logs and trace.is_file() and (trial/'lateral.json').is_file()
                and 'monotonic_s' in read(trial/'lateral.json')):
            try:
                result['post'] = post60.post(trial, row)
            except (ValueError, KeyError) as err:
                result['post_unavailable'] = str(err)
    return result


def collect(root, rows):
    records = {}
    for row in rows:
        if row['outcome']=='FAIL':
            i = row['id']
            if row['group']=='regression':
                work, = (root/'regression'/f'case-{i:02d}').glob('trial*')
            else:
                work = root/'expanded'/f'case-{i:03d}'/'trial'
            check(work.is_dir(), 'Missing failed trial')
            records[str(i)] = review(row, work)
    verify(rows, records)
    return records


def verify(rows, records):
    failed = {str(r['id']): r for r in rows if r['outcome']=='FAIL'}
    check(set(records)==set(failed), 'Inconsistent failure list')
    for key, item in records.items():
        check(all(item[k]==failed[key][k] for k in ('ulog_sha256','problem','landed')),
              f'Different case {key}')
        if 'receipt_age_ns' in item:
            check(item['receipt_age_ns']>item['limit_ns']>0 and
                  main.prior.valid_hash(item['console_sha256']), 'Invalid deadline evidence')
        if 'Conflicting position_setpoint_triplet timestamp' in item['problem']:
            check(any(p['changed'] and f"at {p['time_us']} us" in item['problem']
                      for p in item['triplets']), 'No matching PX4 conflict')
    return dict(count=len(failed), failed=sorted(map(int, failed)))


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--root', type=Path, help='Run directory with all retained failed logs')
    cli.add_argument('--records', type=Path, default=main.DEFAULT)
    cli.add_argument('--archive', type=Path, default=FILE)
    args = cli.parse_args()
    main.verify(args.records)
    rows = main.load_rows(args.records)
    result = collect(args.root, rows) if args.root else verify(rows, read(args.archive))
    print(json.dumps(result, sort_keys=True, indent=1, allow_nan=False))
