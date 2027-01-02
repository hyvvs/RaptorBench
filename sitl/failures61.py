"""Preserve diagnostics behind each failed 6.1 grade without changing any score."""
import argparse
import json
from pathlib import Path
import re
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import campaign61 as main
import post60

FILE = HERE / 'failures61.json'


def changes(log, topic, key):
    d = log.get_dataset(topic).data
    v = d[key]
    return [[int(t), int(x)] for i, (t, x) in enumerate(zip(d['timestamp'], v, strict=True))
            if not i or x != v[i - 1]]


def review(path):
    from pyulog import ULog
    rec = main.read(path)
    work = path.parent / 'trial'
    log, = work.glob('log/*/*.ulg')
    main.check(main.digest(log) == rec['ulog_sha256'], 'Wrong PX4 log')
    out = dict(ulog_sha256=rec['ulog_sha256'], problem=rec['problem'],
               phase=rec.get('last_phase'))
    console = path.parent / 'console.log'
    age = re.search(r'Age (\d+) ns, limit (\d+) ns\.', console.read_text())
    if age:
        out.update(receipt_age_ns=int(age[1]), limit_ns=int(age[2]),
                   console_sha256=main.digest(console))
    trace = work / 'sortie.jsonl'
    if trace.exists():
        main.check(main.digest(trace) == rec['sortie.jsonl_sha256'], 'Wrong command stream')
        rows = [json.loads(line) for line in trace.read_text().splitlines()]
        out['rejected'] = [[r['monotonic_s'], r['rejected']] for r in rows if r.get('rejected')]
    if (work / 'lateral.json').is_file() and 'monotonic_s' in main.read(work / 'lateral.json'):
        try:
            out['post'] = post60.post(work, rec)
        except (ValueError, KeyError) as error:
            out['post_unavailable'] = str(error)
    if rec['case']['group'] == 'sensor':
        source = ULog(str(log), message_name_filter_list=['vehicle_status', 'vehicle_land_detected',
                                                          'vehicle_magnetometer'])
        out['injection'] = main.read(work / 'injection.json')
        out['arming_us'] = changes(source, 'vehicle_status', 'arming_state')
        out['failsafe_us'] = changes(source, 'vehicle_status', 'failsafe')
        out['landed_us'] = changes(source, 'vehicle_land_detected', 'landed')
        t = source.get_dataset('vehicle_magnetometer').data['timestamp']
        out['mag_gaps_us'] = [[int(a), int(b)] for a, b in zip(t, t[1:]) if int(b)-int(a)>350000]
    if rec['case']['id'] == 650:
        source = ULog(str(log), message_name_filter_list=['vehicle_local_position'])
        f = source.get_dataset('vehicle_local_position').data
        out['position_sample_us'] = [int(y) for t, y in zip(f['timestamp'], f['timestamp_sample'])
                                      if t == 280000]
    return out


def collect(root):
    return {str(i): review(p) for p in sorted((root / 'expanded').glob('case-*/record.json'))
            if (i := int(p.parent.name[5:])) and main.read(p)['outcome'] == 'FAIL'}


def verify(rows, data):
    failed = {str(r['id']): r for r in rows if r['outcome'] == 'FAIL'}
    main.check(set(data) == set(failed), 'Failure list mismatch')
    for key, info in data.items():
        row = failed[key]
        main.check(info['ulog_sha256'] == row['ulog_sha256'] and info['problem'] == row['problem'],
                   f'Wrong failure evidence for {key}')
        if 'receipt_age_ns' in info:
            main.check(info['receipt_age_ns'] > info['limit_ns'] == 350000000 and
                       main.prior.valid_hash(info['console_sha256']), 'Invalid deadline evidence')
    return len(failed)


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--root', type=Path, help='Full run directory with raw failed logs')
    args = cli.parse_args()
    if args.root:
        print(json.dumps(collect(args.root), sort_keys=True, indent=2, allow_nan=False))
    else:
        main.verify()
        print(verify(main.load_rows(main.DEFAULT), main.read(FILE)), 'failures matched')
