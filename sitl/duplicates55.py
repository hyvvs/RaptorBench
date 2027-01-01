"""Inspect retained ULogs for failed 5.5 ground tests without rescoring them.

Compare adjacent rows in recorded order over the whole log, including outside
the validator's time windows. An identical repeat requires equal values in every
parsed field. NaNs compare equal only at matching positions. This diagnostic
cannot establish why a timestamp repeated or prove an otherwise complete log.
"""
import argparse
from contextlib import redirect_stdout
import hashlib
import io
import json
from pathlib import Path
import sys

import numpy as np

from startup_health import STREAMS
from sweep55 import GROUND, manifest


TOPICS = ('vehicle_status', 'vehicle_land_detected', 'vehicle_local_position_groundtruth', *STREAMS)
COUNTS = ('same_timestamp', 'identical', 'conflicting', 'reversed')


def timestamps(data):
    """Count adjacent repeats and clock reversals without sorting or dropping rows."""
    columns = {name: np.asarray(values) for name, values in data.items()}
    t = columns['timestamp']
    if (t.ndim != 1 or t.dtype.kind not in 'iu' or
            any(v.ndim == 0 or len(v) != len(t) for v in columns.values())):
        raise ValueError('Malformed timestamp or topic columns')
    # Compare directly because subtracting two unsigned timestamps can wrap.
    equal = np.flatnonzero(t[1:] == t[:-1]) + 1
    reversed_at = np.flatnonzero(t[1:] < t[:-1]) + 1
    identical = 0
    examples = []
    for i in equal:
        changed = sorted(name for name, v in columns.items()
                         if not np.array_equal(v[i-1], v[i], equal_nan=True))
        if not changed:
            identical += 1
        if len(examples) < 8:
            examples.append(dict(index=int(i), timestamp_us=int(t[i]), changed_fields=changed))
    return dict(rows=len(t), fields=len(columns), same_timestamp=len(equal),
                identical=identical, conflicting=len(equal)-identical, reversed=len(reversed_at),
                repeat_examples=examples,
                reversal_examples=[dict(index=int(i), previous_us=int(t[i-1]), timestamp_us=int(t[i]))
                                   for i in reversed_at[:8]])


def inspect(log):
    """Summarize ground check topics, instance zero, and retain missing evidence as null."""
    data = {}
    for dataset in log.data_list:
        if dataset.name not in TOPICS or dataset.multi_id != 0:
            continue
        if dataset.name in data:
            raise ValueError(f'Ambiguous instance zero for {dataset.name}')
        data[dataset.name] = dataset.data
    topics = {name: timestamps(data[name]) for name in TOPICS if name in data}
    status = data.get('vehicle_status', {})
    states = np.asarray(status.get('arming_state', []))
    transitions = None
    if states.size:
        transitions = [dict(timestamp_us=int(status['timestamp'][i]),
                            previous=int(states[i-1]), current=int(states[i]))
                       for i in np.flatnonzero(states[1:] != states[:-1]) + 1]

    def observed(topic, field, reduce):
        values = data.get(topic, {}).get(field)
        return bool(reduce(values)) if values is not None and len(values) else None

    return dict(topics=topics, missing_topics=[name for name in TOPICS if name not in topics],
                dropout_count=len(log.dropouts), file_corruption=bool(log.file_corruption),
                initial_arming_state=int(states[0]) if states.size else None,
                last_arming_state=int(states[-1]) if states.size else None,
                arming_transitions=transitions,
                takeoff_time_nonzero=observed('vehicle_status', 'takeoff_time', np.any),
                failsafe_reported=observed('vehicle_status', 'failsafe', np.any),
                all_landed_samples=observed('vehicle_land_detected', 'landed', np.all))


def read_log(raw):
    from pyulog import ULog
    # Parse precisely the bytes that were hashed. Keep any parser warnings out of JSON.
    with redirect_stdout(sys.stderr):
        return ULog(io.BytesIO(raw), message_name_filter_list=list(TOPICS))


def audit(expanded):
    """Read only finished failure records. Report unavailable logs explicitly."""
    if not expanded.is_dir():
        raise ValueError('Expected an expanded campaign directory')
    failures = []
    pending = []
    for case in manifest():
        if case['group'] not in GROUND:
            continue
        folder = expanded / f"case-{case['id']:03d}"
        path = folder / 'record.json'
        if not path.is_file():
            pending.append(case['id'])
            continue
        record = json.loads(path.read_text())
        if record['case'] != case or record['outcome'] not in ('PASS', 'FAIL'):
            raise ValueError(f'Unexpected ground record in {folder.name}')
        if record['outcome'] != 'FAIL':
            continue
        expected = record.get('ulog_sha256')
        row = dict(id=case['id'], group=case['group'], original_outcome='FAIL',
                   problem=record.get('problem'), px4_sha256=record.get('px4_sha256'),
                   ulog_sha256=expected, hash_verified=False)
        failures.append(row)
        paths = list((folder / 'trial').glob('log/*/*.ulg'))
        if len(paths) != 1:
            row['unavailable'] = f'Expected one retained ULog, found {len(paths)}'
            continue
        try:
            raw = paths[0].read_bytes()
            if hashlib.sha256(raw).hexdigest() != expected:
                row['unavailable'] = 'Missing or mismatched ULog SHA-256'
                continue
            row['hash_verified'] = True
            row.update(inspect(read_log(raw)))
        except Exception as exc:
            # Keep examining the other failures even if this ULog is unreadable.
            row['unavailable'] = f'{type(exc).__name__}: {exc}'
    totals = {key: sum(topic[key] for row in failures for topic in row.get('topics', {}).values())
              for key in COUNTS}
    return dict(scope='Failed ground trials only. Full logs, adjacent rows, instance 0. No rescoring.',
                monitored_topics=list(TOPICS),
                missing_record_ids=pending, failed_records=len(failures),
                inspected=sum('topics' in row for row in failures),
                totals=totals, cases=failures)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('expanded', type=Path)
    report = audit(parser.parse_args().expanded)
    print(json.dumps(report, indent=2, allow_nan=False))
    return int(report['inspected'] != report['failed_records'] or bool(report['missing_record_ids']))


if __name__ == '__main__':
    sys.exit(main())
