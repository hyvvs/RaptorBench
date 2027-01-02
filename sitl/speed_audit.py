"""Recheck the 5.4/5.5 SIH speed envelope between guidance requests using PX4 ULogs.

Run after campaign.py with the same directory. This separate diagnostic does
not override a mission failure. It uses the simulated 9.1–20 m/s limits only.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np


def samples(data, start, end):
    """Include every logged calibrated speed from survey confirmation to Return."""
    t = np.asarray(data['timestamp'], dtype=float)
    air = np.asarray(data['calibrated_airspeed_m_s'], dtype=float)
    source = np.asarray(data['airspeed_source'])
    if (t.ndim != 1 or t.shape != air.shape or source.shape != t.shape or not np.isfinite(t).all()
            or not math.isfinite(start) or not math.isfinite(end) or start >= end):
        raise ValueError('Invalid PX4 airspeed timeline')
    start, end = round(start * 1e6), round(end * 1e6)
    keep = (t >= start) & (t <= end)
    t, air = t[keep], air[keep]
    gaps = np.diff(np.r_[start, t, end])
    # Apply startup_health's existing 350 ms limit and source check to
    # this stream. Also disclose gaps above 1.5 nominal 100 ms periods.
    if (len(t) < 10 or np.any(np.diff(t) <= 0.) or gaps.max() > 350_000
            or not np.isfinite(air).all() or np.any(source[keep] != 1)):
        # Leave enough context after compaction to distinguish a publication
        # gap from an out-of-order reading, invalid value or source change.
        index=int(np.argmax(gaps))
        stamps=np.r_[start,t,end]
        raise ValueError('Missing, unordered or substituted PX4 airspeed samples. '
                         f'{len(t)} samples, maximum gap {gaps[index]:.0f} us '
                         f'from {stamps[index]:.0f} to {stamps[index+1]:.0f} us, '
                         f'{np.count_nonzero(np.diff(t)<=0.)} non-increasing, '
                         f'{np.count_nonzero(~np.isfinite(air))} non-finite, '
                         f'{np.count_nonzero(source[keep]!=1)} alternate source')
    return dict(count=len(air), max_gap_ms=float(gaps.max()) / 1000,
                gaps_over_150ms=int(np.sum(gaps > 150_000)),
                min_mps=round(float(air.min()), 5), max_mps=round(float(air.max()), 5),
                below=int(np.sum(air < 9.1)), above=int(np.sum(air > 20.)))


def inspect_case(folder, row):
    from pyulog import ULog
    path, = folder.glob('trial*/log/*/*.ulg')
    if hashlib.sha256(path.read_bytes()).hexdigest() != row['ulog_sha256']:
        raise ValueError('PX4 log differs from campaign record')
    with (path.parents[2] / 'sortie.jsonl').open() as stream:
        phases = [r for r in map(json.loads, stream) if 'phase' in r]
    def stamp(name):
        value, = (r['monotonic_s'] for r in phases if r['phase'] == name)
        return value
    log = ULog(str(path), message_name_filter_list=['airspeed_validated'])
    return samples(log.get_dataset('airspeed_validated').data,
                   stamp('SURVEY CONFIRMED'), stamp('RETURN REQUESTED'))


def audit(root):
    report = json.loads((root / 'report.json').read_text())
    records = report['attempt_records']
    if not records or len(records) != report['attempts']:
        raise ValueError('Incomplete manifest')
    results = []
    for i, row in enumerate(records, 1):
        if row.get('version') not in ('5.4','5.5'):
            raise ValueError('Expected SIH 5.4 or 5.5')
        case = dict(case=i, wind=row['wind'], mode=row['mode'], outcome=row['outcome'],
                    ulog_sha256=row.get('ulog_sha256'))
        if row['outcome'] != 'PASS':
            case['reason'] = 'Mission did not pass'
        else:
            try:
                case.update(inspect_case(root / f'case-{i:02d}', row))
            except (OSError, KeyError, ValueError) as exc:
                raise ValueError(f'Cannot verify case {i}: {exc}') from exc
        results.append(case)
    passed = all(r.get('below') == r.get('above') == 0 for r in results)
    return dict(scope='Simulated PX4 calibrated airspeed from survey confirmation through Return request.',
                limits_mps=[9.1, 20.], samples=sum(r.get('count', 0) for r in results),
                all_in_bounds=passed, cases=results)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    result = audit(parser.parse_args().directory)
    print(json.dumps(result, indent=2, allow_nan=False))
    sys.exit(0 if result['all_in_bounds'] else 1)
