"""Summarize survey timing evidence from one guidance.jsonl, without coordinates."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path


STREAMS = {'bridge', 'evidence', 'guidance', 'HEARTBEAT', 'SYS_STATUS',
           'EXTENDED_SYS_STATE', 'BATTERY_STATUS', 'GLOBAL_POSITION_INT',
           'ATTITUDE', 'VFR_HUD'}
BOOT = {'GLOBAL_POSITION_INT', 'ATTITUDE'}


def valid(x):
    return type(x) in (float, int) and math.isfinite(x) and x >= 0.


def summarize(events):
    """Count near-deadline reviews and reject discontinuities in the output log."""
    transmitted = missing = tight_count = active = 0
    tight = Counter()
    limits = Counter()
    stopped = False
    minimum = last = prior_sent = None
    peak = {}
    for i, row in enumerate(events, 1):
        if not isinstance(row, dict):
            raise ValueError(f'Invalid row {i}.')
        if 'watchdog_fault' in row:
            fault = row['watchdog_fault']
            if (not isinstance(fault, dict) or fault.get('state') != 'stop'
                    or not isinstance(fault.get('reason'), str) or not fault['reason']
                    or 'sent_s' in row or 'bridge' in row or 'seq' in row):
                raise ValueError(f'Invalid watchdog stop at row {i}.')
            stopped = True
        if not any(k in row for k in ('sent_s', 'bridge', 'seq')):
            continue
        if stopped:
            raise ValueError(f'Transmission after watchdog stop at row {i}.')
        seq, stamp = row.get('seq'), row.get('sent_s')
        if (type(seq) is not int or seq != transmitted+1 or not valid(stamp)
                or prior_sent is not None and stamp <= prior_sent
                or row.get('bridge') not in ('PRIMING', 'READY', 'ACTIVE')):
            raise ValueError(f'Invalid guidance sequence at row {i}.')
        transmitted += 1
        prior_sent = stamp
        active += row['bridge'] == 'ACTIVE'
        health = row.get('health')
        if health is None or isinstance(health, dict) and 'watchdog' not in health:
            missing += 1
            continue
        item = health.get('watchdog') if isinstance(health, dict) else None
        if not isinstance(item, dict):
            raise ValueError(f'Invalid watchdog report at row {i}.')
        stream = item.get('limiting')
        margin = item.get('margin_ms')
        near = item.get('tight')
        delay = item.get('extra_delay_ms')
        if (not isinstance(stream, str) or stream not in STREAMS or not valid(margin)
                or not isinstance(near, list) or not all(isinstance(s, str) and s in STREAMS for s in near)
                or len(set(near)) != len(near) or not isinstance(delay, dict) or set(delay) != BOOT
                or not all(valid(v) for v in delay.values())
                or item.get('state') != ('tight' if near else 'within')):
            raise ValueError(f'Invalid watchdog fields at row {i}.')
        limits[stream] += 1
        tight.update(near)
        tight_count += bool(near)
        minimum = min(minimum, margin) if minimum is not None else margin
        last = seq
        for key in BOOT:
            peak[key] = max(delay[key], peak.get(key, 0.))
    return dict(transmissions=transmitted, active=active, missing_reports=missing,
                last_reviewed_seq=last, watchdog_stop=stopped, tight_reviews=tight_count,
                tight_by_stream=dict(tight), limiting_by_stream=dict(limits),
                minimum_margin_ms=minimum, peak_extra_delay_ms=peak)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log', type=Path)
    args = parser.parse_args()
    with args.log.open(encoding='utf-8') as stream:
        result = summarize(map(json.loads, stream))
    print(json.dumps(result, indent=2, sort_keys=True, allow_nan=False))
