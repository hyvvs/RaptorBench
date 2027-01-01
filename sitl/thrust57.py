"""Offline flight effort audit. The original 5.6 B run is pinned by default.

Use --independent only for a new expanded sweep with the original ULogs,
scenario records and active command traces. Never edits the mission scores.
"""
import argparse
from contextlib import redirect_stdout
import hashlib
import io
import json
import math
from pathlib import Path
import statistics

import numpy as np

if __package__:
    from . import review56
    from .ulog_timeline import TopicView
else:
    import review56
    from ulog_timeline import TopicView


def require(ok, message):
    if not ok:
        raise ValueError(message)


def read(path):
    return json.loads(path.read_bytes())


def digest(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def shortfalls(rows, goal, tolerance):
    """Match observation_time.measure, retaining boundaries for ULog alignment."""
    require(math.isfinite(goal) and goal > 0 and math.isfinite(tolerance) and tolerance > 0,
            'Invalid distance settings')
    spans = []
    start = end = previous = None
    for r in rows:
        t, c, pose = r['sent_s'], r['command'], r['pose']
        require(all(math.isfinite(v) for v in (t, c['eas'], pose['eas'], pose['alt']))
                and (previous is None or t > previous), 'Bad request data')
        previous = t
        behind = (c['state'] == 'FOLLOW' and r.get('vision') not in ('lost','ambiguous','uncertain')
                  and c['distance'] is not None and math.isfinite(c['distance'])
                  and c['distance'] > goal+tolerance and c['eas']-pose['eas'] >= 2.)
        if end is not None and (not behind or t-end >= .25-1e-9):
            if end-start >= 2.-1e-8:
                spans.append((start, end))
            start = end = None
        if behind:
            if start is None:
                start = t
            end = t
    if end is not None and end-start >= 2.-1e-8:
        spans.append((start, end))
    return spans


def prior(source, query):
    """Most recent observation at each timestamp. Never read a future sample."""
    idx = np.searchsorted(source, query, side='right')-1
    require(len(source) > 0 and np.all(idx >= 0)
            and np.all(query-source[idx] <= .15+1e-9), 'Missing or stale aligned sample')
    return idx


def samples(log, rows, goal, tolerance):
    spans = shortfalls(rows, goal, tolerance)
    require(len(rows) >= 2, 'No active interval')
    t = np.array([r['sent_s'] for r in rows])
    view = TopicView(log)
    tecs = view.read('tecs_status')
    motor = view.read('actuator_motors')
    air = view.read('airspeed_validated')
    ticks = tecs['timestamp']/1e6
    use = (ticks >= t[0]) & (ticks <= t[-1])
    seconds = ticks[use]
    require(len(seconds) > 0 and np.max(np.diff(np.r_[t[0], seconds, t[-1]])) <= .30+1e-9,
            'Incomplete TECS timeline')
    mask = np.zeros(len(seconds), dtype=bool)
    for a,b in spans:
        mask |= (seconds >= a) & (seconds <= b)
    tecs_cmd = tecs['throttle_sp'][use]
    motor_cmd = motor['control[0]'][prior(motor['timestamp']/1e6, seconds)]
    measured = air['calibrated_airspeed_m_s'][prior(air['timestamp']/1e6, seconds)]
    request = np.array([r['command']['eas'] for r in rows])[prior(t, seconds)]
    target = tecs['equivalent_airspeed_sp'][use]
    require(all(np.all(np.isfinite(v) & (v >= 0.) & (v <= 1.)) for v in (tecs_cmd, motor_cmd))
            and all(np.all(np.isfinite(v) & (v > 0.)) for v in (target, request, measured)),
            'Invalid effort or speed samples')
    heights = [r['pose']['alt'] for r in rows]
    def high(v):
        return int(np.count_nonzero(v >= .99))
    def mean(v):
        return round(float(v[mask].mean(dtype=np.float64)), 5) if mask.any() else None
    return dict(shortfall_s=round(sum(b-a for a,b in spans), 4),
                drop_from_start_m=round(heights[0]-min(heights), 4),
                active_samples=len(seconds), active_motor_high=high(motor_cmd),
                shortfall_samples=int(mask.sum()), tecs_high=high(tecs_cmd[mask]),
                motor_high=high(motor_cmd[mask]), requested_mps=mean(request), tecs_sp_mps=mean(target),
                calibrated_mps=mean(measured), request_tecs_mae_mps=mean(np.abs(request-target)),
                tecs_calibrated_mae_mps=mean(np.abs(target-measured)))


def inspect(path, binary, anchor=None):
    raw = read(path)
    i = raw['case']['id']
    trial = path.parent/'trial'
    logs = list(trial.glob('log/*/*.ulg'))
    trace, cfg = trial/'sortie.jsonl', trial/'scenario.json'
    require(path.parent.name == f'case-{i:03d}' and raw['px4_sha256'] == binary
            and raw['outcome'] in ('PASS', 'FAIL'), f'Bad record {i}')
    require(len(logs) == 1 and digest(logs[0]) == raw['ulog_sha256']
            and digest(trace) == raw['sortie.jsonl_sha256']
            and digest(cfg) == raw['scenario.json_sha256'], f'Missing or changed evidence {i}')
    scenario = read(cfg)
    require(scenario['experiment'] == raw['case'] and scenario['px4_sha256'] == binary,
            f'Unmatched scenario {i}')
    mae = raw.get('range', {}).get('mae_m')
    expected = raw.get('observation', {}).get('speed_shortfall_s')
    tolerance = raw.get('observation', {}).get('tolerance_m', 5.)
    if anchor is not None:
        require(all(raw[k] == anchor[k] for k in ('outcome','ulog_sha256','sortie.jsonl_sha256'))
                and raw['case'] == review56.CASES[i] and scenario['desired_m'] == 55.
                and tolerance == 5. and mae == anchor.get('mae_m')
                and expected == anchor.get('speed_shortfall_s'), f'Not the archived 5.6 B attempt {i}')
    from pyulog import ULog
    with redirect_stdout(io.StringIO()):
        log = ULog(str(logs[0]), message_name_filter_list=['tecs_status','actuator_motors','airspeed_validated'])
    with trace.open() as stream:
        rows = [r for r in map(json.loads, stream) if r.get('bridge') == 'ACTIVE'
                and r.get('sent_s') is not None]
    stats = samples(log, rows, scenario['desired_m'], tolerance)
    require(expected == stats['shortfall_s'] or expected is None and raw['outcome'] == 'FAIL',
            f'Shortfall duration changed for {i}')
    return dict(id=i, outcome=raw['outcome'], ulog_sha256=raw['ulog_sha256'],
                sortie_sha256=raw['sortie.jsonl_sha256'], goal_m=scenario['desired_m'],
                tolerance_m=tolerance, mae_m=mae, **stats)


def summarize(rows):
    passing = [r for r in rows if r['outcome'] == 'PASS']
    require(all(r['mae_m'] is not None and 0 <= r['mae_m'] < math.inf for r in passing),
            'Missing range audit on a passing attempt')
    def aggregate(group):
        def total(k):
            return sum(r[k] for r in group)
        n = total('shortfall_samples')
        def weighted(k):
            if not n:
                return None
            return round(sum(r[k]*r['shortfall_samples'] for r in group if r['shortfall_samples'])/n, 4)
        return dict(ids=sorted(r['id'] for r in group), shortfall_s=round(total('shortfall_s'), 4),
                    mean_drop_m=round(total('drop_from_start_m')/len(group), 4) if group else None,
                    samples=n, motor_high=total('motor_high'), tecs_high=total('tecs_high'),
                    requested_mps=weighted('requested_mps'), tecs_sp_mps=weighted('tecs_sp_mps'),
                    calibrated_mps=weighted('calibrated_mps'),
                    request_tecs_mae_mps=weighted('request_tecs_mae_mps'),
                    tecs_calibrated_mae_mps=weighted('tecs_calibrated_mae_mps'))
    def pearson(values):
        x = [r['mae_m'] for r in passing]
        if len(set(values)) < 2 or len(set(x)) < 2:
            return None
        return round(statistics.correlation(x, values), 4)
    return dict(attempts=len(rows), passed=len(passing),
                failed=sorted(r['id'] for r in rows if r['outcome'] != 'PASS'),
                mae_over_10=aggregate([r for r in passing if r['mae_m'] > 10]),
                mae_at_most_10=aggregate([r for r in passing if r['mae_m'] <= 10]),
                mae_vs_motor_high_fraction=pearson([r['active_motor_high']/r['active_samples'] for r in passing]),
                mae_vs_height_drop=pearson([r['drop_from_start_m'] for r in passing]))


def audit(folder, independent=False):
    paths = sorted(folder.glob('case-*/record.json'))
    require(paths and len(paths) == len(list(folder.glob('case-*'))), 'Missing case records')
    if independent:
        binary = read(paths[0])['px4_sha256']
        anchors = {}
    else:
        archive = read(review56.ARCHIVE)
        binary = archive['px4_sha256']
        anchors = {r['id']: r for r in review56.checked(archive)['follow56b']}
        require({p.parent.name for p in paths} == {f'case-{i:03d}' for i in anchors},
                'Expected the entire 5.6 B flight set')
    rows = [inspect(p, binary, anchors.get(int(p.parent.name[5:]))) for p in paths]
    require(len({r['ulog_sha256'] for r in rows}) == len(rows), 'Repeated ULog')
    return dict(source='independent' if independent else '5.6 B (follow56b)',
                px4_sha256=binary, summary=summarize(rows), attempts=rows)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--independent', action='store_true', help='New, unpinned full flight logs')
    args = parser.parse_args()
    print(json.dumps(audit(args.folder, args.independent), indent=2, allow_nan=False))
