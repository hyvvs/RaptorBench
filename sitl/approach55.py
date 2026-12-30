"""Offline landing repeatability and held-out predictions from PX4 SIH reports.

Reads only the supplied JSON records. Predictions describe distances under
the simulated conditions. They are never used as flight or approach inputs.
"""
import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import re
from statistics import mean, stdev


METRICS = ('contact_m', 'slide_m', 'stop_m')
SURFACES = ('short_grass', 'long_grass', 'wet_grass', 'dry_soil', 'sand', 'gravel')


@dataclass(frozen=True)
class Trial:
    label: str       # planned wind or surface, known before takeoff
    mode: str        # stratification for the descriptive repeatability statistic
    block: int       # preassigned repetition, never determined by outcome
    values: dict
    passed: bool


def _check(test, reason):
    if not test:
        raise ValueError(reason)


def _distance(value):
    _check(type(value) in (float, int) and math.isfinite(value) and value >= 0,
           'Invalid landing distance')
    return value


def _measurement(record, seen, surface=False):
    landing = record.get('landing') or record.get('landing_only') or {}
    digest = record.get('ulog_sha256')
    if digest is not None or landing:
        _check(isinstance(digest, str) and re.fullmatch('[a-f0-9]{64}', digest)
               and landing.get('ulog_sha256', digest) == digest, 'Missing or inconsistent ULog digest')
        _check(digest not in seen, 'Duplicate ULog across study rows or reports')
        seen.add(digest)
    values = {}
    if 'slide_m' in landing:
        values['slide_m'] = _distance(landing['slide_m'])
    for name in ('contact', 'stop'):
        if surface and name in landing:
            xy = landing[name]
            _check(len(xy) == 2 and all(type(v) in (float, int) for v in xy),
                   'Expected east and north offsets')
            values[name+'_m'] = _distance(math.hypot(*xy))
        elif name+'_error_m' in landing:
            values[name+'_m'] = _distance(landing[name+'_error_m'])
    return values


def _winds(report, seen):
    records = report['attempt_records']
    _check(records and len(records) == report['attempts'] and
           report['mission_passes'] == sum(r['outcome'] == 'PASS' for r in records),
           'Inconsistent wind report counts')
    versions = {r['version'] for r in records}
    _check(len(versions) == 1 and versions <= {'5.4', '5.5'}, 'Expected one wind report version')
    keys, trials = set(), []
    for r in records:
        wind, mode, rep = r['wind'], r['mode'], r['repetition']
        key = (wind, mode, rep)
        _check(wind in ('calm','head','cross','tail','gust') and
               mode in ('weak_track','vertical','blocked_return') and type(rep) is int
               and rep > 0 and key not in keys, 'Invalid or duplicate wind case')
        keys.add(key)
        trials.append(Trial(wind, mode, rep, _measurement(r, seen), r['outcome'] == 'PASS'))
    return versions.pop(), trials


def _surfaces(records, seen):
    trials, keys = [], set()
    for r in records:
        case = r['case']
        if case['group'] != 'surface':
            continue
        i = case['index']
        _check(type(i) is int and 1 <= i <= 100 and i not in keys and case['wind'] == 'calm'
               and case['surface'] == SURFACES[(i-1) % len(SURFACES)],
               'Invalid or duplicate surface sweep case')
        keys.add(i)
        block = 1 + (i-1)//len(SURFACES)
        trials.append(Trial(case['surface'], 'calm', block, _measurement(r, seen, True),
                            r['outcome'] == 'PASS'))
    return trials


def _round(x):
    return round(x, 4) if x is not None else None


def _spread(values):
    return stdev(values) if len(values) >= 2 else None


def _summary(rows):
    observed = [r for r in rows if r.values]
    metrics = {}
    for key in METRICS:
        values = [r.values[key] for r in observed if key in r.values]
        if values:
            metrics[key] = dict(n=len(values), mean=_round(mean(values)),
                                sd=_round(_spread(values)), maximum=_round(max(values)))
    return dict(records=len(rows), failed_or_incomplete=sum(not r.passed for r in rows),
                measured=len(observed), excluded=len(rows)-len(observed),
                measured_without_mission_pass=sum(not r.passed for r in observed),
                metrics=metrics)


def _repeat_sd(rows, metric):
    """Pooled within-condition standard deviation (same label and mission mode)."""
    groups = {}
    for row in rows:
        if metric in row.values:
            groups.setdefault((row.label, row.mode), []).append(row.values[metric])
    dof, squared = 0, 0.
    for values in groups.values():
        if len(values) >= 2:
            dof += len(values)-1
            squared += (len(values)-1)*stdev(values)**2
    return dict(df=dof, sd_m=_round(math.sqrt(squared/dof)) if dof else None)


def _predict(train, query_label, metric):
    """Neither the held-out outcome nor its approach telemetry is an input."""
    prior = [r.values[metric] for r in train if metric in r.values]
    group = [r.values[metric] for r in train if r.label == query_label and metric in r.values]
    if len(prior) < 2:
        return None
    # Fall back to the same pooled prior when group scatter is not estimable.
    local = group if len(group) >= 2 else prior
    return (mean(prior), stdev(prior)), (mean(local), stdev(local)), len(group) < 2


def _score(errors):
    if not errors:
        return None
    return dict(mae_m=_round(mean(e for e, _ in errors)),
                rmse_m=_round(math.sqrt(mean(e*e for e, _ in errors))),
                mean_predicted_sd_m=_round(mean(s for _, s in errors)),
                within_one_sd=sum(e <= s for e, s in errors))


def _validate(rows, reference=None):
    """Hold out an entire repetition or freeze every fit to a different report."""
    scores = {}
    for key in METRICS:
        base, local, fallback, unscored = [], [], 0, 0
        for row in rows:
            if key not in row.values:
                continue
            train = reference if reference is not None else [r for r in rows if r.block != row.block]
            prediction = _predict(train, row.label, key)
            if prediction is None:
                unscored += 1
                continue
            (m0, s0), (m1, s1), pooled = prediction
            target = row.values[key]
            base.append((abs(target-m0), s0))
            local.append((abs(target-m1), s1))
            fallback += pooled
        scores[key] = dict(scored=len(base), insufficient_training=unscored,
                           prior_fallbacks=fallback, pooled=_score(base), by_condition=_score(local))
    return scores


def _analyse(rows):
    groups = sorted({r.label for r in rows})
    return dict(**_summary(rows), by_condition={k:_summary([r for r in rows if r.label == k])
                                               for k in groups},
                within_condition={k:_repeat_sd(rows, k) for k in METRICS},
                held_out_blocks=_validate(rows))


def analyse(reports, surface_records=()):
    seen, wind = set(), {}
    for report in reports:
        version, rows = _winds(report, seen)
        _check(version not in wind, 'Repeated wind campaign version')
        wind[version] = rows
    _check(wind, 'Supply at least one wind report')
    surface = _surfaces(surface_records, seen)
    return dict(scope='PX4 SIH measurements only. Distances in metres, conditional on observed landings.',
                wind={k:_analyse(v) for k,v in sorted(wind.items())},
                train54_test55=_validate(wind['5.5'], wind['5.4']) if len(wind) == 2 else None,
                surface=_analyse(surface) if surface else None)


def markdown(report):
    """Render the audit in metres with missing values and sample sizes visible."""
    titles = dict(contact_m='First contact', slide_m='Slide', stop_m='Final stop')
    notes = ['# Landing repeatability', '', report['scope'], '',
             'Contact and stop are distances from the planned point. Slide is the path after contact. '
             'The observed columns give mean ± sample standard deviation and count. '
             'A dash means there is too little evidence.', '']

    def metres(x):
        return '—' if x is None else f'{x:.4f}'

    def compare(result):
        notes.extend(['| Distance | Scored | Pooled RMSE | By condition RMSE | Within one predicted SD | Pooled fallbacks |',
                      '|---|---:|---:|---:|---:|---:|'])
        for key, title in titles.items():
            row = result[key]
            n = row['scored']
            if n:
                base, local = row['pooled'], row['by_condition']
                notes.append(f"| {title} | {n} | {metres(base['rmse_m'])} | {metres(local['rmse_m'])} "
                             f"| {local['within_one_sd']}/{n} | {row['prior_fallbacks']} |")
            else:
                notes.append(f'| {title} | 0 | — | — | — | — |')
        notes.append('')

    def section(name, body):
        notes.extend(['## '+name, '',
                      f"Measurements are available for {body['measured']} of {body['records']} records. "
                      f"Of the {body['failed_or_incomplete']} failed or incomplete "
                      f"{'mission' if body['failed_or_incomplete'] == 1 else 'missions'}, "
                      f"{body['measured_without_mission_pass']} contributed measurements.", '',
                      '| Condition | First contact | Slide | Final stop |',
                      '|---|---:|---:|---:|'])
        for condition, data in [('All', body), *body['by_condition'].items()]:
            cells = []
            for key in titles:
                stat = data['metrics'].get(key)
                cells.append(f"{metres(stat['mean'])} ± {metres(stat['sd'])} ({stat['n']})" if stat else '—')
            notes.append('| '+condition.replace('_',' ')+' | '+' | '.join(cells)+' |')
        spread = body['within_condition']
        notes.extend(['', 'For the same condition and mission mode, pooled standard deviations are ' +
                      ', '.join(f"{metres(spread[k]['sd_m'])} m for {name.lower()}"
                                for k, name in titles.items()) + '.', '',
                      '### Held-out repetitions', ''])
        compare(body['held_out_blocks'])

    for version, data in report['wind'].items():
        section(f'Wind campaign {version}', data)
    if report['train54_test55'] is not None:
        notes.extend(['## Predictions from 5.4 tested on 5.5', ''])
        compare(report['train54_test55'])
    if report['surface'] is None:
        notes.extend(['No separate 5.5 surface sweep records supplied.', ''])
    else:
        section('Surface sweep 5.5 in calm air', report['surface'])
    notes.extend(['Each test compares a pooled mean with a mean for the planned wind or surface. '
                  'Lower root mean squared error (RMSE) means better prediction. Coverage counts use '
                  'one training standard deviation around the conditional prediction. '
                  'These empirical bands have no guaranteed coverage for future landings.', ''])
    return '\n'.join(notes)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('reports', type=Path, nargs='+')
    parser.add_argument('--surfaces', type=Path, help='Directory holding 5.5 case-*/record.json')
    parser.add_argument('--markdown', action='store_true', help='Print operator tables instead of JSON')
    args = parser.parse_args()
    records = []
    if args.surfaces is not None:
        files = sorted(args.surfaces.glob('case-*/record.json'))
        _check(files, 'No completed 5.5 records in the supplied directory')
        records = (json.loads(f.read_text()) for f in files)
    data = analyse((json.loads(p.read_text()) for p in args.reports), records)
    print(markdown(data) if args.markdown else json.dumps(data, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
