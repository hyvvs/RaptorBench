"""Audit the 6.0 geometric exercises using the original 5.9 schedules and scoring."""
import argparse
from hashlib import sha256
import json
from pathlib import Path

if __package__:
    from . import sensing58 as fixture, sensing59 as prior
else:
    import sensing58 as fixture, sensing59 as prior

ARCHIVE = Path(__file__).with_suffix('.json')
BASE = '7522aca34b78db124297c9a91f92418f8256c64a23e011b9a9728cbfe74dee82'
SERIES = ('original', 'shifted')
PLANNER = {'app/avoidance_motion.py', 'app/local_guidance.py'}


def canonical(data):
    return json.dumps(data, sort_keys=True, allow_nan=False, separators=(',', ':'))


def baseline():
    raw = prior.ARCHIVE.read_bytes()
    if sha256(raw).hexdigest() != BASE:
        raise ValueError('Different 5.9 reference')
    data = json.loads(raw)
    if prior.summarize(fixture, data) != data['summary']:
        raise ValueError('Different 5.9 summary')
    return data['candidate']


def compare(before, after):
    result = prior.paired(before, after)
    result['gained'] = [i for i, (x, y) in enumerate(zip(before, after, strict=True), 1)
                        if x['outcome'] != 'complete' and y['outcome'] == 'complete']
    result['lost'] = [i for i, (x, y) in enumerate(zip(before, after, strict=True), 1)
                      if x['outcome'] == 'complete' and y['outcome'] != 'complete']
    # A refusal truncates the trajectory. Compare sampled closest approaches
    # only when both controllers completed the moving-screen scene.
    pairs = [(x, y) for x, y in zip(before, after, strict=True)
             if x['outcome'] == y['outcome'] == 'complete' and x['screen_m'] is not None]
    result['completed_objects'] = len(pairs)
    for field in ('screen_m', 'terrain_m'):
        deltas = [round(y[field] - x[field], 3) for x, y in pairs]
        result[field] = dict(closer=sum(d < 0 for d in deltas), farther=sum(d > 0 for d in deltas),
                             worst_delta=min(deltas, default=None), best_delta=max(deltas, default=None),
                             minimum=min((y[field] for _, y in pairs), default=None))
    for label, rows in [('before', before), ('after', after)]:
        columns = zip(*(r['sector_counts'] for r in rows), strict=True)
        result[label]['sectors'] = dict(zip(fixture._MATRICES, map(sum, columns), strict=True))
    return result


def pack(candidate, check_source=False):
    """Archive only fields that changed, plus a digest covering the entire rerun."""
    old = baseline()
    sources = candidate['sources']
    if (set(candidate) != set(old) or set(sources) != set(prior.SOURCES)
            or any(sources[k] != old['sources'][k] for k in set(sources) - PLANNER)
            or any(len(h) != 64 or any(c not in '0123456789abcdef' for c in h)
                   for h in sources.values())):
        raise ValueError('Different obstacle experiment')
    if check_source and sources != prior.hashes(ARCHIVE.parent.parent):
        raise ValueError('Different controller or fixture')
    fixture.summarize(candidate['original'])
    prior.check_shifted(fixture, candidate['shifted'])
    changes, summary = {}, {}
    for group in SERIES:
        a, b = old[group], candidate[group]
        summary[group] = compare(a, b)
        changes[group] = {}
        for i, (x, y) in enumerate(zip(a, b, strict=True), 1):
            if set(x) != set(y):
                raise ValueError('Different result fields')
            diff = {k: v for k, v in y.items() if canonical(x[k]) != canonical(v)}
            if diff:
                changes[group][str(i)] = diff
        for t in sorted({r['crossing_s'] for r in a if r['crossing_s']}):
            summary[f'crossing_{t}'] = prior.paired(
                *([r for r in rows if r['crossing_s'] == t] for rows in (a, b)))
    digest = sha256(canonical(candidate).encode()).hexdigest()
    return dict(reference_sha256=BASE, candidate_sha256=digest, sources=sources,
                changes=changes, summary=summary)


def verify(archive=ARCHIVE, check_source=False):
    data = json.loads(archive.read_bytes())
    old = baseline()
    candidate = {'sources': data['sources']}
    for group in SERIES:
        changes = data['changes'][group]
        candidate[group] = [dict(row, **changes.get(str(i), {}))
                            for i, row in enumerate(old[group], 1)]
    if canonical(pack(candidate, check_source)) != canonical(data):
        raise ValueError('Changed comparison or incomplete rerun')
    return data['summary']


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--pack', type=Path, help='Output from sensing59.py --simulate candidate')
    cli.add_argument('--check-source', action='store_true')
    args = cli.parse_args()
    if args.pack:
        print(canonical(pack(json.loads(args.pack.read_bytes()), args.check_source)))
    else:
        print(json.dumps(verify(check_source=args.check_source), indent=2))
