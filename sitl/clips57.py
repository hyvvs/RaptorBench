"""Measure observation clips from retained final 5.7 B wind campaign logs.

With no argument verify the compact archive and reprint its summary.
With the winds57b folder regenerate clips57.json from the original evidence.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent/'app'))
import guidance_review
import observation60

MODES = ('weak_track', 'vertical')
WINDS = ('calm', 'head', 'cross', 'tail', 'gust')


def read(path):
    return json.loads(path.read_bytes())


def digest(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def require(ok, message):
    if not ok:
        raise ValueError(message)


def pins():
    archive = read(HERE/'qualification57.json')
    rows = archive['trials']['winds57b']
    keys = [(r['mode'], r['wind']) for r in rows]
    require(sorted(keys) == sorted((m,w) for m in (*MODES,'blocked_return') for w in WINDS)
            and all(r['outcome']=='PASS' for r in rows), 'Unexpected wind fixtures')
    return archive['px4_sha256'], dict(zip(keys, (r['ulog_sha256'] for r in rows)))


def summarize(rows):
    _, hashes = pins()
    expected = sorted((m,w) for m in MODES for w in WINDS)
    require(sorted((r['mode'],r['wind']) for r in rows) == expected, 'Missing or repeated flight')
    for r in rows:
        require(hashes[r['mode'],r['wind']] == r['ulog_sha256'], 'Unexpected wind log')
        require(type(r['clips']) is int and r['clips'] >= 0
                and 0 <= 5*r['clips'] <= r['qualified_s'] <= r['span_s'] <= 120.25
                and (r['clips'] == 0) == (r['qualified_s'] == 0), 'Invalid clip durations')
        require(len(r['sortie_sha256']) == 64 and all(c in '0123456789abcdef'
                for c in r['sortie_sha256']), 'Invalid trace digest')

    def group(items):
        active = round(sum(r['span_s'] for r in items), 6)
        qualified = round(sum(r['qualified_s'] for r in items), 6)
        return dict(flights=len(items), flights_without_clips=sum(r['clips']==0 for r in items),
                    clips=sum(r['clips'] for r in items), active_s=active, qualified_s=qualified,
                    share_percent=round(100*qualified/active, 2) if active else None)

    return dict(all_flights=group(rows), **{m: group([r for r in rows if r['mode']==m]) for m in MODES})


def collect(folder):
    binary, hashes = pins()
    report = folder/'report.json'
    attempts = read(report)['attempt_records']
    require(len(attempts) == 15, 'Expected one complete wind run')
    results = []
    for i, record in enumerate(attempts, 1):
        m, w = record['mode'], record['wind']
        sha = record['ulog_sha256']
        require(hashes.get((m,w)) == sha and record['outcome']=='PASS'
                and record['px4_sha256']==binary, 'Flight disagrees with qualification archive')
        if m not in MODES:
            continue
        trial, = (folder/f'case-{i:02d}').glob('trial*')
        log, = trial.glob('log/*/*.ulg')
        cfg = read(trial/'scenario.json')
        result = read(trial/'result.json')
        require(digest(log) == sha == result['ulog_sha256'] and result['validation']=='PASS'
                and result['scenario'] == cfg and cfg['wind']==w and cfg['desired_m']==55
                and cfg['vertical_test']==(m=='vertical') and cfg['survey_seconds']==120
                and cfg['weak_track'] and not cfg['blocked_return'], 'Mismatched flight evidence')
        trace = trial/'sortie.jsonl'
        rows, goal = guidance_review.read(trace)
        require(len(rows) == record['timing']['active_requests'] and goal == 55., 'Invalid trace')
        data = observation60.segments(rows, goal, tolerance=5., minimum_s=5.)
        results.append(dict(mode=m, wind=w, ulog_sha256=sha, sortie_sha256=digest(trace),
                            span_s=data['span_s'], qualified_s=data['qualified_s'], clips=data['count']))
    return dict(source='winds57b', report_sha256=digest(report), goal_m=55, tolerance_m=5,
                minimum_s=5, summary=summarize(results), flights=results)


def verify(data):
    require(data['source']=='winds57b' and data['goal_m']==55 and data['tolerance_m']==5
            and data['minimum_s']==5 and data['summary']==summarize(data['flights']),
            'Observation summary or settings changed')
    return data['summary']


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path, nargs='?')
    args = parser.parse_args()
    output = collect(args.folder) if args.folder else verify(read(HERE/'clips57.json'))
    print(json.dumps(output, indent=2, allow_nan=False))
