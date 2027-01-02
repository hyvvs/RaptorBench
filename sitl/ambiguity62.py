"""Audit three additional paired attempts after a second type of failure in mixed case 809."""
import argparse
import difflib
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import campaign62 as main
import followup62 as extra
import rollout62
from campaign62 import check, digest, read

FILE = HERE/'ambiguity62.json'
CASE = 809
MODULE = extra.MODULE


def collect(root):
    base = root.parent/'trial62'
    candidate = root/'candidate'
    item = {}
    for key, source in [('control',base), ('candidate',candidate)]:
        trial = dict(flights=[], modules=main.fingerprint(source,source)['flight'])
        for n in range(1,4):
            path = root/f'{key}{n}'
            row, = extra.dev.prior.expanded(path,[CASE])
            extra.evidence(path/'case-809'/'trial',row)
            trial['flights'].append(row)
        item[key] = trial
    item['patch'] = ''.join(difflib.unified_diff(
        (base/MODULE).read_text().splitlines(True), (candidate/MODULE).read_text().splitlines(True),
        'a/'+MODULE, 'b/'+MODULE))
    item['px4'] = main.BUILD
    item['summary'] = verify(item)
    return item


def verify(item, joint=False):
    ref = extra.direct.audit()
    old = item['control']['modules']
    new = item['candidate']['modules']
    check(set(old)==set(new)==set(main.AIR_FILES) and item['px4']==main.BUILD and
          all(v==ref['modules'][k] for k,v in old.items()) and
          {p for p in new if old[p]!=new[p]}=={MODULE} and main.prior.valid_hash(new[MODULE])
          and item['patch'].startswith('--- a/'+MODULE+'\n+++ b/'+MODULE+'\n'),
          'Different ambiguity experiment')
    logs, summary = [], {}
    for key in ('control','candidate'):
        flights = item[key]['flights']
        extra.dev.prior.check_rows(flights,[CASE]*3)
        logs.extend(r['ulog_sha256'] for r in flights)
        summary[key] = extra.dev.prior.counts(flights)
    pilots = read(extra.FILE)
    excluded = extra.direct.logset(ref) | extra.dev.logset(read(extra.dev.FILE)) | main.prior_logs(main.baseline())
    excluded.update(extra.direct.logset(read(rollout62.FILE)))
    excluded.update(r['ulog_sha256'] for v in pilots['variants'].values() for r in v['flights'])
    excluded.update(r['ulog_sha256'] for r in pilots['marker']['cases'])
    if joint:
        main.verify()
        rows = main.load_rows(main.DEFAULT)
        check(rows[CASE-1]['id']==CASE and 'visual loss' in rows[CASE-1]['problem'],
              'Different original failure')
        excluded.update(r['ulog_sha256'] for r in rows)
    check(len(logs)==len(set(logs))==6 and all(map(main.prior.valid_hash, logs))
          and set(logs).isdisjoint(excluded),'Reused or missing flight')
    return summary


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    mode = cli.add_mutually_exclusive_group()
    mode.add_argument('--root',type=Path)
    mode.add_argument('--joint',action='store_true')
    args = cli.parse_args()
    if args.root:
        result = collect(args.root)
    else:
        data = read(FILE)
        result = verify(data,args.joint)
        check(result==data['summary'],'Different counts')
    print(json.dumps(result, sort_keys=True, indent=1, allow_nan=False))
