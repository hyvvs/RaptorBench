"""Audit every 6.2 development attempt separately from the two scored studies."""
import argparse
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
import campaign62 as main
import trials62 as trials
import development61 as prior
from campaign62 import check, digest, read

FILE = HERE/'development62.json'
PILOTS = {k: ([1003,1004,1007,1008] if k=='a' else
               [1004,1008] if k in 'lmn' else [1004]) for k in 'abcdefghijklmnopqrst'}
MODULES = ['app/local_guidance.py','app/avoidance_motion.py','app/runway_link.py','sitl/mission.py']


def sources(folder):
    return {p:digest(folder/p) for p in MODULES}


def collect(root):
    data=dict(px4=main.BUILD, affinity=True, modules={}, crossings={},
              focused=prior.expanded(root/'probe62a'/'expanded',main.FAILED_61))
    for k, ids in PILOTS.items():
        data['modules'][k]=sources(root/f'candidate62{k}')
        base=root/f'probe62{k}'/'direct'
        prior.folders(base,ids)
        data['crossings'][k]=[trials.crossing(base/f'case-{i}',i,False) for i in ids]
    data['summary']=summarize(data)
    return data


def logset(data):
    ids=[r['ulog_sha256'] for r in data['focused']]
    ids.extend(r['ulog_sha256'] for rows in data['crossings'].values() for r in rows)
    check(len(ids)==len(set(ids))==38 and all(map(main.prior.valid_hash,ids)),
          'Reused or missing pilot log')
    return set(ids)


def summarize(data):
    check(data['px4']==main.BUILD and data['affinity'] is True and
          set(data['modules'])==set(data['crossings'])==set(PILOTS),'Pilot manifest changed')
    check(logset(data).isdisjoint(main.prior_logs(main.baseline())),'Reused historical log')
    prior.check_rows(data['focused'],main.FAILED_61)
    all_rows=[]
    same=[]
    for k,ids in PILOTS.items():
        src=data['modules'][k]
        check(set(src)==set(MODULES) and all(map(main.prior.valid_hash,src.values())),
              'Invalid source fingerprint')
        if src==data['modules']['o']:
            same.append(k)
        for row,i in zip(data['crossings'][k],ids,strict=True):
            prior.check_crossing(row,i)
            all_rows.append(row)
    return dict(focused=prior.counts(data['focused']), exploratory=trials.counts(all_rows),
                final_candidates=same,
                final_attempts=trials.counts([r for k in same for r in data['crossings'][k]]))


def verify(joint=False):
    data=read(FILE)
    check(data['summary']==summarize(data),'Different pilot summary')
    if joint:
        study=trials.audit()
        flights=trials.joint(main.DEFAULT,study)
        check(data['modules']['o']=={p:study['modules'][p] for p in MODULES},
              'Scored sources differ from the final development controller')
        scheduled={r['ulog_sha256'] for r in main.load_rows(main.DEFAULT)}
        check(logset(data).isdisjoint(scheduled|trials.logset(study)),'Development flight scored')
        return dict(**flights,development=len(logset(data)))
    return data['summary']


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    source=cli.add_mutually_exclusive_group()
    source.add_argument('--root',type=Path,help='Development work directory')
    source.add_argument('--joint',action='store_true',help='Check for overlap with official results')
    args=cli.parse_args()
    output=collect(args.root) if args.root else verify(args.joint)
    print(json.dumps(output,sort_keys=True,allow_nan=False,indent=1))
