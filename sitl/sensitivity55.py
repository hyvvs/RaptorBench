"""Separate SIH diagnostic. Never overwrites or contributes to the 900 scores.

Compare two representations of occupied columns when they block every
candidate's lead segment. Matched inputs do not mean identical SIH noise.
"""
import argparse
from contextlib import contextmanager
from pathlib import Path
from unittest.mock import patch

import flight55
from sweep55 import manifest, attempt, write


@contextmanager
def geometry(enabled):
    cls=flight55.mission.local_guidance.VerticalMap
    with patch.object(cls,'refine_lead',enabled):
        yield


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    parser.add_argument('--build',type=Path,required=True)
    parser.add_argument('--instance',type=int,required=True,choices=range(1,91))
    parser.add_argument('--ids',type=int,nargs='+',default=[246])
    parser.add_argument('--repeat',type=int,default=3)
    args=parser.parse_args()
    cases={r['id']:r for r in manifest() if r.get('camera')}
    if any(i not in cases for i in args.ids) or len(set(args.ids))!=len(args.ids) or not 1<=args.repeat<=10:
        parser.error('Choose distinct camera or combined cases and 1 to 10 repetitions.')
    out=args.directory.resolve()
    out.mkdir()
    rows=[]
    for i in args.ids:
        for rep in range(1,args.repeat+1):
            for enabled in ((False,True) if rep%2 else (True,False)):
                mode='segment' if enabled else 'position'
                folder=out/f'{mode}-{rep}'
                with geometry(enabled):
                    row=attempt(args.build.resolve(),folder,cases[i],args.instance,False)
                obstacle=row.get('obstacle') or {}
                rows.append(dict(id=i,mode=mode,repeat=rep,outcome=row['outcome'],reason=row.get('problem'),
                                 refined_requests=row.get('refined'),ulog_sha256=row.get('ulog_sha256'),
                                 minimum_post_m=obstacle.get('minimum_horizontal_m'),
                                 left_at_pass_m=obstacle.get('left_at_pass_m')))
                print(i,mode,rep,row['outcome'],row.get('problem',''),flush=True)
                write(out/'results.json',rows)
    return int(any(r['outcome']!='PASS' for r in rows))


if __name__=='__main__':
    raise SystemExit(main())
