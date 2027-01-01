"""Recheck the same 4,500 seeds on 5.8 without duplicating identical 5.7 files."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path
if __package__:
    from . import grid57
else:
    import grid57


BASE=Path(__file__).with_name('grid58')


def compare(after=BASE):
    changed={}
    summary=json.loads((after/'summary.json').read_bytes())
    original=json.loads((grid57.BASE/'summary.json').read_bytes())
    if original!=grid57.summarize(grid57.BASE):
        raise ValueError('Different baseline')
    switches=Counter()
    for name in grid57.GROUPS:
        ref=grid57.BASE/(name+'.csv')
        new=after/ref.name
        if not new.exists() and after==BASE:
            # Eight groups had byte-identical CSVs in this run.
            new=ref
        if grid57.report(name,new.read_bytes())!=summary['groups'][name]:
            raise ValueError('Group digest or measurements changed')
        with ref.open(newline='') as f, new.open(newline='') as g:
            pairs=list(zip(csv.DictReader(f),csv.DictReader(g),strict=True))
        switches.update(a['outcome']+'_to_'+b['outcome'] for a,b in pairs)
        if any(a!=b for a,b in pairs):
            changed[name]=dict(rows=sum(a!=b for a,b in pairs),
                               details=sum(a['detail']!=b['detail'] for a,b in pairs),
                               mae_57=original['groups'][name].get('mean_error_on_passing_tracks_m'),
                               mae_58=summary['groups'][name].get('mean_error_on_passing_tracks_m'))
    totals={k:sum(row[k] for row in summary['groups'].values()) for k in
            ('attempts','passed','reserved','reserved_passes')}
    if any(v!=summary[k] for k,v in totals.items()) or set(summary['groups'])!=set(grid57.GROUPS):
        raise ValueError('Software check totals changed')
    return dict(**totals,outcomes=dict(switches),changed=changed)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',nargs='?',type=Path,default=BASE)
    print(json.dumps(compare(parser.parse_args().folder),indent=2))
