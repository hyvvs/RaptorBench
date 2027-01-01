"""Recompute the ten software groups and compare identical IDs with 5.8."""
import csv
from collections import Counter
import json
from pathlib import Path
if __package__:
    from . import grid58
else:
    import grid58
old=grid58.grid57
BASE=Path(__file__).with_name('grid59')


def compare():
    grid58.compare()
    current=json.loads((BASE/'summary.json').read_text())
    reference=json.loads((grid58.BASE/'summary.json').read_text())
    results={}
    outcomes=Counter()
    for k in old.GROUPS:
        ref=grid58.BASE/(k+'.csv')
        if not ref.exists():
            ref=old.BASE/ref.name
        path=BASE/ref.name
        if not path.exists():
            path=ref
        report=old.report(k,path.read_bytes())
        if report!=current['groups'][k]:
            raise ValueError('Different software group')
        with ref.open(newline='') as f,path.open(newline='') as g:
            pairs=list(zip(csv.DictReader(f),csv.DictReader(g),strict=True))
        outcomes.update(a['outcome']+'_to_'+b['outcome'] for a,b in pairs)
        if any(a!=b for a,b in pairs):
            metric='mean_error_on_passing_tracks_m'
            results[k]=dict(rows_changed=sum(a!=b for a,b in pairs),
                            details_changed=sum(a['detail']!=b['detail'] for a,b in pairs),
                            mae_58=reference['groups'][k].get(metric),mae_59=report.get(metric))
    totals={k:sum(v[k] for v in current['groups'].values()) for k in
            ('attempts','passed','reserved','reserved_passes')}
    if any(v!=current[k] for k,v in totals.items()) or set(current['groups'])!=set(old.GROUPS):
        raise ValueError('Different software totals')
    return dict(**totals,outcomes=dict(outcomes),changed=results)


if __name__=='__main__':
    print(json.dumps(compare(),indent=2))
