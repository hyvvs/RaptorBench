"""Generate a local, self-contained view of the 5.8 flight comparisons."""
import argparse
from html import escape
from pathlib import Path
if __package__:
    from . import brief57, grid58, qualification58 as q
else:
    import brief57, grid58, qualification58 as q

HERE=Path(__file__).resolve().parent
OUTPUT=HERE/'Flight_study58.html'
table=brief57.table
WIND={'calm':'Calm','head':'Headwind','cross':'Crosswind','tail':'Tailwind','gust':'Gusts'}
CSS=brief57.CSS+"""
td{vertical-align:top}th{vertical-align:bottom}header p{max-width:77ch}
.track{height:8px;display:block;width:100%;margin-top:5px;border-radius:4px;background:#dfece7}
.track i{height:8px;display:block;background:#087d70;border-radius:4px}
.before i{background:#61748c}td:has(.track){min-width:105px}
@media print{section,details{break-inside:avoid}details>summary{display:none}}
"""


def bar(value,old=False):
    if value is None:
        return '—'
    return (f'{value:.1f}%<span class="track {"before" if old else ""}" aria-hidden="true">'
            f'<i style="width:{value:.3f}%"></i></span>')


def value(d,key):
    return '—' if not d else f'{d[key]:.2f}'


def wind_table(by_wind,fresh):
    rows=[]
    for wind,label in list(WIND.items())+[('all','All five')]:
        group=by_wind[wind]
        comparison=group['distance'] if fresh else group
        n=len(comparison['ids']) if fresh else group['paired_flights']
        a,b=comparison['before'],comparison['after']
        key='qualified_percent' if fresh else 'qualified_pct'
        rows.append([label,n,value(a,'mean_flight_mae_m'),value(b,'mean_flight_mae_m'),
                     bar(a and a[key],True),bar(b and b[key])])
    return table(['Wind','Pairs','5.7 error (m)','5.8 error (m)','5.7 in clips','5.8 in clips'],rows)


def render():
    data=q.read(q.ARCHIVE)
    study=q.summarize(data)
    q.require(study==data['summary'],'Outdated results')
    wind=q.read(q.WIND)['summary']['by_wind']
    grid=grid58.compare()
    mixed=q.read(HERE/'sensing58.json')['summary']['all']
    main=study['original']['all']['candidate']
    fresh=study['fresh']['all']['candidate']
    stats=[('Original scenarios',main,'30 to 180 seconds of planned survey'),
           ('Wind and return tests',wind['all'],'Five wind profiles, three exercises each'),
           ('New scenarios',fresh,'Three new seeds across the same winds')]
    total=sum(x['attempts'] for _,x,_ in stats)
    passed=sum(x['passed'] for _,x,_ in stats)
    landed=sum(x['landed'] for _,x,_ in stats)
    page=['<!doctype html><html lang="en"><head><meta charset="utf-8">',
          '<meta name="viewport" content="width=device-width,initial-scale=1">',
          '<title>Raptor Bench 5.8 · Flight review</title><style>',CSS,'</style></head><body><main>',
          '<header><small>RAPTOR BENCH &nbsp; / &nbsp; 5.8 DEVELOPMENT</small><h1>Recovery and observation quality</h1>',
          f'<p>{passed} of {total} final PX4 scenarios passed. {landed} reached confirmed landing and disarm. The generic airplane, scanner and bird were simulated. No video or hardware was evaluated.</p></header>',
          '<div class="stats">'+''.join(f'<div class="stat"><strong>{title}</strong><b>{s["passed"]} / {s["attempts"]}</b><small>{note}</small></div>' for title,s,note in stats)+'</div>',
          '<section><h2>Did the bird stay in range?</h2>',
          '<p>Both versions used a 55 m goal. Error measures the mean absolute deviation from that distance while following. A clip needs at least five continuous seconds inside 50–60 m, including range uncertainty. Clip share uses the entire active survey, including search and diversion.</p>',
          '<p class="rule">Only flights passing both versions enter the comparisons. Each flight has equal weight for distance error. Longer surveys contribute more to clip share. A dash means no pair was available.</p>',
          '<h3>New scenarios with varied aircraft and camera measurements</h3>',
          wind_table(study['fresh'],True),
          '<h3>Standard tracking and vertical avoidance exercises</h3>',
          wind_table(wind,False),
          '<small>The five blocked-route searches have no observation target and are excluded from this table.</small></section>',
          '<details><summary>Inspect all 15 new scenarios</summary>',
          table(['Case','Wind','5.7 error (m)','5.8 error (m)','5.8 clip time (s)','5.8 outcome'],
                [[a['id'],WIND[a['wind']],value(a,'mae_m') if 'mae_m' in a else '—',
                  value(b,'mae_m') if 'mae_m' in b else '—',value(b,'qualified_s') if 'qualified_s' in b else '—',b['outcome']]
                 for a,b in zip(data['groups']['base58'],data['groups']['new58'],strict=True)]),
          '</details><section><h2>Original 50 scenarios</h2>',brief57.measures(study['original']['all']['distance']).replace('5.6</th>','5.7</th>').replace('5.7 B</th>','5.8</th>'),
          '<p>Time in band here includes brief intervals during following. This is a different measure from the continuous clips above.</p></section>',
          '<details><summary>Inspect individual distance errors</summary>',
          brief57.cases(q.read(q.old.ARCHIVE)['trials']['batch57b'],data['groups']['main58']).replace('5.6 error','5.7 error').replace('5.7 B error','5.8 error'),'</details>']
    problems=[]
    for name in ('main58','new58'):
        problems.extend((str(r['id']),r['problem']) for r in data['groups'][name] if r['outcome']!='PASS')
    problems.extend((r['wind']+' / '+r['mode'],r['reason']) for r in q.read(q.WIND)['attempts'] if r['outcome']!='PASS')
    if problems:
        page.append('<section><h2>Incomplete or failed checks</h2>')
        page.extend(f'<p class="note"><b>{escape(label)}</b> · {escape(reason)}</p>' for label,reason in problems)
        page.append('</section>')
    page.extend(['<section><h2>Recovery after an ambiguous view</h2>',
                 '<p>Case 767 briefly replaces a clear sighting with an ambiguous one. The new controller holds the previous position for separation and waits for it to clear before resuming following. These extra runs are separate from the totals above.</p>',
                 table(['Repeat set','Passed'],[[label,brief57.score(study['confirmations'][v])]
                       for label,v in [('5.7','trial57b'),('5.8','trial58b')]]),
                 '<h3>Telemetry review in case 59</h3>',
                 table(['PX4 run','Sent','Peak backlog (bytes)','Longest review (ms)'],
                       [[label,t['sent'],t['maxima']['peak_bytes'],f"{t['maxima']['elapsed_ns']/1e6:.2f}"]
                        for k,label in [('solo58','Single worker'),('busy58','Concurrent')] for t in [data['timings'][k]]]),
                 '<small>Times use the simulated 5 ms clock. Zero indicates the same clock tick.</small></section>',
                 '<section><h2>Where the software still struggles</h2>',
                 f'<p>{grid["passed"]:,} of {grid["attempts"]:,} individual software exercises passed. A separate set combined motion, terrain, incomplete scan coverage and interruptions.</p>',
                 table(['Extra sensor exercises','Count'],[[label,mixed['outcomes'][key]] for label,key in
                       [('Completed with tracking','complete'),('No acceptable route','no route'),('Tracking incomplete','tracking incomplete')]]),
                 '<p class="note">Physical aircraft performance and real camera accuracy are unknown. See the aircraft lift study and development plan before choosing a design.</p></section></main></body></html>'])
    return '\n'.join(page)+'\n'


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--check',action='store_true')
    if cli.parse_args().check:
        if OUTPUT.read_text(encoding='utf-8')!=render():
            raise SystemExit('Dashboard has changed')
        print('Dashboard verified.')
    else:
        print(render(),end='')
