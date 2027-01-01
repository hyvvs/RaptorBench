"""Generate a self-contained study dashboard. No remote content or flight controls."""
from html import escape
import json
from pathlib import Path
import argparse

if __package__:
    from . import qualification57 as q, grid57, clips57
else:
    import qualification57 as q, grid57, clips57

HERE = Path(__file__).resolve().parent
OUTPUT = HERE/'Flight_study57.html'
TITLES = ('Distance control','Wind','Bird movement','Post avoidance','Sensor faults',
          'Recovery','Launch and landing','Battery','Telemetry','Combined conditions')
CSS = """
*{box-sizing:border-box}body{font:16px/1.53 system-ui,sans-serif;background:#f1f4f2;color:#193743;margin:0}
main{width:min(1060px,96%);margin:24px auto 60px}header{background:#123d43;color:white;padding:32px;border-radius:20px}
h1{font-size:clamp(28px,5vw,46px);line-height:1.13;margin:14px 0}h2{font-size:23px;margin:0 0 8px;line-height:1.3}
h3{font-size:17px;margin:16px 0 4px}p{max-width:84ch;margin:9px 0}header p{color:#dcebed}
small{display:block;color:#506572;font-size:14px}header small{color:#9fe0c5;font-weight:700;letter-spacing:1.5px}
section,details,.stat{margin:14px 0 0;background:white;border-radius:15px;padding:22px;border:1px solid #dfe7e5}
.stats{display:grid;grid-template-columns:repeat(3,1fr);gap:14px}.stat b{display:block;font-size:32px;color:#09645a}
table{width:100%;border-collapse:collapse;font-variant-numeric:tabular-nums;font-size:15px}
th,td{padding:9px 8px;border-bottom:1px solid #e6edea;text-align:right}
td:first-child,th:first-child{text-align:left}th{color:#415e68}summary{font-size:17px;font-weight:650;cursor:pointer}
summary:focus-visible{outline:3px solid #177b80}.scroll{overflow-x:auto}.note{border-left:4px solid #bc6a32;padding-left:13px;margin:16px 0}
.pass{color:#006651}.fail{color:#924329}tr:last-child td{border-bottom:0}
.bar{display:flex;width:100%;height:10px;background:#edceac;border-radius:4px;overflow:hidden}.bar i{background:#19765f}
.rule{color:#294c59;background:#eff6f4;border-radius:8px;padding:12px 16px}
@media(max-width:680px){.stats{grid-template-columns:1fr;gap:0}section,details,header,.stat{padding:16px}.stat b{font-size:26px}td,th{padding:8px 5px}}
@media print{body{background:white}main{width:100%;margin:0}header{background:white;color:#193743}header small,header p{color:#193743}tr,.stat{break-inside:avoid}}
"""


def table(head,rows):
    return ('<div class="scroll"><table><thead><tr>'+''.join(f'<th>{v}</th>' for v in head)+
            '</tr></thead><tbody>'+''.join('<tr>'+''.join(f'<td>{v}</td>' for v in r)+'</tr>' for r in rows)+
            '</tbody></table></div>')


def score(row):
    return f"{row['passed']}/{row['attempts']}"


def measures(pair):
    old,new=pair['before'],pair['after']
    if not old:
        return '<p>No matching passes.</p>'
    specs=[('Mean absolute distance error','mean_flight_mae_m',' m'),
           ('Median flight error','median_flight_mae_m',' m'),
           ('Follow time entirely within 50–60 m','supported_percent','%'),
           ('Sustained airspeed shortfall','speed_shortfall_s',' s'),
           ('Smallest measured distance from test post','minimum_obstacle_m',' m')]
    rows=[(label,f'{old[key]:.2f}{unit}',f'{new[key]:.2f}{unit}') for label,key,unit in specs]
    return (f'<p>Distance error fell in {pair["improved"]} of {len(pair["ids"])} paired passes.</p>'+
            table(['Measure','5.6','5.7 B'],rows))


def cases(old,new):
    before={r['id']:r for r in old}
    def show(row):
        return f"{row['mae_m']:.2f}" if row['outcome']=='PASS' else '<b class="fail">Failed</b>'
    rows=[]
    for r in new:
        if r['id'] not in before:
            continue
        a=before[r['id']]
        change=f"{r['mae_m']-a['mae_m']:+.2f}" if a['outcome']==r['outcome']=='PASS' else '—'
        rows.append((r['id'],q.prior.CASES[r['id']]['group'].title(),show(a),show(r),change))
    return table(['Case','Scenario','5.6 error (m)','5.7 B error (m)','Change (m)'],rows)


def render():
    report=q.read(q.ARCHIVE)
    study=q.summarize(report)
    if study!=report['summary']:
        raise ValueError('Flight report changed')
    counts=study['counts']
    grid=grid57.summarize(grid57.BASE)
    if grid!=q.read(grid57.BASE/'summary.json'):
        raise ValueError('Software checks changed')
    clips=clips57.verify(q.read(HERE/'clips57.json'))
    all_clips=clips['all_flights']
    wind=counts['winds57b']
    continuity=q.read(HERE/'continuity57.json')
    phases=report['trials']
    reference=q.read(q.REFERENCE)['trials']['follow56d']
    controls=q.totals(reference)
    stats=[(score(study['final_development']),'Difficult PX4 missions','Same cases as the 5.6 comparison'),
           (score(study['final_separate']),'Separate PX4 missions','Twelve additional scenarios'),
           (score(wind),'Wind and return missions','Five profiles and three exercises')]
    page=['<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">',
          '<title>Raptor Bench 5.7 · Flight study</title><style>',CSS,'</style><main>',
          '<header><small>RAPTOR BENCH &nbsp; / &nbsp; 5.7 DEVELOPMENT</small><h1>How long was the bird in range?</h1>',
          '<p>Fixed-wing PX4 simulation with synthetic bird observations. These tests use a 55 m goal and a 5 m tolerance. No physical aircraft or camera was tested.</p></header>',
          '<div class="stats">'+''.join(f'<div class="stat"><strong>{label}</strong><b>{value}</b><small>{detail}</small></div>' for value,label,detail in stats)+'</div>',
          '<section><h2>Continuous observation in the wind tests</h2>',
          f'<p>Across {all_clips["flights"]} tracking missions, <b>{all_clips["clips"]} segments of at least five seconds</b> covered {all_clips["qualified_s"]:.1f} of {all_clips["active_s"]:.1f} survey seconds. All ten flights had at least one segment.</p>',
          table(['Exercise','Segments','Seconds','Share of survey'],
                [(title,clips[m]['clips'],f"{clips[m]['qualified_s']:.1f}",f"{clips[m]['share_percent']:.2f}%")
                  for m,title in [('weak_track','Interrupted tracking'),('vertical','Vertical avoidance'),('all_flights','Combined')]]),
          '<p class="rule">The clock includes searching, diversion and tracking gaps. The five Return tests had no bird to observe. No actual footage was recorded.</p></section>',
          '<section><h2>Distance during the difficult missions</h2>',
          f'<p>The baseline passed {score(controls)}. The final candidate passed {score(study["final_development"])}. Only cases that passed both versions contribute to the distance comparison.</p>',
          measures(study['development']),
          '<p class="rule">The time measure includes an interval only if the entire reported uncertainty range fits inside the band at both ends. Distance error uses the simulated reference. Search and diversion time are excluded.</p></section>',
          '<details><summary>Inspect all 38 difficult flights</summary>',cases(reference,phases['batch57b']),'</details>',
          '<section><h2>Separate comparison</h2>',
          '<p>These 12 cases were reserved from the development set. They use the same simulator and include weather, surface, airframe and mixed conditions.</p>',
          measures(study['separate']),'</section>',
          '<details><summary>Inspect all 12 additional flights</summary>',cases(phases['paired57old'],phases['batch57b']),'</details>',
          '<section><h2>Unresolved checks on the final candidate</h2>']
    for r in phases['batch57b']+phases['winds57b']:
        if r['outcome']=='PASS':
            continue
        label=str(r['id']) if 'id' in r else r['mode']+' / '+r['wind']
        issue=r.get('problem') or r.get('error') or r['outcome']
        page.append(f'<p class="note"><b>{escape(label)}</b> · {escape(issue)}<small>{escape(r.get("last_phase") or "No final phase")}</small></p>')
    page.extend(['<h3>What happened on the repeats?</h3>',
                 table(['Case','5.6 passes','5.7 B passes'],
                       [(i,score(study['repeated_pairs']['trial56d'][i]),
                         score(study['repeated_pairs']['trial57b'][i])) for i in ['59','767']]),
                 '<p>Both versions could lose a route after the scripted ambiguity in case 767. Visual tracking had resumed, but the planner still held a previous position. The five ground fault checks prevented takeoff.</p>',
                 '<p>Earlier revision A and repeat flights are reported separately in the attempt records. No failed result was replaced by a repeat.</p></section>',
                 '<section><h2>Software checks</h2>',
                 f'<p>{grid["passed"]:,} of {grid["attempts"]:,} exercises passed. These include short geometric simulations and fault injections, separate from the PX4 missions above.</p>'])
    rows=[]
    for name,title in zip(grid57.GROUPS,TITLES):
        g=grid['groups'][name]
        bar=f'<div class="bar" aria-hidden="true"><i style="width:{100*g["passed"]/g["attempts"]:.2f}%"></i></div>'
        rows.append([title,score(g),g['attempts']-g['passed'],bar])
    page.extend([table(['Exercise','Passed','Failed','Pass share'],rows),
                 '<p class="note">In the combined test, supplying perfect continuity information about the same synthetic bird changed '
                 f'{continuity["transitions"].get("FAIL_to_PASS",0)} failures into passes. Real observations do not provide this guarantee. These extra runs are excluded from the score.</p></section>',
                 '<section><h2>What to check next</h2><p>Repeat difficult cases with recorded telemetry, test identification after an interruption, then compare the aircraft model with measured lift, thrust, power and payload.</p>',
                 '<p>In the app, use <b>Analysis → Flight review</b> to set the required observation length and inspect why a recording stopped qualifying.</p></section></main></html>'])
    return '\n'.join(page)+'\n'


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check',action='store_true')
    if parser.parse_args().check:
        if OUTPUT.read_text(encoding='utf-8')!=render():
            raise SystemExit('Flight study is out of date')
        print('Dashboard matches.')
    else:
        print(render(),end='')
