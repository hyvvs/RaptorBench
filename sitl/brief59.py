"""Local 5.9 campaign and extra trials dashboard. No remote assets."""
import argparse
from html import escape
import math
from pathlib import Path
import sys
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
import brief58
import campaign59 as main
import extra59 as extra
import sensing59, sensing58, warning_review59 as early

OUTPUT=HERE/'Flight_study59.html'
table=brief58.table
CSS=brief58.CSS+"""
.stats .stat{padding:18px}.note{background:#fcf4ec;padding:14px;border-radius:4px}
.note strong{color:#87451c}td.left{text-align:left}details td:last-child{text-align:left}
tr td:first-child{white-space:nowrap}h1{max-width:20ch}
a{color:#095e5c}.pill{font-weight:bold;font-variant-numeric:tabular-nums}
nav{display:flex;flex-wrap:wrap;gap:18px;margin:17px 6px 6px;font-size:.95em}
"""


def fmt(x,digits=2):
    return '—' if x is None else f'{x:,.{digits}f}'


def wind_table(report,kind):
    rows=[]
    for key,label in [*brief58.WIND.items(),('all','All five')]:
        both=report['wind'][key][kind]
        fresh=kind=='fresh'
        count=len(both['ids']) if fresh else both['paired_flights']
        a,b=both['before'],both['after']
        key='qualified_percent' if fresh else 'qualified_pct'
        rows.append([label,count,fmt(a and a['mean_flight_mae_m'],3),fmt(b and b['mean_flight_mae_m'],3),
                     brief58.bar(a and a[key],True),brief58.bar(b and b[key])])
    return table(['Wind','Pairs','5.8 error (m)','5.9 error (m)','5.8 clip share','5.9 clip share'],rows)


def overview(summary):
    rows=[]
    for k in main.sweep55.GROUPS:
        v=summary['by_group'][k]
        old=v['vs55']
        before,after=old['before'],old['after']
        rows.append([k.capitalize(),v['attempts'],old['prior_passed'],v['passed'],
                     f'<span class="bar" title="{v["passed"]} passed"><i style="width:{100*v["passed"]/v["attempts"]:.2f}%"></i></span>',
                     old['distance_pairs'],fmt(before and before['mean_flight_mae_m']),
                     fmt(after and after['mean_flight_mae_m'])])
    return table(['Group','Cases','5.5 pass','5.9 pass','5.9 share','Pairs','5.5 error (m)','5.9 error (m)'],rows)


def weather_table(rows):
    """Keep the seven seeded weather types separate from the five fixed profiles."""
    data=[r for r in rows if r['group'] in ('mixed','weather')]
    ref=main.baseline()
    result=[]
    for kind in sorted({r['wind_kind'] for r in data})+[None]:
        group=[r for r in data if kind is None or r['wind_kind']==kind]
        pair=main.paired(ref,group)
        a,b=pair['before'],pair['after']
        delays=sorted(d for r in group if r['outcome']=='PASS' for d in r['delays_s'])
        p95=delays[math.ceil(.95*len(delays))-1] if delays else None
        result.append([(kind or 'All seeded').capitalize(),f"{pair['passed']} / {len(group)}",
                       pair['distance_pairs'],fmt(a and a['mean_flight_mae_m']),
                       fmt(b and b['mean_flight_mae_m']),
                       brief58.bar(a and a['supported_pct'],True),brief58.bar(b and b['supported_pct']),
                       len(delays),fmt(p95,3)])
    return table(['Weather','5.9 pass','Pairs','5.5 error (m)','5.9 error (m)',
                  '5.5 in band','5.9 in band','Recoveries','95th percentile (s)'],result)


def different_runs(rows,data,warning):
    """A regression second review has no separate flight. All other logs must be unique."""
    logs=[r['ulog_sha256'] for r in rows]
    logs.extend(r['ulog_sha256'] for r in data['fresh'])
    logs.extend(r['log'] for k in ('probe','confirm') for r in data[k])
    logs.extend(r['log'] for group in data['crossings'].values() for r in group)
    logs.extend(r['ulog_sha256'] for r in warning['attempts'])
    main.check(len(logs)==len(set(logs))==985 and all(map(main.valid_hash,logs)),
               'Missing or repeated PX4 log across studies')


def render():
    summary=main.verify(main.DEFAULT)
    rows=main.load_rows(main.DEFAULT)
    extra_data=main.read(extra.EXTRA)
    trials=extra.summarize(extra_data,main.read(main.DEFAULT/'summary.json'))
    main.check(trials==extra_data['summary'],'Outdated wind comparison')
    sensor=main.read(sensing59.ARCHIVE)
    exercise=sensing59.summarize(sensing58,sensor)
    main.check(exercise==sensor['summary'],'Outdated scene results')
    def scoring(key,name):
        scores=exercise[key]
        return [name,*[str(scores[k]['outcomes'].get('complete',0))+' / '+str(scores['pairs'])
                       for k in ('before','after')],scores['after']['outcomes']['no route']]
    failures=[r for r in rows if r['outcome']!='PASS']
    warning=main.read(early.ARCHIVE)
    lead=early.summarized(warning)
    main.check(lead==warning['summary'],'Outdated advance warning results')
    different_runs(rows,extra_data,warning)
    primary=trials['crossings']['crossing']
    proved=sum(v['proved'] for v in primary['turns'].values())
    stats=[('Flights passed','flight_passes','flight_attempts','Includes launch and recovery'),
           ('Launches withheld','ground_passes','ground_attempts','Expected ground fault response'),
           ('All checks passed','passed','attempts','One scored attempt per case')]
    sections=['<!doctype html><html lang="en"><head><meta charset="utf-8">',
              '<meta name="viewport" content="width=device-width,initial-scale=1">',
              '<title>Raptor Bench 5.9 · PX4 campaign</title><style>',CSS,'</style></head><body><main>',
              '<header><small>RAPTOR BENCH &nbsp; / &nbsp; 5.9 DEVELOPMENT</small><h1>PX4 flight results</h1>',
              '<p>Generic fixed-wing simulation · Synthetic range and camera inputs · No hardware or video evaluation</p></header>',
              '<nav><a href="#cross">Moving obstacles</a><a href="#wind">Wind</a><a href="#cases">Campaign</a><a href="#failures">Failures</a></nav>',
              '<div class="stats">'+''.join(f'<div class="stat"><strong>{label}</strong><b>{summary[k]} / {summary[n]}</b><small>{note}</small></div>' for label,k,n,note in stats)+'</div>',
              f'<p class="note"><strong>Direct crossings remain unresolved.</strong> In a separate challenge, {primary["verified"]} of 10 PX4 flights verified a moving-obstacle pass at the original uncertainty setting. The 900 scheduled cases use a fixed post for lateral avoidance.</p>',
              '<section id="cross"><h2>Moving obstacles</h2>',
              '<p>In short geometric exercises, returning toward the original survey course after a diversion helped recover the view. The aircraft still rejected the same 47 routes.</p>',
              table(['Geometry tests','5.8 finished','5.9 finished','5.9 no route'],
                    [scoring('crossing_4.7','Late crossings'),scoring('original','Original set including late crossings'),
                     scoring('shifted','Different times and speeds')]),
              '<h3>Extra PX4 crossing flights</h3>',
              '<p>A point appeared 43 m ahead and moved across the unturned path at the expected arrival time. Each set covered five winds and both crossing directions.</p>',
              table(['Assumption','Attempts','Point appeared','Avoidance started','No route after appearance','Verified'],
                    [[label]+[trials['crossings'][k][metric] for metric in ('attempts','appeared','started_avoidance','refused_after_appearance','verified')]
                     for k,label in [('crossing','1 m baseline'),('crossing50','0.50 m'),('crossing25','0.25 m'),('aligned','1 m, midpoint pose')]]),
              f'<p>For {proved} baseline refusals the projected obstacle and clearance margin covered every turn at the final pose under the model. A refusal cannot establish what would happen afterward.</p>',
              '<h3>Would earlier warning help?</h3>',
              f'<p>In a separate experiment the crossing was placed three seconds farther along the original course. {lead["advance"]["passed"]} of 10 flights passed with a simulated warning stream compared with {lead["standard"]["passed"]} of 10 without it. All passes were in one crossing direction. This experiment requires information beyond the assumed scanner range.</p></section>',
              '<section id="wind"><h2>How much study time stayed in range?</h2>',
              '<p>Distance error is the average per-flight absolute deviation from the 55 m test goal during following. Clip share counts continuous observations lasting at least five seconds with the full reported distance interval inside 50–60 m, divided by all active survey time.</p>',
              '<h3>Standard tracking and vertical avoidance</h3><small>Three repetitions of the ten tracking flights. Each is paired with the corresponding 5.8 reference. Search-only flights have no bird to measure.</small>',
              wind_table(trials,'standard'),'<h3>Additional 15 seeded wind scenarios</h3><small>Same seeds as the 5.8 follow-up. Both versions must pass for a pair to enter either table.</small>',
              wind_table(trials,'fresh'),'</section>',
              '<section id="cases"><h2>All 900 scheduled cases</h2>',
              f'<p>{summary["landed"]} flights reached confirmed landing and disarm. Of those, {summary["failed_after_landing"]} failed another check. Green shows the share passing. Distance compares only shared tracking passes against the last full campaign.</p>',
              overview(summary),
              '<h3>How did changing weather affect tracking?</h3>',
              '<p>The weather and mixed groups cover 350 flights. Distance and time compare tracking passes from both full campaigns. Time in band counts all supported intervals inside 50–60 m during following, even those shorter than five seconds. This differs from clip share above.</p>',
              weather_table(rows),
              '<small>Recovery counts and times include all 5.9 passes in these groups. The 95th percentile uses the nearest rank across individual interruptions. The final table lists unresolved flights separately.</small>',
              '<h3>Recovery after an interruption</h3>',
              f'<p>Across {summary["tracking_passes"]} passing tracking flights in the full campaign, {summary["recoveries"]:,} recoveries took {fmt(summary["mean_recovery_s"])} s on average. The longest took {fmt(summary["longest_recovery_s"])} s. Recovery means returning to the following state after scripted visual ambiguity.</p>',
              f'<p>Case 767 passed {trials["confirm"]["passed"]} of five additional runs on the final controller. The separate preliminary version passed {trials["probe"]["passed"]} of five. Neither set changes the 900-case score.</p></section>',
              f'<details id="failures" open><summary>Inspect all {len(failures)} failed checks</summary>',
              table(['Case','Group','Wind','Landed','First failure'],
                    [[r['id'],r['group'],escape(str(r['wind_kind'] or '—')),
                      '—' if r['group'] in main.GROUND else 'Yes' if r['landed'] else 'No',
                      escape(str(r['problem'] or r['outcome']))] for r in failures]),
              '</details><small>Raptor Bench · Local report · No connection to a flight controller</small></main></body></html>']
    return '\n'.join(sections)+'\n'


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--check',action='store_true')
    if cli.parse_args().check:
        if OUTPUT.read_text(encoding='utf-8')!=render():
            raise SystemExit('Dashboard changed')
        print('Dashboard verified')
    else:
        print(render(),end='')
