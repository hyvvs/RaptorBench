"""Generate and verify a local PX4 study, with a replay of every measured crossing."""
import argparse
from html import escape
import json
from pathlib import Path
import sys

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
import campaign60 as main
import trials60 as trials
import paths60
from brief59 import CSS, table, fmt
from brief58 import WIND, bar

OUTPUT=HERE/'Flight_study60.html'
STYLE=CSS+"""
#map{display:block;width:100%;margin:12px auto;background:#f3f7f6;border-radius:10px}
.controls{display:flex;align-items:center;gap:12px;flex-wrap:wrap;margin:12px 0}
#run,button{padding:7px 10px;font:inherit;border:1px solid #9faeae;background:white;
  border-radius:7px;color:inherit;max-width:100%;cursor:pointer}
#when{accent-color:#08675f;width:100%;cursor:pointer}
#apart{margin-left:auto;font-weight:650}output,#timing{font-variant-numeric:tabular-nums}
#verdict{font-weight:650}.controls button:hover{background:#e8f4f3}
:focus-visible{outline:3px solid #079484;outline-offset:3px}
#flight small{margin:8px 0}#flight summary{font-weight:700}
td .fail,td .pass{font-weight:600}
@media print{.controls button,#when,nav{display:none}section{break-inside:auto}}
"""
VIEWER="""
<section id="flight"><h2>Replay the measured flight</h2>
<p>Select a crossing and move the time slider. The aircraft flies from left to right.
The orange point moves across the incoming course. Its ring marks the 4 m test margin.</p>
<div class="controls"><label for="run">PX4 recording</label><select id="run"></select></div>
<p id="verdict" aria-live="polite"></p>
<svg id="map" xmlns="http://www.w3.org/2000/svg" role="img" aria-label="Plan view of the aircraft and moving point, with a ten metre square grid">
<defs><pattern id="ten" width="10" height="10" patternUnits="userSpaceOnUse">
<path d="M10 0H0V10" fill="none" stroke="#c5dad6" stroke-width=".22"/></pattern></defs>
<rect id="grid" fill="url(#ten)"/>
<line id="axis" stroke="#728990" stroke-width=".18" stroke-dasharray="1.2 1.2"/>
<line id="obstaclePath" x1="43" x2="43" stroke="#c57642" stroke-width=".33" stroke-dasharray=".8 .65"/>
<polyline id="recording" fill="none" stroke="#a9c5be" stroke-width=".45"/>
<polyline id="flown" fill="none" stroke="#087666" stroke-width=".54"/>
<line id="distance" stroke="#162d3e" stroke-width=".18" stroke-dasharray=".6 .45"/>
<g id="contact"><circle r="4" fill="#ec7c3220" stroke="#b94e15" stroke-width=".22"/>
<circle r=".9" fill="#b44912"/></g>
<path id="plane" d="M2.4 0L-1.6 -1.6L-.85 0L-1.6 1.6Z" fill="#075a53" stroke="#fff" stroke-width=".15"/>
</svg>
<div class="controls"><output id="readout" for="when"></output><output id="apart" for="when"></output></div>
<input type="range" min="0" step="any" id="when" aria-label="Time after crossing appears">
<div class="controls"><button type="button" id="begin">Start of recording</button><button type="button" id="jump">Closest approach</button></div>
<small id="timing"></small>
<small>Each square is 10 m. The darker line shows the path up to the selected time.
The lighter line shows the remaining recorded path. The aircraft symbol has an exaggerated size.
Positions interpolate between simulator ground-truth fixes. An early stop leaves the rest of the encounter unknown.</small>
<noscript>The replay needs local JavaScript. All scores and failures are also tabulated below.</noscript>
</section>
"""


def distinct(rows,dev,study):
    # Missing campaign logs remain failures in the original audit.
    logs=[r['ulog_sha256'] for r in rows if r['ulog_sha256']]
    logs.extend(trials.logset(dev))
    logs.extend(trials.logset(study))
    main.check(len(logs)==len(set(logs)),'Flight reused across studies')
    return len(logs)


def direction(r):
    return 'Right to left' if r['case']['side']<0 else 'Left to right'


def issue(r):
    if trials.verified(r):
        return 'Verified'
    return (r['problem'] or r['audit_error'] or 'Incomplete avoidance evidence').removeprefix('ValueError: ')


def replay(study,tracks):
    payload=[]
    for key,rows in sorted(study['crossings'].items()):
        for r in rows:
            pts=tracks[r['ulog_sha256']]
            if not pts:
                continue
            c=r['case']
            ok=trials.verified(r)
            name=f"{c['id']} • {WIND[c['wind']]} • {direction(r)} • Run {key[-1]}"
            label=name+(' • Pass' if ok else ' • Failed')
            verdict=(f"Verified crossing with {r['review']['minimum_m']:.2f} m minimum separation."
                     if ok else 'Unverified. '+issue(r))
            times='  ·  '.join(f"{name} {fmt(r['events'].get(field),3)} s" for name,field in (
                ('First echo','echo_s'),('PX4 course','px4_course_s'),('Motion veto','motion_veto_s')))
            payload.append(dict(label=label,points=pts,straight=r['fixture']['straight_s'],side=c['side'],
                                closest=r['review']['closest_s'] if r['review'] else None,
                                passed=ok,outcome=verdict,timing=times))
    script=(HERE/'replay60.js').read_text()
    encoded=json.dumps(payload,separators=(',',':'),allow_nan=False).replace('<','\\u003c')
    return VIEWER+'<script type="application/json" id="tracks">'+encoded+'</script><script>'+script+'</script>'


def comparisons(study):
    out=[]
    for i,case in trials.SCHEDULE.items():
        runs=[next(r for r in group if r['case']['id']==i)
              for _,group in sorted(study['crossings'].items())]
        values=[f'<span class="pass">{r["review"]["minimum_m"]:.2f} m</span>' if trials.verified(r)
                else '<span class="fail">Failed</span>' for r in runs]
        out.append([i,WIND[case['wind']],direction(runs[0]),*values,
                    str(study['summary']['by_case'][str(i)]['verified'])+' / 3'])
    return table(['Case','Wind','Point motion','Run 1','Run 2','Run 3','Verified'],out)


def wind_table(summary):
    data=[]
    flights=dict(summary,passed=summary['flight_passes'],attempts=summary['flight_attempts'])
    for k,item in list(summary['by_wind_kind'].items())+[('All flights',flights)]:
        pair=item['vs59']
        if not pair['distance_pairs']:
            continue
        a,b=pair['before'],pair['after']
        data.append([WIND.get(k,k.replace('field_','Seeded ').replace('_',' ')),
                     f"{pair['passed']} / {pair['attempts']}",pair['distance_pairs'],
                     fmt(a['mean_flight_mae_m'],3),fmt(b['mean_flight_mae_m'],3),
                     bar(a['supported_pct'],True),bar(b['supported_pct']),
                     fmt(a['recovery']['p95_s'],3),fmt(b['recovery']['p95_s'],3)])
    return table(['Wind','6.0 passed','Pairs','5.9 error (m)','6.0 error (m)','5.9 in band',
                  '6.0 in band','5.9 p95 (s)','6.0 p95 (s)'],data)


def render():
    summary=main.verify()
    rows=main.load_rows(main.DEFAULT)
    dev=trials.audit(trials.DEVELOPMENT,True)
    study=trials.audit(trials.REPEATS)
    tracks=paths60.verify(study,main.read(paths60.FILE))
    logs=distinct(rows,dev,study)
    primary=study['summary']['overall']
    current=summary['prior_failures']
    failed=[r for r in rows if r['outcome']!='PASS']
    lost=summary['vs59']['lost']
    groups=summary['by_group']
    recovery=summary['recovery']
    original={r['id']:r for r in dev['replays']['baseline60']}
    changed={r['id']:r for r in dev['replays']['probe60']}
    previous=main.read(main.HERE/'extra59.json')['summary']['crossings']['crossing']
    stats=[('Scheduled cases',summary['passed'],summary['attempts'],'5.9 passed 881 of 900'),
           ('Former failures passed',current['passed'],current['scheduled'],'On the new scheduled attempt'),
           ('Direct crossings verified',primary['verified'],primary['attempts'],'Three separate runs of ten cases')]
    return '\n'.join([
        '<!doctype html><html lang="en"><head><meta charset="utf-8">',
        '<meta name="viewport" content="width=device-width,initial-scale=1">',
        '<title>Raptor Bench 6.0 · PX4 flight study</title><style>',STYLE,'</style></head><body><main>',
        '<header><small>RAPTOR BENCH &nbsp; / &nbsp; 6.0 DEVELOPMENT</small><h1>PX4 flight study</h1>',
        '<p>Generic fixed-wing simulation · Synthetic Livox returns and camera measurements · No physical flight</p></header>',
        '<nav><a href="#flight">Replay</a><a href="#cross">Direct crossings</a><a href="#scheduled">Campaign</a><a href="#failures">Failures</a><a href="#wind">Wind and recovery</a></nav>',
        '<div class="stats">'+''.join(f'<div class="stat"><strong>{label}</strong><b>{k} / {n}</b><small>{note}</small></div>' for label,k,n,note in stats)+'</div>',
        f'<p class="note"><strong>Late crossings remain inconsistent.</strong> The 900 scheduled cases use a fixed post. The direct crossing flights below introduce a point 43 m ahead, moving across the path at 4 m/s. The previous controller verified {previous["verified"]} of {previous["attempts"]} at the same uncertainty.</p>',
        replay(study,tracks),
        '<section id="cross"><h2>Direct crossings</h2><p>Each verified cell gives the minimum measured distance. Verification requires more than 4 m clearance, evidence of the echo and the motion check, a matching PX4 avoidance course, resumed following and a passing mission.</p>',
        comparisons(study),
        '<h3>Unverified crossings</h3>',
        table(['Case','Run','Recorded (s)','First PX4 turn (s)','Reason'],
              [[r['case']['id'],key[-1],fmt((tracks[r['ulog_sha256']] or [[None]])[-1][0],3),
                fmt(r.get('events',{}).get('px4_course_s'),3),escape(issue(r))]
               for key,group in sorted(study['crossings'].items()) for r in group if not trials.verified(r)]),
        '</section><section id="scheduled"><h2>Scheduled campaign</h2>',
        f'<p>{summary["flight_passes"]} of {summary["flight_attempts"]} flights passed. {summary["landed"]} flights landed and disarmed. The remaining {summary["ground_attempts"]} tests in the schedule challenged the launch checks on the ground.</p>',
        table(['Group','Cases','5.9 passed','6.0 passed','Gained','Lost'],
              [[k.capitalize(),v['attempts'],v['vs59']['prior_passed'],v['passed'],
                len(v['vs59']['gained']),len(v['vs59']['lost'])] for k,v in groups.items()]),
        f'<p>{len(lost)} cases passed in 5.9 and failed in 6.0. All 19 previous failures passed one separate replay on unchanged 5.9. The individual outcomes vary from run to run.</p></section>',
        '<details><summary>Inspect the 19 former failures</summary>',
        table(['Case','5.9 failure','5.9 repeat','6.0 repeat','6.0 campaign'],
              [[r['id'],escape(r['prior_problem'] or '—'),original[r['id']]['outcome'],
                changed[r['id']]['outcome'],r['outcome']] for r in current['cases']]),
        '</details>',f'<details id="failures" open><summary>All {len(failed)} scheduled failures in 6.0</summary>',
        table(['Case','Group','Wind','5.9 result','Landed','Reason'],
              [[r['id'],r['group'],escape(str(main.prior.wind_profile(r) or '—')),
                'FAIL' if r['id'] in original else 'PASS','Yes' if r['landed'] else 'No',
                escape(str(r['problem'] or r['outcome']))] for r in failed]),
        '</details><section id="wind"><h2>Distance and recovery</h2>',
        '<p>Each error is the average, across shared tracking passes, of the absolute deviations from 55 m during following. In-band time requires the full distance interval inside 50–60 m. Only expansion flights have that timing data. Recovery p95 is the 95th percentile of time to resume following after visual ambiguity.</p>',
        wind_table(summary),
        f'<p>Across all passing tracking flights in 6.0 there were {recovery["count"]:,} recoveries. They took {fmt(recovery["mean_s"],3)} s on average and at most {fmt(recovery["max_s"],3)} s.</p>',
        '<p>The simulator commanded the landing aim 1.4 m earlier. The contact and final stop are still measured from the original point.</p></section>',
        f'<small>Verified {logs:,} distinct log identifiers across the campaign, 99 development trials and 30 crossing repeats. This offline reader sends no commands.</small>',
        '</main></body></html>',''])


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--check',action='store_true')
    args=cli.parse_args()
    output=render().encode()
    if args.check:
        main.check(OUTPUT.read_bytes()==output,'Outdated page')
    else:
        OUTPUT.write_bytes(output)
