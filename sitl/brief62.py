"""Verify the two PX4 studies and build a single offline 6.2 reader."""
import argparse
from html import escape
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import campaign62 as main
import trials62 as trials
import paths60
from brief60 import STYLE, VIEWER, WIND, bar, comparisons, direction, fmt, issue, table

OUTPUT = HERE / 'Flight_study62.html'
CSS = STYLE + """
#run{flex:1;min-width:0}#flight .controls label{font-weight:600}
.stat strong{display:block;font-size:.95em}.stats .stat b{line-height:1.55}
.pair{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:12px}
.pair article{border:1px solid #d6e5df;border-radius:12px;padding:14px;background:#f8faf9}
.pair strong{display:block;margin-bottom:4px}.pair p{margin:0}
.failures{padding:0;list-style:none;margin:0}.failures li{padding:12px 0}
.failures li+li{border-top:1px solid #dfe7e5}.failures p{margin:3px 0}
.failures small{margin-top:5px}.failures,.pair,#verdict{overflow-wrap:anywhere}
#wind-scores td,#wind-scores th{white-space:nowrap}#wind-scores tr:nth-child(-n+2){background:#eff6f4}
#cases .scroll{max-height:62vh}#cases th{position:sticky;top:0;background:#eff6f4}
#cases tr:nth-child(even){background:#f7faf8}#cases td:last-child{text-align:right}
#cases td{white-space:nowrap}details[open] summary{margin-bottom:10px}
@media(max-width:680px){
  .pair{grid-template-columns:1fr}#run{flex:0 0 100%;width:100%;font-size:16px}
  .stat strong{font-size:.92em}.stats .stat b{font-size:24px;line-height:1.25}
  .stats .stat{padding:13px 15px}.stat small{font-size:13px}
  #wind-scores th,#wind-scores td{font-size:14px;padding:8px 6px}
  #flight .controls{gap:8px}#flight button{flex:1 1 43%;padding:8px 3px}
}
"""


def delta(now, then):
    n = now - then
    tone = 'pass' if n > 0 else 'fail' if n < 0 else ''
    return f'<span class="{tone}">{n:+d}</span>' if n else '0'


def result(ok):
    return '<span class="pass">Pass</span>' if ok else '<span class="fail">Failed</span>'


def wind_name(key):
    return escape(WIND.get(key, (key or '—').replace('field_', 'Seeded ').replace('_', ' ')))


def replay(study, tracks):
    # Use the original viewer and its compact trace format. Keep the picker
    # short enough for a phone and show direction with the selected recording.
    payload = []
    for key, row in trials.index(study).items():
        pts = tracks[row['ulog_sha256']]
        if not pts:
            continue
        c = row['case']
        ok = trials.verified(row)
        label = f"{c['id']} · Run {key.split('/')[0][-1]} · {WIND[c['wind']]} · " + ('Pass' if ok else 'Failed')
        verdict = (f"Verified crossing with {row['review']['minimum_m']:.2f} m minimum separation."
                   if ok else 'Unverified. ' + issue(row))
        times = [direction(row)]
        for field, name in [('echo_s', 'First echo'), ('px4_course_s', 'PX4 course'),
                            ('motion_veto_s', 'Motion veto')]:
            value = row.get('events', {}).get(field)
            times.append(name + (' —' if value is None else f' {value:.3f} s'))
        payload.append(dict(label=label, points=pts, straight=row['fixture']['straight_s'],
                            side=c['side'], closest=row['review']['closest_s'] if row['review'] else None,
                            passed=ok, outcome=verdict, timing='  ·  '.join(times)))
    if not payload:
        return '<section id="flight"><h2>Replay</h2><p>No recorded encounters.</p></section>'
    encoded = json.dumps(payload, separators=(',', ':'), allow_nan=False).replace('<', '\\u003c')
    return (VIEWER.replace('also tabulated below', 'also shown on this page') +
            '<script type="application/json" id="tracks">' + encoded + '</script><script>' +
            (HERE / 'replay60.js').read_text() + '</script>')


def crossings(study, tracks):
    scores = study['summary']
    pairs = scores['vs61']
    index = trials.index(study)
    focus, failed, winds = [], [], []
    for key in ('tail', 'head', 'cross', 'gust', 'calm'):
        data = scores['by_wind'][key]
        a, b = [data[version]['verified'] for version in ('before', 'after')]
        winds.append([WIND[key], f'{a}/6', f'{b}/6', delta(b, a)])
    for key, row in index.items():
        name = f"{WIND[row['case']['wind']]} · {row['case']['id']} · Run {key.split('/')[0][-1]}"
        ok = trials.verified(row)
        if key in trials.FAILED_61:
            outcome = (f'Passed with {row["review"]["minimum_m"]:.2f} m minimum separation.'
                       if ok else 'Failed again. ' + escape(issue(row)))
            tone = 'pass' if ok else 'fail'
            focus.append(f'<article><strong>{name}</strong><p class="{tone}">{outcome}</p></article>')
        if not ok:
            pts = tracks[row['ulog_sha256']]
            elapsed = f'{pts[-1][0]:.3f} s recorded' if pts else 'No recorded interval'
            failed.append(f'<li><strong>{name}</strong><p>{escape(issue(row))}</p>'
                          f'<small>{direction(row)} · {elapsed}</small></li>')
    shifts = paths60.flown(study, tracks)
    primary = scores['overall']
    separation = (f'On verified passes, minimum separation ranged from {primary["minimum_m"]:.2f} '
                  f'to {primary["maximum_m"]:.2f} m. Sideways displacement at closest approach '
                  f'ranged from {min(shifts):.2f} to {max(shifts):.2f} m, measured positive in the '
                  'direction of point motion.' if shifts else 'No verified passes.')
    return '\n'.join([
        '<section id="cross"><h2>Direct crossings by wind</h2>',
        '<p>A point appears 43 m ahead and moves across the initial ground track at 4 m/s. '
        'Each wind profile has three attempts in each direction.</p>',
        '<div id="wind-scores">' + table(['Wind', '6.1', '6.2', 'Change'], winds) + '</div>',
        '<h3>Two crossings that failed in 6.1</h3>',
        '<div class="pair">' + ''.join(focus) + '</div>',
        f'<p>Previously failed attempts now passing <strong>{len(pairs["gained"])}</strong> · '
        f'Previous passes now failing <strong>{len(pairs["lost"])}</strong></p>',
        '<p>Each comparison matches the wind, direction and run number. Each flight starts afresh.</p>',
        '<h3>All unverified crossings in 6.2</h3><ul class="failures">' + ''.join(failed) + '</ul>'
        if failed else '<p class="pass">All 30 crossings verified.</p>',
        '<details><summary>Each crossing and its measured separation</summary>',
        f'<p>{separation}</p>',
        '<p>Verification requires more than 4 m clearance, a matching echo, a motion veto, '
        'a matching PX4 avoidance course before closest approach, resumed following and a passing mission. '
        'Each green cell gives the minimum measured distance.</p>',
        comparisons(study), '</details></section>', replay(study, tracks)])


def scheduled(summary, rows):
    old = summary['prior_failures']
    before = {r['id'] for r in old['cases']}
    failures, cases = [], []
    for r in rows:
        prior = r['id'] not in before
        passed = r['outcome'] == 'PASS'
        ground = r['group'] in main.GROUND
        name = escape(r['group'].capitalize())
        wind = wind_name(main.prior.wind_profile(r))
        if not passed:
            reason = escape((r['problem'] or r['outcome']).removeprefix('ValueError: '))
            end = 'Ground test' if ground else 'Landed and disarmed' if r['landed'] else 'No confirmed landing'
            failures.append(f'<li><strong>Case {r["id"]} · {name}</strong>'
                            f'<p>{reason}</p><small>{end} · 6.1 {result(prior)}</small></li>')
        cases.append([r['id'], name, wind, result(prior), result(passed),
                      '—' if ground else 'Yes' if r['landed'] else 'No',
                      fmt(r['range_mae_m']), fmt(r['stop_m'])])
    return '\n'.join([
        '<section id="scheduled"><h2>Scheduled campaign</h2>',
        f'<p>{summary["flight_passes"]} of {summary["flight_attempts"]} flight attempts passed. '
        f'{summary["landed"]} flights landed and disarmed. The launch checks passed '
        f'{summary["ground_passes"]} of {summary["ground_attempts"]} ground challenges. '
        'The obstacle tests here use a stationary post. Moving crossings are scored separately.</p>',
        table(['Group', 'Cases', '6.1 passed', '6.2 passed', 'Gained', 'Lost'],
              [[k.capitalize(), v['attempts'], v['vs61']['prior_passed'], v['passed'],
                len(v['vs61']['gained']), len(v['vs61']['lost'])] for k, v in summary['by_group'].items()]),
        f'<p>Of {old["scheduled"]} previous failures, {old["passed"]} passed this time. '
        f'Previously passing cases now failing <strong>{len(summary["vs61"]["lost"])}</strong>.</p>',
        '<details><summary>Previous failures and their new grades</summary>',
        table(['Case', '6.1 failure', '6.2 result'],
              [[r['id'], escape((r['prior_problem'] or '—').removeprefix('ValueError: ')),
                result(r['outcome'] == 'PASS')] for r in old['cases']]),
        '</details></section>',
        f'<section id="failures"><h2>Scheduled failures in 6.2 · {len(failures)}</h2>',
        '<ul class="failures">' + ''.join(failures) + '</ul>' if failures else '<p>All scheduled cases passed.</p>',
        '</section><details id="cases"><summary>All 900 scheduled cases</summary>',
        '<p>Landing confirmation is separate from the grade. A dash indicates a measure that is '
        'unavailable or does not apply.</p>',
        table(['Case', 'Group', 'Wind', '6.1', '6.2', 'Landed', 'Range error (m)', 'Stop error (m)'], cases),
        '</details>'])


def performance(summary):
    data = []
    for key, group in [*summary['by_wind_kind'].items(), ('All flights', summary)]:
        pair = group['vs61']
        if not pair['distance_pairs']:
            continue
        a, b = pair['before'], pair['after']
        data.append([wind_name(key), pair['distance_pairs'], fmt(a['mean_flight_mae_m'], 3),
                     fmt(b['mean_flight_mae_m'], 3), bar(a['supported_pct'], True),
                     bar(b['supported_pct']), fmt(a['recovery']['p95_s'], 3),
                     fmt(b['recovery']['p95_s'], 3)])
    recovery = summary['recovery']
    landings = summary['vs61']['landings']
    landing_rows = []
    for key, label in [('contact_m', 'Contact error (m)'), ('stop_m', 'Stop error (m)'),
                       ('slide_m', 'Slide (m)'), ('down_10cm_mps', 'Descent at 10 cm (m/s)')]:
        a, b = landings['before'][key], landings['after'][key]
        landing_rows.append([label, fmt(a.get('mean'), 3), fmt(b.get('mean'), 3),
                             fmt(b.get('p95'), 3), fmt(b.get('max'), 3)])
    return '\n'.join([
        '<section id="wind"><h2>Distance and recovery</h2>',
        '<p>Only cases that passed in both versions enter this comparison. Error is the mean of each '
        'flight’s average absolute deviation from 55 m during following. In-band time requires the entire '
        'distance interval inside 50–60 m and is available for expansion flights only. Recovery p95 is '
        'the 95th percentile of time to resume following after visual ambiguity.</p>',
        table(['Wind', 'Pairs', '6.1 error (m)', '6.2 error (m)', '6.1 in band',
               '6.2 in band', '6.1 p95 (s)', '6.2 p95 (s)'], data),
        f'<p>All passing tracking flights in 6.2 recorded {recovery["count"]:,} recoveries. '
        f'They took {fmt(recovery["mean_s"], 3)} s on average and at most {fmt(recovery["max_s"], 3)} s.</p>',
        '</section><section id="landing"><h2>Landing</h2>',
        f'<p>Both versions used the same reference mark. These {landings["pairs"]} shared passes '
        'have complete landing measurements.</p>',
        table(['Measure', '6.1 mean', '6.2 mean', '6.2 p95', '6.2 maximum'], landing_rows), '</section>'])


def supplementary(study, candidate, marker):
    scores = candidate['summary']
    winds = []
    for key in ('tail', 'head', 'cross', 'gust', 'calm'):
        a, b = [v['summary']['by_wind'][key]['after']['verified'] for v in (study, candidate)]
        winds.append([WIND[key], f'{a}/6', f'{b}/6', delta(b, a)])
    missed = [f'<li>Run {k[5]} · {r["case"]["id"]} · {escape(issue(r))}</li>'
              for k, r in trials.index(candidate).items() if not trials.verified(r)]
    return '\n'.join([
        '<section id="extra"><h2>Separate experiments</h2>',
        '<p>These tests used different software. They do not replace any flight above.</p>',
        f'<h3>Longer turn preference · {scores["overall"]["verified"]}/30</h3>',
        '<p>The candidate can favour the initial avoidance turn for up to 2.45 seconds. '
        'It used the same scanner settings and crossing schedule. The 900 scheduled cases used the '
        'original 6.2 controller, with a 2.10 second maximum.</p>',
        table(['Wind', '6.2', 'Candidate', 'Change'], winds),
        '<ul class="failures">' + ''.join(missed) + '</ul>' if missed else '',
        '<details><summary>Candidate clearance by flight</summary>', comparisons(candidate), '</details>',
        f'<h3>PX4 landing marker · {marker["passed"]}/{marker["attempts"]}</h3>',
        '<p>This simulator build skipped a redundant navigation update at the landing marker. '
        'It left the actual approach and landing commands intact. Only cases 532, 533 and 773 '
        'used it in this separate test. The earlier altitude conflict in 773 occurred at a different '
        'stage and is outside this change.</p></section>'])


def page(summary, rows, study, tracks, count, experiments):
    scores = study['summary']
    tail = scores['by_wind']['tail']
    stats = [('Scheduled cases passed', summary['passed'], summary['attempts'], summary['vs61']['prior_passed']),
             ('Direct crossings verified', scores['overall']['verified'], 30, scores['vs61']['prior_verified']),
             ('Tailwind crossings verified', tail['after']['verified'], 6, tail['before']['verified'])]
    return '\n'.join([
        '<!doctype html><html lang="en"><head><meta charset="utf-8">',
        '<meta name="viewport" content="width=device-width,initial-scale=1">',
        '<title>Raptor Bench 6.2 · PX4 flight study</title><style>', CSS, '</style></head><body><main>',
        '<header><small>RAPTOR BENCH &nbsp; / &nbsp; 6.2</small><h1>PX4 flight study</h1>',
        '<p>Fixed-wing simulation with synthetic Livox and camera measurements. No hardware flights.</p></header>',
        '<nav><a href="#cross">Direct crossings</a><a href="#flight">Replay</a><a href="#scheduled">Campaign</a>'
        '<a href="#failures">Failures</a><a href="#cases">All 900 cases</a>'
        '<a href="#wind">Distance and recovery</a><a href="#landing">Landing</a><a href="#extra">Experiments</a></nav>',
        '<div class="stats">' + ''.join(f'<div class="stat"><strong>{label}</strong><b>{k} / {n}</b>'
        f'<small>6.1 · {old} / {n} &nbsp; Change {delta(k, old)}</small></div>' for label, k, n, old in stats) + '</div>',
        crossings(study, tracks), scheduled(summary, rows), performance(summary), experiments,
        f'<small>{count:,} distinct PX4 log identifiers across the two studies. '
        'Development flights are separate. This offline reader sends no commands.</small>',
        '</main></body></html>', ''])


def render():
    study = main.read(trials.REPEATS)
    # This recomputes both summaries and checks for shared flight identifiers.
    counts = trials.joint(main.DEFAULT, study)
    summary = main.read(main.DEFAULT / 'summary.json')['summary']
    tracks = paths60.verify(study, main.read(trials.PATHS))
    import rollout62
    candidate = main.read(rollout62.FILE)
    main.check(candidate['summary']==rollout62.summarize(candidate, joint=True), 'Different variant')
    more = main.read(rollout62.extra.FILE)
    main.check(more['summary']==rollout62.extra.verify(more), 'Different experiments')
    return page(summary, main.load_rows(main.DEFAULT), study, tracks, counts['unique_logs'],
                supplementary(study, candidate, more['summary']['marker']))


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--check', action='store_true')
    args = cli.parse_args()
    output = render().encode()
    if args.check:
        main.check(OUTPUT.read_bytes() == output, 'Outdated page')
        print('Dashboard verified.')
    else:
        OUTPUT.write_bytes(output)
