"""Build the offline 6.1 PX4 summary and replay every recorded encounter."""
import argparse
from html import escape
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import campaign61 as main
import trials61 as trials
import paths60
import arrival61
import development61
import failures61
from brief60 import STYLE, WIND, bar, comparisons, direction, fmt, issue, replay, table

OUTPUT = HERE / 'Flight_study61.html'


def wind_table(summary):
    data = []
    for key, group in [*summary['by_wind_kind'].items(), ('All flights', summary)]:
        pair = group['vs60']
        if not pair['distance_pairs']:
            continue
        a, b = pair['before'], pair['after']
        data.append([WIND.get(key, key.replace('field_', 'Seeded ').replace('_', ' ')),
                     pair['distance_pairs'], fmt(a['mean_flight_mae_m'], 3),
                     fmt(b['mean_flight_mae_m'], 3), bar(a['supported_pct'], True),
                     bar(b['supported_pct']), fmt(a['recovery']['p95_s'], 3),
                     fmt(b['recovery']['p95_s'], 3)])
    return table(['Wind', 'Pairs', '6.0 error (m)', '6.1 error (m)', '6.0 in band',
                  '6.1 in band', '6.0 p95 (s)', '6.1 p95 (s)'], data)


def crossing_table(scores):
    parts = []
    for key, label in WIND.items():
        w = scores['by_wind'][key]
        right, left = [scores['by_case'][str(i)]['verified']
                       for i, c in sorted(trials.SCHEDULE.items()) if c['wind'] == key]
        previous, current = w['before'], w['after']
        parts.append([label, f"{previous['verified']} / 6", f"{current['verified']} / 6",
                      f'{right} / 3', f'{left} / 3', fmt(current['minimum_m'])])
    return table(['Wind', '6.0', '6.1', '6.1 right to left', '6.1 left to right',
                  '6.1 minimum (m)'], parts)


def landing_table(landings):
    data = []
    for key, label in [('contact_m', 'Contact error (m)'), ('stop_m', 'Stop error (m)'),
                       ('slide_m', 'Slide (m)'), ('down_10cm_mps', 'Descent at 10 cm (m/s)')]:
        a, b = landings['before'][key], landings['after'][key]
        data.append([label, fmt(a['mean'], 3), fmt(b['mean'], 3),
                     fmt(b['p95'], 3), fmt(b['max'], 3)])
    return table(['Measure', '6.0 mean', '6.1 mean', '6.1 p95', '6.1 maximum'], data)


def render():
    summary = main.verify()
    rows = main.load_rows(main.DEFAULT)
    failures61.verify(rows, main.read(failures61.FILE))
    study = trials.audit()
    tracks = paths60.verify(study, main.read(trials.PATHS))
    checks = arrival61.verify(study)
    development61.joint()
    scores = study['summary']
    shifts = paths60.flown(study, tracks)
    primary = scores['overall']
    tail = scores['by_wind']['tail']
    pair = scores['vs60']
    old = summary['prior_failures']
    last = {r['id'] for r in old['cases']}
    failed = [r for r in rows if r['outcome'] != 'PASS']
    lost = summary['vs60']['lost']
    recovery = summary['recovery']
    landings = summary['vs60']['landings']
    stats = [('Scheduled cases passed', summary['passed'], summary['attempts'], '6.0 passed 890 of 900'),
             ('Direct crossings verified', primary['verified'], primary['attempts'], '6.0 verified 18 of 30'),
             ('Tailwind crossings verified', tail['after']['verified'], 6, '6.0 verified 1 of 6')]
    return '\n'.join([
        '<!doctype html><html lang="en"><head><meta charset="utf-8">',
        '<meta name="viewport" content="width=device-width,initial-scale=1">',
        '<title>Raptor Bench 6.1 · PX4 flight study</title><style>', STYLE, '</style></head><body><main>',
        '<header><small>RAPTOR BENCH &nbsp; / &nbsp; 6.1</small><h1>PX4 flight study</h1>',
        '<p>Fixed-wing simulation with synthetic Livox and camera measurements. No hardware flights.</p></header>',
        '<nav><a href="#cross">Direct crossings</a><a href="#flight">Replay</a><a href="#scheduled">Campaign</a><a href="#failures">Failures</a><a href="#wind">Distance and recovery</a><a href="#landing">Landing</a></nav>',
        '<div class="stats">'+''.join(f'<div class="stat"><strong>{label}</strong><b>{k} / {n}</b><small>{note}</small></div>' for label, k, n, note in stats)+'</div>',
        f'<p class="note"><strong>Outcomes vary across runs.</strong> Of 10 previous campaign failures, {old["passed"]} passed this time. Another {len(lost)} previously passing cases failed. Of 12 previously failed crossing attempts, {len(pair["gained"])} passed in the corresponding slot. {len(pair["lost"])} previously passing slots failed.</p>',
        '<section id="cross"><h2>Direct crossings by wind</h2>',
        '<p>Each of the 30 extra flights introduces a point 43 m ahead. The point moves across the initial ground track at 4 m/s. The two directions are relative to the arriving aircraft.</p>',
        crossing_table(scores),
        f'<p>On verified passes, minimum separation ranged from {primary["minimum_m"]:.2f} to {primary["maximum_m"]:.2f} m. By closest approach the aircraft had moved {min(shifts):.2f} to {max(shifts):.2f} m sideways in the direction the point was travelling.</p>',
        '<p>Verification requires more than 4 m clearance, a matching echo, a motion veto, a matching PX4 avoidance course before closest approach, resumed following and a passing mission. Each green cell shows measured minimum separation.</p>',
        comparisons(study), '<h3>Unverified crossings</h3>',
        table(['Case', 'Run', 'Wind', 'Direction', 'Recorded (s)', 'First PX4 turn (s)', 'Reason'],
              [[r['case']['id'], key[-1], WIND[r['case']['wind']], direction(r),
                fmt((tracks[r['ulog_sha256']] or [[None]])[-1][0], 3),
                fmt(r.get('events', {}).get('px4_course_s'), 3), escape(issue(r))]
               for key, group in sorted(study['crossings'].items()) for r in group if not trials.verified(r)]),
        '</section>', replay(study, tracks),
        '<details><summary>How the speed assumption held up</summary>',
        f'<p>The flight planner can use a narrower arrival window after a steady approach. We compared the assumed travel range against horizontal speed recorded by PX4. The model was eligible on {checks["requests"]:,} requests in {checks["enabled"]} flights. There were {checks["complete"]:,} complete 34 m windows, {checks["partial"]} partial windows and {checks["requests"]-checks["checked"]} without samples. {checks["outside"]} checked windows fell outside the bounds.</p>',
        f'<p>{checks["before_or_at_closest"]} deviations began by closest approach. The maximum deviation across all windows was {checks["maximum_excursion_m"]:.3f} m.</p>',
        '<p>These windows overlap. A new course can be requested while a previous window is still being measured. The comparison tests a speed assumption in simulation. It cannot certify an aircraft or establish clearance for an unfinished crossing.</p></details>',
        '<section id="scheduled"><h2>Scheduled campaign</h2>',
        f'<p>{summary["flight_passes"]} of {summary["flight_attempts"]} flight attempts passed. {summary["landed"]} flights landed and disarmed. The launch checks passed {summary["ground_passes"]} of {summary["ground_attempts"]} ground challenges. The campaign uses a stationary post for obstacle tests. Its score excludes the 30 moving crossings above.</p>',
        table(['Group', 'Cases', '6.0 passed', '6.1 passed', 'Gained', 'Lost'],
              [[k.capitalize(), v['attempts'], v['vs60']['prior_passed'], v['passed'],
                len(v['vs60']['gained']), len(v['vs60']['lost'])] for k, v in summary['by_group'].items()]),
        '</section><details><summary>Inspect the ten previous campaign failures</summary>',
        table(['Case', '6.0 failure', '6.1 result'], [[r['id'], escape(r['prior_problem'] or '—'),
               r['outcome']] for r in old['cases']]),
        '</details>', f'<details id="failures" open><summary>All {len(failed)} scheduled failures in 6.1</summary>',
        table(['Case', 'Group', 'Wind', '6.0 result', 'Landed', 'Reason'],
              [[r['id'], r['group'], escape(str(main.prior.wind_profile(r) or '—')),
                'FAIL' if r['id'] in last else 'PASS', '—' if r['group'] in main.GROUND else
                ('Yes' if r['landed'] else 'No'), escape(str(r['problem'] or r['outcome']))] for r in failed]),
        '</details><section id="wind"><h2>Distance and recovery</h2>',
        '<p>Only cases that passed in both versions enter this comparison. Error is the mean of each flight’s average absolute deviation from 55 m during following. In-band time requires the entire distance interval inside 50–60 m and is available for expansion flights only. Recovery p95 is the 95th percentile of time to resume following after visual ambiguity.</p>',
        wind_table(summary),
        f'<p>All passing tracking flights in 6.1 recorded {recovery["count"]:,} recoveries. They took {fmt(recovery["mean_s"], 3)} s on average and at most {fmt(recovery["max_s"], 3)} s.</p>',
        '</section><section id="landing"><h2>Landing</h2>',
        f'<p>Both versions used the same reference mark and the same 1.4 m approach adjustment. These {landings["pairs"]} shared passes have complete landing measurements.</p>',
        landing_table(landings), '</section>',
        f'<small>{summary["logs"]+len(tracks):,} distinct PX4 log identifiers in the two scored studies. Development flights are separate. This offline reader sends no commands.</small>',
        '</main></body></html>', ''])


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
