"""Offline SVG for the 5.5 survey timing review, from results55.flat records."""
from html import escape
import math


GROUPS = {
    'weather': 'Weather', 'surface': 'Landing surfaces', 'camera': 'Stereo camera',
    'airframe': 'Aircraft settings', 'extended': 'Longer survey', 'mixed': 'Combined',
}
TIMES = ('follow_s', 'supported_s', 'shortfall_s')


def _count(rows):
    passed = [r for r in rows if r['outcome'] == 'PASS']
    measured = []
    missing = invalid = 0
    for row in passed:
        times = tuple(row.get(k) for k in TIMES)
        if any(type(x) not in (int, float) or not math.isfinite(x) or x < 0
               for x in times if x is not None):
            invalid += 1
        elif None in times:
            missing += 1
        else:
            follow, supported, shortfall = times
            # The two subintervals are disjoint. observation_time.measure
            # rounds each independently to 0.0001 s.
            if max(supported, shortfall) > follow or supported + shortfall > follow + .00010001:
                invalid += 1
            else:
                measured.append(times)
    totals = {key: round(math.fsum(t[i] for t in measured), 4) for i, key in enumerate(TIMES)}
    fraction = totals['supported_s'] / totals['follow_s'] if totals['follow_s'] else None
    return dict(attempts=len(rows), passed=len(passed), measured=len(measured),
                missing=missing, invalid=invalid, **totals, supported_fraction=fraction)


def summarize(rows):
    """Pool seconds within passed surveys with a complete, valid timing record.

    A measured zero is different from an absent triplet. A zero denominator
    has no support fraction. Failed attempts contribute only to attempts.
    """
    surveys = [r for r in rows if r['group'] in GROUPS]
    ids = [r['id'] for r in surveys if r.get('id') is not None]
    if len(set(ids)) != len(ids):
        raise ValueError('Repeated survey case')
    groups = {g: _count([r for r in surveys if r['group'] == g]) for g in GROUPS}
    return dict(groups=groups, total=_count(surveys))


def _seconds(row, field):
    if not row['measured']:
        return '—'
    value = row[field]
    return '<0.1' if 0 < value < .1 else f'{value:,.1f}'


def _percent(row):
    fraction = row['supported_fraction']
    if fraction is None:
        return '—'
    if 0 < fraction < .001:
        return '<0.1%'
    if .999 < fraction < 1:
        return '>99.9%'
    return f'{fraction:.1%}'


def _description(name, row):
    durations = ', '.join(f'{_seconds(row, k)} {label}' for k, label in
                          zip(TIMES, ('FOLLOW seconds', 'supported seconds', 'shortfall seconds')))
    n = f"{row['measured']} measured out of {row['passed']} passed"
    return f'{name}. {n}. {durations}. {_percent(row)} supported.'


def render(rows):
    """Return one offline SVG with machine-readable text and no linked assets."""
    report = summarize(rows)
    total = report['total']
    groups = report['groups']
    ink, muted, teal, rust, grey = '#103438', '#436061', '#006758', '#a3401f', '#cad8d4'
    description = ' '.join([
        f"{total['passed']} of {total['attempts']} eligible flights passed. "
        f"{total['missing']} passes had missing timings and {total['invalid']} had invalid timings. "
        "Only complete passes count. Regression and ground tests are excluded. "
        "Support requires both uncertainty ranges within 50 to 60 metres. "
        "Shortfall requires at least two seconds beyond 60 metres with airspeed "
        "at least two metres per second below the request.",
        _description('Passed surveys', total),
        *[_description(title, groups[g]) for g, title in GROUPS.items()],
    ])
    out = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="1160" height="874" '
        'viewBox="0 0 1160 874" role="img" aria-labelledby="title description">',
        '<title id="title">Observation time within 5 metres of the 55 metre goal</title>',
        f'<desc id="description">{escape(description)}</desc>',
        '<defs><pattern id="lag" width="6" height="6" patternUnits="userSpaceOnUse">'
        f'<rect width="6" height="6" fill="{rust}"/>'
        '<path d="M-1 1L1 -1M0 6L6 0M5 7L7 5" stroke="white" stroke-width="1"/></pattern></defs>',
        '<rect width="1160" height="874" fill="#f3f6f1"/>',
        '<g font-family="DejaVu Sans, sans-serif">',
    ]

    def text(x, y, value, size=16, colour=ink, bold=400, anchor='start'):
        out.append(f'<text x="{x}" y="{y}" text-anchor="{anchor}" font-size="{size}" '
                   f'fill="{colour}" font-weight="{bold}">{escape(str(value))}</text>')

    def rect(x, y, w, h, fill, radius=0):
        if w > 0:
            out.append(f'<rect x="{x:.3f}" y="{y}" width="{w:.3f}" height="{h}" '
                       f'rx="{radius}" fill="{fill}"/>')

    rect(0, 0, 1160, 206, ink)
    text(44, 38, 'RAPTOR BENCH   /   5.5      •      PX4 SIH AIRPLANE   /   10041', 16, '#a1e2d0', 700)
    text(44, 89, 'Time within 5 m of the 55 m goal', 39, 'white', 700)
    for x, value, label in (
            (44, _seconds(total, 'follow_s'), 'recorded FOLLOW seconds'),
            (348, _seconds(total, 'supported_s'), 'supported ±5 m (s)'),
            (608, _percent(total), 'share supported'),
            (845, _seconds(total, 'shortfall_s'), 'sustained speed shortfall (s)')):
        text(x, 146, value, 30, 'white', 700)
        text(x, 175, label, 16, '#d7eae6')

    text(44, 245, 'Passed surveys only', 22, ink, 700)
    text(1116, 245, f"{total['measured']} measured / {total['passed']} passed", 19, teal, 700, 'end')
    text(44, 273, 'The bars split recorded FOLLOW time. The percentage uses the summed seconds for each group.', 16, muted)
    for x, label, fill in ((44, 'Supported ±5 m', teal), (320, 'Other FOLLOW time', grey),
                           (640, 'Sustained speed shortfall', 'url(#lag)')):
        rect(x, 294, 22, 14, fill)
        text(x + 32, 307, label, 16)
    text(44, 351, 'Test group', 15, muted, 700)
    for x, name in ((380, 'Measured / passed'), (505, 'FOLLOW (s)'), (650, 'Supported (s)'),
                    (778, 'Shortfall (s)'), (1116, 'Share supported')):
        text(x, 351, name, 15, muted, 700, 'end')

    for i, (g, label) in enumerate(GROUPS.items()):
        r = groups[g]
        y = 365 + i * 55
        rect(30, y, 1100, 49, 'white', 7)
        text(44, y + 31, label, 17, ink, 700)
        text(380, y + 31, f"{r['measured']} / {r['passed']}", 17, ink, 400, 'end')
        for field, x, colour in zip(TIMES, (505, 650, 778), (ink, teal, rust)):
            text(x, y + 31, _seconds(r, field), 17, colour, 700, 'end')
        if r['follow_s']:
            start, width = 803, 220
            supported = width * r['supported_fraction']
            lag = min(width - supported, width * r['shortfall_s'] / r['follow_s'])
            rect(start, y + 16, width, 17, grey)
            rect(start, y + 16, supported, 17, teal)
            rect(start + width - lag, y + 16, lag, 17, 'url(#lag)')
        text(1116, y + 31, _percent(r), 17, ink, 700, 'end')

    text(44, 726, 'Reading the results', 19, ink, 700)
    text(44, 754, f"Flight checks passed in {total['passed']} of {total['attempts']} eligible attempts. "
         f"Of the passes, {total['missing']} had missing timings and {total['invalid']} had invalid timings.", 16, muted)
    text(44, 778, 'Only complete timings count. Original regression flights and ground tests are excluded. A dash means unavailable.', 16, muted)
    text(44, 802, 'FOLLOW counts valid tracking intervals under 250 ms. For support, both readings must fit within 50–60 m,', 16, muted)
    text(44, 826, 'including uncertainty. Shortfall counts periods of at least 2 s beyond 60 m with airspeed at least 2 m/s below', 16, muted)
    text(44, 850, 'the request. These are simulated observations. A passing flight can spend little time in the observation band.', 16, muted)
    return '\n'.join(out + ['</g></svg>', ''])
