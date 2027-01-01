"""Offline screening of contiguous study intervals. No individual recognition."""
from html import escape
import math


def number(value):
    return type(value) in (float, int) and math.isfinite(value)


def continuity(previous, event):
    """Compare local evidence without exporting the values of any identifiers."""
    def identity(e):
        return e.get('generation'), e.get('encounter'), e['command'].get('track')

    result = dict(identity_recorded=any(v is not None for v in identity(event)),
                  identity_break=False, sample_gap=False,
                  untracked=event.get('vision') not in ('tracking', None))
    if previous is None:
        return result

    # Generation, track and encounter are observation keys, not bird identities.
    result['identity_break'] = identity(previous) != identity(event)
    for field in ('seq', 'sweep', 'frame', 'capture_s'):
        before, now = previous.get(field), event.get(field)
        if before is None and now is None:
            continue
        if not (number(before) and number(now)):
            result['sample_gap'] = True
        elif field == 'capture_s':
            result['sample_gap'] |= not 0 < now-before < .25-1.e-9
        elif field == 'frame':
            # A camera can deliver several frames per guidance tick. Repeated
            # or reversed observations cannot add recorded observation time.
            result['sample_gap'] |= now <= before
        else:
            result['sample_gap'] |= now != before+1
    return result


def excluded(row, goal, tolerance):
    if row.get('weak') or row.get('untracked'):
        return 'Visual interruption'
    if row['state'] != 'FOLLOW':
        return 'Diversion' if row['state'] == 'AVOID' else 'Following stopped'
    if goal is None or not number(row['d']) or row['d'] <= 0:
        return 'Distance missing'
    error = row.get('range_uncertainty')
    if not number(error) or error < 0:
        return 'Uncertainty missing'
    delta = abs(row['d']-goal)
    if delta > tolerance:
        return 'Outside distance band'
    if delta+error > tolerance:
        return 'Uncertainty exceeds band'
    return None


def segments(rows, goal, tolerance=5., minimum_s=5.):
    """Count first-to-last supported seconds. Never extend beyond the final sample."""
    if not number(minimum_s) or minimum_s < 0:
        raise ValueError('Enter a nonnegative minimum observation length in seconds.')
    if not number(tolerance) or tolerance <= 0 or goal is not None and (not number(goal) or goal <= 0):
        raise ValueError('Check the observation distance and tolerance.')
    clips = []
    first = start = last = None
    changes = gaps = 0

    def close(reason):
        if start is not None and last > start:
            clips.append(dict(start_s=round(start-first, 6), end_s=round(last-first, 6),
                              duration_s=round(last-start, 6), ended=reason,
                              qualifies=last-start >= minimum_s-1.e-9))

    for row in rows:
        t = row['t']
        if not number(t) or last is not None and t <= last:
            raise ValueError('Invalid observation timeline.')
        if first is None:
            first = t
        gap = last is not None and (t-last >= .25-1.e-9 or row.get('sample_gap', False))
        changed = last is not None and row.get('identity_break', False)
        why = excluded(row, goal, tolerance)
        if gap:
            gaps += 1
        if changed:
            changes += 1
        if gap or changed or why:
            close('Sample gap' if gap else why or 'Tracking key changed')
            start = None
        if why is None and start is None:
            start = t
        last = t
    close('End of active record')
    span = last-first if first is not None else 0.
    use = [c for c in clips if c['qualifies']]
    total = math.fsum(c['duration_s'] for c in use)
    return dict(span_s=round(span, 6), qualified_s=round(total, 6), count=len(use),
                identity_changes=changes, gaps=gaps, clips=clips,
                missing_keys=any(r['state']=='FOLLOW' and not r.get('identity_recorded') for r in rows))


def section(rows, goal, tolerance, minimum_s):
    result = segments(rows, goal, tolerance, minimum_s)
    duration, total = result['span_s'], result['qualified_s']
    share = f'{100*total/duration:.1f}%' if duration > 0 else 'Unavailable'
    details = []
    for i, clip in enumerate(result['clips'], 1):
        status = 'Qualifies' if clip['qualifies'] else 'Too short'
        details.append(f'<tr><td>{i}</td><td>{clip["start_s"]:.3f}</td><td>{clip["end_s"]:.3f}</td>'
                       f'<td>{clip["duration_s"]:.3f}</td><td>{status}</td><td>{escape(clip["ended"])}</td></tr>')
    table = ('<div style="overflow:auto"><table><thead><tr><th>Clip</th><th>Start (s)</th>'
             '<th>End (s)</th><th>Length (s)</th><th>Review</th><th>Why it ended</th></tr></thead>'
             '<tbody>'+''.join(details)+'</tbody></table></div>' if details
             else '<p>No continuous observation intervals met the distance and timing checks.</p>')
    missing = ' Some follow records lack tracking keys.' if result['missing_keys'] else ''
    return f"""<section><h2>Observation clips for review</h2>
<p>Minimum duration {minimum_s:g} s. Each clip needs uninterrupted following with the whole reported
distance interval in the review band. The times below start at the first active request.</p>
<article><div>Active survey<strong>{duration:.2f} s</strong></div>
<div>Qualifying time<strong>{total:.2f} s</strong></div>
<div>Share of survey<strong>{share}</strong></div>
<div>Qualifying clips<strong>{result['count']}</strong></div></article>
{table}
<p>Review identity across {result['identity_changes']} tracking key changes and {result['gaps']} sample gaps.{missing}
An unchanged key cannot prove the same bird remained in view. Check the original footage.
These intervals identify review times and do not create video files.</p></section>"""
