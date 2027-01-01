#!/usr/bin/env python3
"""Print an offline Markdown breakdown of the single-pass clips in images55.csv."""
import argparse
import csv
import html
import math
from pathlib import Path


SOURCES = {'synthetic path': 'Generated paths', 'PX4 samples': 'Flight-derived PX4 samples'}
COUNTS = ('rendered', 'objects', 'matches', 'false_detections', 'reference_crop_estimates')
ERROR = 'reference_crop_mae_m'


def read_clips(stream):
    reader = csv.DictReader(stream)
    if not {'source', 'id', *COUNTS}.issubset(reader.fieldnames or ()):
        raise ValueError('Missing source, case ID or counts in images55.csv')
    clips = {source: [] for source in SOURCES}
    seen = set()
    for row in reader:
        try:
            key = row['source'], int(row['id'])
            if key[0] not in clips or key in seen:
                raise ValueError('Unknown source or repeated clip')
            seen.add(key)
            for name in COUNTS:
                row[name] = int(row[name])
                if row[name] < 0:
                    raise ValueError(f'Negative {name}')
            if max(row['matches'], row['reference_crop_estimates']) > row['objects']:
                raise ValueError('More matches or stereo estimates than reference birds')
            row[ERROR] = float(row[ERROR]) if row.get(ERROR) else None
            if row[ERROR] is not None and (not math.isfinite(row[ERROR]) or row[ERROR] < 0):
                raise ValueError('Invalid range error')
        except (TypeError, ValueError) as exc:
            raise ValueError(f'Line {reader.line_num} — {exc}') from exc
        clips[key[0]].append(row)
    return clips


def percent(n, d):
    return f'{n/d:.2%}' if d else '—'


def metrics(rows):
    frames, birds, matches, false, estimates = (sum(r[k] for r in rows) for k in COUNTS)
    measured = [r for r in rows if r['reference_crop_estimates']]
    mae = '—'
    if estimates and all(r[ERROR] is not None for r in measured):
        error = math.fsum(r[ERROR] * r['reference_crop_estimates'] for r in measured)
        mae = f'{error/estimates:.4f}'
    return (len(rows), frames, birds, matches, false, percent(matches, birds),
            percent(matches, matches + false), estimates, percent(estimates, birds), mae)


def render(clips):
    lines = [
        '# Vision results by scene condition', '',
        'Both sets use rendered stereo images. The second uses geometry sampled from PX4 simulations. '
        'Only generated paths use the specified bird behaviour. Each grouping counts the same clips again. '
        'Several conditions change together, so differences cannot isolate a single cause.', '',
        'Birds are reference instances across rendered frames. YOLO recall divides matches by birds. '
        'Precision divides matches by all detections, including false positives. Both use pooled counts.', '',
        'Stereo uses known left reference boxes independently of YOLO. Coverage is the share of birds '
        'with a range estimate. Mean absolute error (MAE) includes only those estimates and weights each '
        'clip’s rounded error by its estimate count. A dash means an undefined rate or missing error data.'
    ]
    for source, title in SOURCES.items():
        rows = clips[source]
        lines.extend(['', f'## {title}', ''])
        if not rows:
            lines.append('No clips in the CSV for this source.')
            continue
        lines.extend([
            '| Group | Condition | Clips | Frames | Birds | Matches | False positives | Recall | Precision | Stereo estimates | Coverage | MAE (m) |',
            '| --- | --- |' + ' ---: |' * 10,
        ])
        groups = [('Overall', 'All', rows)]
        fields = ['environment', 'weather', 'challenge']
        if source == 'synthetic path':
            fields.append('behaviour')
        for field in fields:
            buckets = {}
            for row in rows:
                label = ' '.join((row.get(field) or '').split()) or 'Unknown'
                buckets.setdefault(label, []).append(row)
            groups.extend((field.title(), key, buckets[key]) for key in sorted(buckets))
        for group, key, subset in groups:
            label = html.escape(key).replace('|', '&#124;')
            lines.append('| ' + ' | '.join(map(str, (group, label, *metrics(subset)))) + ' |')
    return '\n'.join(lines) + '\n'


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('images', type=Path, help='images55.csv from results55.py')
    args = parser.parse_args()
    try:
        with args.images.open(encoding='utf-8-sig', newline='') as stream:
            print(render(read_clips(stream)), end='')
    except (OSError, ValueError, csv.Error) as exc:
        parser.error(str(exc))
