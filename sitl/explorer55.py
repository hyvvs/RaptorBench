"""Render a self-contained offline explorer for the reconciled PX4 campaign."""
import json
from pathlib import Path

from overview55 import LABELS
from sweep55 import GROUND


FIELDS = (
    'id', 'group', 'outcome', 'phase', 'landed', 'wind', 'surface',
    'planned_fault', 'verified_fault', 'survey_s', 'to_disarm_s',
    'min_air_mps', 'max_air_mps', 'max_command_gap_ms', 'range_mae_m',
    'p95_abs_error_m', 'min_separation_m', 'measurement_mae_m', 'recovered',
    'min_post_m', 'follow_s', 'supported_s', 'shortfall_s', 'contact_m',
    'stop_m', 'slide_m', 'down_10cm_mps', 'model_wh', 'problem',
)
IMAGE = ('rendered', 'objects', 'matches', 'false_detections')


def render(rows, clips):
    """Use one column list for all rows, excluding locations and raw logs."""
    ids = {row['id'] for row in rows}
    if not rows or len(ids) != len(rows):
        raise ValueError('Missing or repeated case number')
    images = {}
    for clip in clips:
        if clip['source'] != 'PX4 samples':
            continue
        i = clip['id']
        if i not in ids or i in images:
            raise ValueError('Unmatched or repeated flight replay')
        images[i] = clip
    data = []
    for row in sorted(rows, key=lambda x: x['id']):
        if row['group'] not in LABELS or row['outcome'] not in ('PASS', 'FAIL'):
            raise ValueError('Unexpected group or outcome')
        values = [row.get(k) for k in FIELDS]
        photo = images.get(row['id'], {})
        data.append(values + [photo.get(k) for k in IMAGE])
    # Never let a free-text error message terminate the JSON script element.
    payload = json.dumps(dict(columns=FIELDS + IMAGE, labels=LABELS, ground=GROUND, data=data),
                         allow_nan=False, ensure_ascii=False, separators=(',', ':')).replace('<', r'\u003c')
    template = Path(__file__).with_name('explorer55.template.html').read_text(encoding='utf-8')
    return template.replace('__RESULTS55__', payload)
