"""Offline case review tests. The browser has no build or network dependency."""
import json
from pathlib import Path
import sys
import unittest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import explorer55
import results55
import sweep55


def unpack(html):
    raw = html.split('id="payload">')[1].split('</script>')[0]
    payload = json.loads(raw)
    return [dict(zip(payload['columns'], row, strict=True)) for row in payload['data']]


class OfflineCaseReview(unittest.TestCase):
    def test_existing_flights(self):
        actual = results55.load(HERE / 'wind55.json')['attempt_records']
        speed = results55.load(HERE / 'speed55.json')['cases']
        rows = [results55.flat(c, r, v)
                for c, r, v in zip(sweep55.manifest()[:45], actual, speed, strict=True)]
        html = explorer55.render(rows[::-1], [])
        saved = unpack(html)
        self.assertEqual(len(saved), 45)
        for row, item in zip(rows, saved, strict=True):
            for field in explorer55.FIELDS:
                self.assertEqual(item[field], row[field])
            self.assertNotIn('ulog_sha256', item)
            self.assertIsNone(item['matches'])
        self.assertNotIn('src="http', html)
        self.assertIn("default-src 'none'", html)
        self.assertNotIn('__RESULTS55__', html)

    def test_image_origin_and_escaping(self):
        problem = '</script><script>alert(1)</script>'
        case = sweep55.manifest()[245]
        row = results55.flat(case, dict(outcome='FAIL', problem=problem))
        original = dict(id=case['id'], source='synthetic path', matches=5)
        replay = dict(id=case['id'], source='PX4 samples', matches=2, false_detections=0)
        html = explorer55.render([row], [original, replay])
        self.assertNotIn(problem, html)
        item, = unpack(html)
        self.assertEqual(item['problem'], problem)
        self.assertEqual(item['matches'], 2)
        self.assertEqual(item['false_detections'], 0)
        self.assertIsNone(item['stop_m'])
        self.assertIsNone(unpack(explorer55.render([row], [original]))[0]['matches'])

    def test_fault_plan_distinct_from_verification(self):
        row = dict(id=346, group='sensor', outcome='FAIL', planned_fault='camera_dropout',
                   verified_fault=None, landed=False)
        item, = unpack(explorer55.render([row], []))
        self.assertEqual(item['planned_fault'], 'camera_dropout')
        self.assertIsNone(item['verified_fault'])

    def test_reject_ambiguous_evidence(self):
        row = dict(id=246, group='camera', outcome='FAIL')
        image = dict(id=246, source='PX4 samples')
        for rows, clips in (([], []), ([row, row], []), ([row], [image, image]),
                            ([row], [dict(image, id=247)]),
                            ([dict(row, stop_m=float('nan'))], []),
                            ([dict(row, outcome='UNKNOWN')], [])):
            with self.assertRaises(ValueError):
                explorer55.render(rows, clips)
