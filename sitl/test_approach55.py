"""Offline regression and leakage tests. No PX4 process or logs required."""
import json
from pathlib import Path
import unittest

import approach55 as a


def report(version, distances):
    rows = []
    for rep, values in enumerate(distances, 1):
        for i, value in enumerate(values):
            digest = f'{int(version[-1])*1000 + rep*10 + i:064x}'
            rows.append(dict(version=version, wind=('calm','head')[i], mode='vertical',
                             repetition=rep, outcome='PASS', ulog_sha256=digest,
                             landing=dict(ulog_sha256=digest, contact_error_m=value,
                                          slide_m=5, stop_error_m=5+value)))
    return dict(attempts=len(rows), mission_passes=len(rows), attempt_records=rows)


def surfaces():
    for index in range(1, 19):
        surface = a.SURFACES[(index-1)%6]
        yield dict(case=dict(group='surface', surface=surface, index=index, wind='calm'),
                   ulog_sha256=f'{index:064x}', outcome='PASS',
                   landing=dict(contact=[3,4], stop=[5,12], slide_m=8+(index-1)%6))


class Repeatability(unittest.TestCase):
    def setUp(self):
        self.old = report('5.4', [(1, 9), (1, 9), (1, 9)])

    def test_published_campaign(self):
        doc = json.loads(Path(__file__).with_name('wind54.json').read_text())
        result = a.analyse([doc])
        body = result['wind']['5.4']
        self.assertEqual((body['records'], body['measured'], body['excluded']), (45, 44, 1))
        self.assertEqual(body['within_condition']['contact_m']['df'], 29)
        scores = body['held_out_blocks']
        self.assertEqual(scores['contact_m']['by_condition']['rmse_m'], .8698)
        self.assertLess(scores['slide_m']['pooled']['rmse_m'], scores['slide_m']['by_condition']['rmse_m'])
        self.assertIsNone(result['surface'])
        self.assertIsNone(result['train54_test55'])
        self.assertIn('44 of 45', a.markdown(result))

    def test_whole_repetition_is_hidden(self):
        # Both rows in the withheld repetition shift together. Any row-wise
        # split, including its paired flight, would change the pooled error.
        shifted = report('5.5', [(1,1), (1,1), (10,10)])
        body = a.analyse([shifted])['wind']['5.5']
        scores = body['held_out_blocks']['contact_m']
        self.assertEqual(scores['pooled']['mae_m'], 6)
        self.assertEqual(scores['by_condition']['mae_m'], 6)
        self.assertEqual(scores['scored'], 6)

    def test_version_transfer_is_frozen_and_ignores_outcome_features(self):
        later = report('5.5', [(4,12)]*3)
        for row in later['attempt_records']:
            row['landing']['speed_before_contact'] = dict(horizontal_mps=999)
        result = a.analyse([later, self.old])
        scores = result['train54_test55']['contact_m']
        self.assertEqual(scores['by_condition']['rmse_m'], 3)
        self.assertEqual(scores['pooled']['rmse_m'], 5)
        self.assertEqual(scores['by_condition']['mean_predicted_sd_m'], 0)
        self.assertEqual(scores['by_condition']['within_one_sd'], 0)

    def test_missing_and_failed_are_kept_separate(self):
        old = self.old
        r, s = old['attempt_records'][:2]
        r['outcome'] = s['outcome'] = 'AUDIT_FAILED'
        r['landing_only'] = r.pop('landing')
        del s['landing']
        old['mission_passes'] -= 2
        data = a.analyse([old])['wind']['5.4']
        self.assertEqual(data['measured'], 5)
        self.assertEqual(data['failed_or_incomplete'], 2)
        self.assertEqual(data['measured_without_mission_pass'], 1)
        self.assertEqual(data['excluded'], 1)
        self.assertEqual(data['held_out_blocks']['contact_m']['prior_fallbacks'], 2)

    def test_missing_training_cannot_be_filled_from_outcomes(self):
        body = a.analyse([report('5.5', [(3,4)])])['wind']['5.5']
        score = body['held_out_blocks']['contact_m']
        self.assertEqual(score['insufficient_training'], 2)
        self.assertIsNone(score['by_condition'])
        self.assertIsNone(body['within_condition']['slide_m']['sd_m'])

    def test_surface_uses_sweep_measurements_only(self):
        data = list(surfaces())
        data.append(dict(case=dict(group='mixed')))
        data[0].update(outcome='FAIL')
        data[0]['landing_only'] = dict(contact_error_m=5, stop_error_m=13, slide_m=8)
        del data[0]['landing']
        result = a.analyse([self.old], data)
        body = result['surface']
        self.assertEqual((body['measured'], body['measured_without_mission_pass']), (18, 1))
        self.assertEqual(body['metrics']['contact_m']['mean'], 5.)
        self.assertEqual(body['metrics']['stop_m']['mean'], 13.)
        self.assertEqual(body['held_out_blocks']['slide_m']['by_condition']['rmse_m'], 0.)
        self.assertGreater(body['held_out_blocks']['slide_m']['pooled']['rmse_m'], 0.)
        self.assertIn('short grass', a.markdown(result))
        json.dumps(result, allow_nan=False)

    def test_reject_duplicate_or_mixed_evidence(self):
        later = report('5.5', [(1,3)])
        later['attempt_records'][0].update({k:self.old['attempt_records'][0][k]
                                           for k in ('ulog_sha256','landing')})
        with self.assertRaisesRegex(ValueError, 'Duplicate ULog'):
            a.analyse([self.old,later])
        rows = list(surfaces())
        rows[-1]['case']['wind'] = 'gust'
        with self.assertRaisesRegex(ValueError, 'surface'):
            a.analyse([self.old], rows)
        self.old['attempt_records'][0]['landing']['slide_m'] = float('nan')
        with self.assertRaisesRegex(ValueError, 'distance'):
            a.analyse([self.old])
