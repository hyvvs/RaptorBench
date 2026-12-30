"""Regression cases for editable component combinations and replay profile export."""
from itertools import product
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import parts55 as parts
import physics55 as p


class Comparison(unittest.TestCase):
    def setUp(self):
        self.catalog = json.loads(parts.CATALOG.read_text(encoding='utf-8'))
        self.ids = ['B1', 'C1', 'L1', 'P1']

    def first(self):
        return parts.compare(self.catalog, self.ids)['rows'][0]

    def test_examples_keep_overweight_and_unknowns_visible(self):
        report = parts.compare(self.catalog)
        self.assertEqual(len(report['rows']), 16)
        self.assertIsNone(report['selected_profile'])
        self.assertTrue(any(r['margin_kg'] < 0 and not r['checks']['mass'] for r in report['rows']))
        for r in report['rows']:
            self.assertIsNone(r['checks']['cg'])
            self.assertIsNone(r['checks']['price'])
            self.assertIsNone(r['parts_price'])

    def test_mass_cg_and_level_lift(self):
        r = self.first()
        self.assertEqual(r['mass_kg'], 2.48)
        self.assertEqual(r['payload_kg'], .41)
        moment = .42*(-.03) + .08*.27 - .25*.055 + .08*.02
        self.assertAlmostEqual(r['cg_x_m'], moment/2.48)
        v = math.sqrt(2*2.48*p.G/(.8*.70*.21*1.17))
        self.assertAlmostEqual(r['cases'][0]['lift_speed_mps'], v)
        self.catalog['airframe']['span_m'] *= 2.
        self.assertAlmostEqual(self.first()['cases'][0]['lift_speed_mps'], v/math.sqrt(2))

    def test_electronics_energy_and_footage(self):
        r = self.first()
        self.assertEqual(r['electronics_w'], 25.)
        self.assertAlmostEqual(r['survey_budget_wh'], 59.2*.8-12)
        a = r['cases'][0]
        self.assertAlmostEqual(a['total_w'], a['propulsion_w'] + 25 + a['battery_loss_w'])
        self.assertAlmostEqual(a['survey_min']*a['total_w']/60, r['survey_budget_wh'])
        self.assertAlmostEqual(a['usable_min'], .5*a['survey_min'])
        self.catalog['computer'][0]['inference_w'] *= 2.
        self.assertLess(self.first()['cases'][0]['usable_min'], a['usable_min'])
        self.catalog['study']['launch_and_recovery_wh'] = 100
        r = self.first()
        self.assertFalse(r['checks']['energy'])
        self.assertLess(r['survey_budget_wh'], 0)
        self.assertEqual(r['cases'][0]['survey_min'], 0.)

    def test_age_history_and_cold(self):
        self.catalog['battery'][0]['pack']['capacity_history'] = [[0, 60], [100, 50]]
        self.catalog['study'].update(cycles=50, ambient_c=10.)
        self.assertAlmostEqual(self.first()['capacity_wh'], 55*.94)
        self.catalog['study']['cycles'] = 110
        with self.assertRaisesRegex(ValueError, 'extrapolation'):
            self.first()

    def test_price_and_cg_are_optional_and_independent(self):
        self.catalog['study'].update(currency='EUR', price_ceiling=35, cg_window_m=[.01, .02])
        r = self.first()
        self.assertIsNone(r['checks']['price'])
        self.assertFalse(r['checks']['cg'])
        for group in parts.GROUPS:
            self.catalog[group][0]['price'] = 10
        r = self.first()
        self.assertEqual(r['parts_price'], 40)
        self.assertFalse(r['checks']['price'])
        self.catalog['study'].update(price_ceiling=45, cg_window_m=[-.01, .01])
        self.assertTrue(all(self.first()['checks'].values()))
        self.assertEqual(parts.compare(self.catalog)['rows'][0]['ids'], self.ids)

    def test_all_profiles_reproduce_mass_and_balance(self):
        with TemporaryDirectory() as folder:
            path = Path(folder)/'selected.json'
            for ids in product(*([i['id'] for i in self.catalog[group]] for group in parts.GROUPS)):
                report = parts.compare(self.catalog, ids)
                path.write_text(json.dumps(report['selected_profile']), encoding='utf-8')
                args = p.read_profile(path)
                missing = p.analyse(folder, **args)
                self.assertEqual(missing['evidence'], 'missing')
                for k in ('cg_x_m', 'mass_kg', 'payload_kg'):
                    self.assertEqual(missing['twin'][k], report['rows'][0][k])

    def test_html_escapes_editable_labels_and_names(self):
        self.catalog['camera'][0]['id'] = '<script>alert(1)</script>'
        self.catalog['aerodynamics'][0]['name'] = '<img src=x>'
        h = parts.html(parts.compare(self.catalog))
        self.assertIn('&lt;script&gt;alert(1)&lt;/script&gt;', h)
        self.assertNotIn('<img src=x>', h)
        self.assertEqual(h.count('<tr>'), 1 + 16*2)

    def test_invalid_inputs(self):
        for mutate in (lambda c: c['battery'][0].update(mass_kg=-1),
                       lambda c: c['camera'][0].update(watts=math.nan),
                       lambda c: c['aerodynamics'][0].update(lift_coefficient=0),
                       lambda c: c['study'].update(cg_window_m=[.1, -.1]),
                       lambda c: c['lidar'][0].update(price=5),
                       lambda c: c['computer'][1].update(id='P1'),
                       lambda c: c['airframe'].update(battery_kg=.3)):
            c = json.loads(parts.CATALOG.read_text())
            mutate(c)
            with self.assertRaises(ValueError):
                parts.compare(c)
        with self.assertRaisesRegex(ValueError, 'No matching'):
            parts.compare(self.catalog, ['B1', 'C1', 'L1', 'P9'])
