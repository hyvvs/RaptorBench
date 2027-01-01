"""Duration denominators, missing evidence and standalone SVG checks."""
from pathlib import Path
import sys
import unittest
from xml.etree import ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parent))
import coverage55


def survey(group='camera', outcome='PASS', follow=10., supported=4., shortfall=2.):
    return dict(group=group, outcome=outcome, follow_s=follow,
                supported_s=supported, shortfall_s=shortfall)


class Coverage(unittest.TestCase):
    def test_scoped_weighted_totals(self):
        rows = [survey(g) for g in ('weather', 'surface', 'camera', 'airframe', 'extended', 'mixed')]
        rows += [survey('mixed', follow=40., supported=1.), survey('weather', 'FAIL')]
        rows += [survey(g) for g in ('regression', 'sensor', 'link', 'power')]
        report = coverage55.summarize(iter(rows))
        self.assertEqual(list(report['groups']), ['weather', 'surface', 'camera', 'airframe', 'extended', 'mixed'])
        self.assertEqual(report['total'], dict(attempts=8, passed=7, measured=7,
                         missing=0, invalid=0, follow_s=100., supported_s=25.,
                         shortfall_s=14., supported_fraction=.25))
        self.assertEqual(report['groups']['mixed']['supported_fraction'], .1)
        self.assertEqual(report['groups']['weather']['passed'], 1)
        self.assertEqual(report['groups']['weather']['attempts'], 2)

    def test_missing_and_invalid_intervals_do_not_bias_denominator(self):
        missing = survey()
        missing.pop('shortfall_s')
        rows = [survey(), missing, survey(supported=None), survey(shortfall=-1.),
                survey(follow=float('inf')), survey(supported=float('nan')),
                survey(follow=False), survey(supported=9., shortfall=2.),
                survey(follow=-5.), survey(supported=-5.)]
        count = coverage55.summarize(rows)['total']
        self.assertEqual((count['passed'], count['measured'], count['invalid'], count['missing']),
                         (10, 1, 7, 2))
        self.assertEqual((count['follow_s'], count['supported_s'], count['shortfall_s']), (10., 4., 2.))
        self.assertIn('2 had missing timings and 7 had invalid timings', coverage55.render(rows))

    def test_no_time_has_no_percentage(self):
        for rows, measured in (([], 0), ([survey(outcome='FAIL')], 0), ([survey(follow=None)], 0),
                               ([survey(follow=0., supported=0., shortfall=0.)], 1)):
            total = coverage55.summarize(rows)['total']
            self.assertEqual(total['measured'], measured)
            self.assertIsNone(total['supported_fraction'])
            svg = coverage55.render(rows)
            ET.fromstring(svg)
            self.assertNotIn('0.0%', svg)
            self.assertNotIn('nan', svg.lower())

    def test_independent_rounding_and_accessibility(self):
        rows = [survey(follow=4.1234, supported=2.1234, shortfall=2.0001)]
        self.assertEqual(coverage55.summarize(rows)['total']['measured'], 1)
        root = ET.fromstring(coverage55.render(rows))
        self.assertEqual(root.get('role'), 'img')
        self.assertEqual(root.get('aria-labelledby'), 'title description')
        self.assertIn('Stereo camera. 1 measured out of 1 passed', root.find('{*}desc').text)
        self.assertIn('recorded FOLLOW seconds', list(root.itertext()))
        self.assertFalse(root.findall('.//{*}script'))
        self.assertFalse(root.findall('.//{*}image'))
        for item in root.findall('.//{*}rect'):
            self.assertGreaterEqual(float(item.get('width')), 0.)

    def test_repeat_case(self):
        item = dict(survey(), id=246)
        with self.assertRaises(ValueError):
            coverage55.summarize([item, item])
