"""Exercise the 6.2 reader with historical data only, before a new study exists."""
from copy import deepcopy
import json
import re
import unittest

if __package__:
    from . import brief62 as report
else:
    import brief62 as report


class Report(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.study = report.main.read(report.trials.previous.REPEATS)
        cls.tracks = report.paths60.verify(cls.study, report.main.read(report.trials.previous.PATHS))
        cls.rows = report.main.load_rows(report.main.previous.DEFAULT)

    def test_mobile_labels_and_recorded_motion(self):
        html = report.replay(self.study, self.tracks)
        payload, viewer = re.findall(r'<script[^>]*>([\s\S]*?)</script>', html)
        self.assertEqual(viewer, (report.HERE / 'replay60.js').read_text())
        items = json.loads(payload)
        self.assertEqual(len({item['label'] for item in items}), 30)
        for item, row in zip(items, report.trials.index(self.study).values(), strict=True):
            self.assertLessEqual(len(item['label']), 32)
            self.assertIn(report.direction(row), item['timing'])
            self.assertEqual(item['points'], self.tracks[row['ulog_sha256']])
            self.assertEqual(item['passed'], report.trials.verified(row))
            if not item['passed']:
                self.assertIsNone(item['closest'])

    def test_highlight_previous_crossings_and_escape_reasons(self):
        copy = deepcopy(self.study)
        copy['summary']['vs61'] = dict(gained=[], lost=[])
        report.trials.index(copy)['cross2/1008']['problem'] = '<script>unexpected</script>'
        html = report.crossings(copy, self.tracks)
        self.assertNotIn('<script>unexpected</script>', html)
        self.assertIn('Tailwind · 1008 · Run 2', html)
        self.assertIn('Headwind · 1004 · Run 1', html)
        self.assertIn('Failed again.', html)

    def test_supplementary_results_stay_separate(self):
        html = report.supplementary(self.study, self.study, dict(passed=2, attempts=3))
        self.assertIn('28/30', html)
        self.assertIn('2/3', html)
        self.assertIn('Run 1 · 1004', html)
        self.assertIn('Run 2 · 1008', html)
        self.assertNotIn('id="run"', html)

    def test_all_case_rows_and_failures(self):
        summary = report.main.read(report.main.previous.DEFAULT / 'summary.json')['summary']
        # Only the version labels change in this renderer test. No new grades.
        for group in [summary, *summary['by_group'].values()]:
            group['vs61'] = group['vs60']
        html = report.scheduled(summary, self.rows)
        body = html.split('<details id="cases">')[1]
        self.assertEqual(body.count('<tr>'), 901)
        self.assertEqual(html.count('<li><strong>Case '), 12)
        self.assertIn('Case 738', html)
        self.assertIn('No confirmed landing', html)

    def test_missing_landing_metric_renders_as_unavailable(self):
        summary = report.main.read(report.main.previous.DEFAULT / 'summary.json')['summary']
        for group in [summary, *summary['by_wind_kind'].values()]:
            group['vs61'] = group['vs60']
        summary['vs61']['landings']['after']['slide_m'] = {'n': 0}
        html = report.performance(summary)
        self.assertIn('<td>—</td><td>—</td><td>—</td>', html)


if __name__ == '__main__':
    unittest.main()
