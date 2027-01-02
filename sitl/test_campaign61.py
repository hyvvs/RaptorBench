"""Verify campaign and direct crossing accounting using in-memory test records."""
from contextlib import redirect_stderr
from copy import deepcopy
import csv
import hashlib
import io
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

if __package__:
    from . import campaign61 as main, trials61 as trials
    from .test_campaign60 import fake
else:
    import campaign61 as main
    import trials61 as trials
    from test_campaign60 import fake


def draft():
    """Use the 6.0 observations with distinct test identifiers, never as results."""
    data = main.read(trials.previous.REPEATS)
    data['modules'] = trials.sources(main.HERE.parent)
    for key, r in trials.index(data).items():
        r['ulog_sha256'] = hashlib.sha256(f'test/{key}'.encode()).hexdigest()
    return data


class Campaign(unittest.TestCase):
    def test_partial_summary_and_csv_use_6_0(self):
        rows = [fake(i) for i in [1, 2, 20, 66]]
        for r in rows[1::2]:
            r.update(outcome='FAIL', original_outcome='FAIL', problem='failed replay')
        s = main.summarize(rows, partial=True)
        self.assertEqual(s['prior_failures']['scheduled'], 10)
        self.assertEqual(s['prior_failures']['still_failing'], [66])
        self.assertEqual(len(s['prior_failures']['pending']), 8)
        self.assertEqual((s['vs60']['gained'], s['vs60']['lost']), ([20], [2]))
        self.assertEqual(s['vs60']['distance_pairs'], 1)
        table = list(csv.DictReader(io.StringIO(main.table(rows, main.baseline()).decode())))
        self.assertEqual([r['prior_60'] for r in table], ['PASS', 'PASS', 'FAIL', 'FAIL'])
        self.assertEqual([r['paired_delta_m'] for r in table], ['1.096', '', '', ''])
        self.assertIn('diversion', table[2]['prior_problem'])

    def test_no_export_or_grade_change_with_incomplete_input(self):
        with patch('sys.argv', ['campaign61.py', '--root', '.', '--source', '.',
                                '--export', 'ignored', '--partial']), \
                redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            main.main()
        with self.assertRaisesRegex(ValueError, 'Incomplete campaign'):
            main.summarize([fake(1)])
        for change in (dict(max_speed_gap_ms=351.), dict(padded_m=3.99), dict(aim_lead_m=0.),
                       dict(stop_m=10., stop_en_m=[10.0001, 0.])):
            with self.subTest(change=change), self.assertRaises(ValueError):
                main.summarize([dict(fake(66), **change)], partial=True)

    def test_reject_all_previous_log_sources(self):
        baseline = main.baseline()
        prior = main.prior_logs(baseline)
        self.assertEqual(len(prior), 1029)
        dev = main.read(trials.previous.DEVELOPMENT)
        for log in (baseline[1]['ulog_sha256'], dev['aim'][0]['ulog_sha256'],
                    dev['replays']['probe60'][1]['ulog_sha256'],
                    main.read(trials.previous.REPEATS)['crossings']['cross3'][0]['ulog_sha256']):
            with self.subTest(sha=log), self.assertRaisesRegex(ValueError, 'Reused 6.0'):
                main.summarize([dict(fake(2), ulog_sha256=log)], partial=True)
        with self.assertRaisesRegex(ValueError, 'Reused 5.9'):
            main.summarize([dict(fake(1), ulog_sha256=main.previous.baseline()[1]['ulog_sha256'])],
                           partial=True)

    def test_900_plus_30_disjoint_and_same_source(self):
        rows = [fake(i) for i in main.CASES]
        hashes = main.fingerprint(main.HERE.parent, main.HERE.parent)
        summary, files = main.assets(rows, hashes)
        v = summary['vs60']
        self.assertEqual((v['prior_passed'], v['distance_pairs'], v['landings']['pairs']),
                         (890, 700, 715))
        self.assertEqual(v['before']['time_pairs'], 671)
        self.assertEqual(summary['by_wind_kind']['tail']['vs60']['attempts'], 35)
        self.assertEqual(summary['regression_by_wind']['tail']['vs60']['attempts'], 9)
        self.assertEqual(summary['by_group']['link']['vs60']['distance_pairs'], 0)
        self.assertEqual(summary['prior_failures']['passed'], 10)
        self.assertEqual(v['before']['recovery']['count'], 1062)
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            for name, blob in files.items():
                (root / name).write_bytes(blob)
            self.assertEqual(main.verify(root, True), summary)
            data = draft()
            self.assertEqual(trials.joint(root, data, True)['unique_logs'], 930)
            data['crossings']['cross1'][0]['ulog_sha256'] = rows[0]['ulog_sha256']
            with self.assertRaisesRegex(ValueError, 'both studies'):
                trials.joint(root, data)
            data = draft()
            data['modules']['app/steady61.py'] = '0'*64
            with self.assertRaisesRegex(ValueError, 'flight sources'):
                trials.joint(root, data)
            (root / 'results61.csv').write_bytes(files['results61.csv']+b'\n')
            with self.assertRaisesRegex(ValueError, 'Archive'):
                main.verify(root)

    def test_direct_wind_pairing_and_strict_clearance(self):
        data = draft()
        s = trials.summarize(data)
        self.assertEqual(s['by_wind']['tail']['after']['attempts'], 6)
        self.assertEqual(s['by_wind']['tail']['after']['verified'], 1)
        self.assertEqual(s['by_side']['-1']['before']['verified'], 13)
        self.assertEqual(len(s['vs60']['still_failing']), 12)
        self.assertEqual(s['vs60']['gained'], [])
        self.assertEqual(s['vs60']['lost'], [])
        data['crossings']['cross1'][0]['review']['minimum_m'] = 4.
        changed = trials.summarize(data)
        self.assertEqual(changed['vs60']['lost'], ['cross1/1001'])
        self.assertEqual(changed['overall']['verified'], 17)
        self.assertEqual(changed['overall']['missions'], 18)

    def test_direct_reject_prior_log_wrong_fixture_and_missing_slot(self):
        data = draft()
        for change in ('log', 'fixture', 'batch', 'uncertainty'):
            other = deepcopy(data)
            if change == 'log':
                other['crossings']['cross2'][0]['ulog_sha256'] = main.baseline()[3]['ulog_sha256']
            elif change == 'fixture':
                other['modules']['sitl/crossing59.py'] = '0'*64
            elif change == 'batch':
                other['crossings']['cross3'].pop()
            else:
                other['crossings']['cross1'][0]['uncertainty_m'] = .5
            with self.subTest(change=change), self.assertRaises(ValueError):
                trials.summarize(other)


if __name__ == '__main__':
    unittest.main()
