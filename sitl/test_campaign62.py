"""Protect historical grades, failed slots, source hashes and raw evidence in 6.2."""
from contextlib import redirect_stderr
from copy import deepcopy
import csv
import hashlib
import io
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
from unittest.mock import patch

if __package__:
    from . import campaign62 as main, trials62 as trials
    from .test_campaign60 import fake
else:
    import campaign62 as main
    import trials62 as trials
    from test_campaign60 import fake


def draft():
    """Use 6.1 observations with synthetic test identifiers, never as results."""
    data = main.read(trials.previous.REPEATS)
    data['modules'] = trials.sources(main.HERE.parent)
    for key, r in trials.index(data).items():
        r['ulog_sha256'] = hashlib.sha256(f'test/{key}'.encode()).hexdigest()
    data.pop('summary')
    return data


class Campaign(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.old = main.baseline()

    def test_partial_summary_and_paired_csv_use_6_1(self):
        rows = [fake(i) for i in [1, 2, 207, 365, 738]]
        for r in rows[1::2]:
            r.update(outcome='FAIL', original_outcome='FAIL', problem='failed replay')
        s = main.summarize(rows, partial=True)
        self.assertEqual(s['prior_failures']['scheduled'], 12)
        self.assertEqual(s['prior_failures']['still_failing'], [365])
        self.assertEqual(len(s['prior_failures']['pending']), 9)
        self.assertEqual((s['vs61']['gained'], s['vs61']['lost']), ([207, 738], [2]))
        self.assertEqual(s['vs61']['distance_pairs'], 1)
        table = list(csv.DictReader(io.StringIO(main.table(rows, self.old).decode())))
        self.assertEqual([r['prior_61'] for r in table], ['PASS', 'PASS', 'FAIL', 'FAIL', 'FAIL'])
        self.assertEqual([r['paired_delta_m'] for r in table], ['1.072', '', '', '', ''])
        self.assertIn('GLOBAL_POSITION_INT', table[2]['prior_problem'])
        self.assertIn('visual loss', table[4]['prior_problem'])

    def test_no_export_or_grade_change_with_incomplete_input(self):
        with patch('sys.argv', ['campaign62.py', '--root', '.', '--source', '.',
                                '--export', 'ignored', '--partial']), \
                redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            main.main()
        with self.assertRaisesRegex(ValueError, 'Incomplete campaign'):
            main.summarize([fake(1)])
        for change in (dict(max_speed_gap_ms=351.), dict(padded_m=3.99), dict(aim_lead_m=0.),
                       dict(stop_m=10., stop_en_m=[10.0001, 0.]), dict(matched_requests=0)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                main.summarize([dict(fake(738), **change)], partial=True)

    def test_reject_all_previous_log_sources(self):
        self.assertEqual(len(main.prior_logs(self.old)), 1198)
        dev = main.read(main.development61.FILE)
        partial = main.read(main.HERE/'interrupted61.json')['interrupted']['cross3/case-1010']
        for log in (self.old[1]['ulog_sha256'], dev['preflight'][0]['ulog_sha256'],
                    dev['probes']['probe61'][0]['ulog_sha256'], partial['partial_ulog_sha256'],
                    main.read(trials.previous.REPEATS)['crossings']['cross3'][0]['ulog_sha256']):
            with self.subTest(sha=log), self.assertRaisesRegex(ValueError, 'Reused 6.1'):
                main.comparison({}, [dict(fake(2), ulog_sha256=log)], self.old)
        with self.assertRaisesRegex(ValueError, 'Reused 6.0'):
            main.summarize([dict(fake(1), ulog_sha256=main.previous.baseline()[1]['ulog_sha256'])],
                           partial=True)

    def test_900_plus_30_disjoint_and_same_source(self):
        rows = [fake(i) for i in main.CASES]
        hashes = main.fingerprint(main.HERE.parent, main.HERE.parent)
        for group in ('flight', 'ground'):
            self.assertTrue({'app/runway_link.py', 'sitl/mission.py'} <= hashes[group].keys())
        summary, files = main.assets(rows, hashes)
        v = summary['vs61']
        self.assertEqual((v['prior_passed'], v['distance_pairs'], v['landings']['pairs']),
                         (888, 700, 715))
        self.assertEqual(v['before']['time_pairs'], 670)
        self.assertEqual(summary['by_wind_kind']['tail']['vs61']['attempts'], 35)
        self.assertEqual(summary['regression_by_wind']['tail']['vs61']['attempts'], 9)
        self.assertEqual(summary['by_group']['link']['vs61']['distance_pairs'], 0)
        self.assertEqual(summary['prior_failures']['passed'], 12)
        self.assertEqual(v['gained'], [207, 301, 319, 365, 390, 650, 738, 744, 773, 809, 830, 883])
        self.assertEqual(v['before']['recovery']['count'], 1062)
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            for name, blob in files.items():
                (root / name).write_bytes(blob)
            data = draft()
            data['summary'] = trials.summarize(data)
            self.assertEqual(trials.joint(root, data, True)['unique_logs'], 930)
            bad = deepcopy(data)
            bad['crossings']['cross1'][0]['ulog_sha256'] = rows[0]['ulog_sha256']
            with self.assertRaisesRegex(ValueError, 'both studies'):
                trials.joint(root, bad)
            bad = deepcopy(data)
            bad['modules']['app/runway_link.py'] = '0'*64
            with self.assertRaisesRegex(ValueError, 'flight sources'):
                trials.joint(root, bad)
            (root / 'results62.csv').write_bytes(files['results62.csv']+b'\n')
            with self.assertRaisesRegex(ValueError, 'Archive'):
                main.verify(root)

    def test_direct_wind_pairing_and_strict_clearance(self):
        data = draft()
        s = trials.summarize(data)
        for wind in ('tail', 'head'):
            self.assertEqual(s['by_wind'][wind]['after']['attempts'], 6)
            self.assertEqual(s['by_wind'][wind]['after']['verified'], 5)
        self.assertEqual(s['by_side']['-1']['before']['verified'], 15)
        self.assertEqual(s['vs61']['still_failing'], ['cross1/1004', 'cross2/1008'])
        self.assertEqual(s['vs61']['gained'], [])
        self.assertEqual(s['vs61']['lost'], [])
        # Swap the order of the first two repeats of the headwind slot.
        a, b = data['crossings']['cross1'], data['crossings']['cross2']
        a[3], b[3] = b[3], a[3]
        a[0]['review']['minimum_m'] = 4.
        changed = trials.summarize(data)
        self.assertEqual(changed['vs61']['lost'], ['cross1/1001', 'cross2/1004'])
        self.assertEqual(changed['vs61']['gained'], ['cross1/1004'])
        self.assertEqual(changed['vs61']['still_failing'], ['cross2/1008'])
        self.assertEqual(changed['overall']['verified'], 27)
        self.assertEqual(changed['overall']['missions'], 28)

    def test_direct_reject_prior_log_wrong_fixture_and_missing_slot(self):
        data = draft()
        for change in ('log', 'fixture', 'batch', 'uncertainty', 'timing'):
            other = deepcopy(data)
            if change == 'log':
                other['crossings']['cross2'][0]['ulog_sha256'] = self.old[3]['ulog_sha256']
            elif change == 'fixture':
                other['modules']['sitl/crossing59.py'] = '0'*64
            elif change == 'batch':
                other['crossings']['cross3'].pop()
            elif change == 'timing':
                del other['modules']['sitl/mission.py']
            else:
                other['crossings']['cross1'][0]['uncertainty_m'] = .5
            with self.subTest(change=change), self.assertRaises(ValueError):
                trials.summarize(other)

    @unittest.skipUnless(shutil.which('zstd'), 'zstd command required for packed input only')
    def test_zstd_bytes_use_original_sha_and_duplicates_are_visible(self):
        with tempfile.TemporaryDirectory() as d:
            work = main.TrialPath(d)
            raw = b'PX4 ULog hash check' * 4000
            packed = subprocess.check_output(['zstd', '-qc'], input=raw)
            log = Path(d)/'log'/'session'/'test.ulg'
            log.parent.mkdir(parents=True)
            log.with_suffix('.ulg.zst').write_bytes(packed)
            f, = work.glob('log/*/*.ulg')
            self.assertEqual(main.digest(f), hashlib.sha256(raw).hexdigest())
            log.write_bytes(raw)
            self.assertEqual(len(list(work.glob('log/*/*.ulg'))), 2)
            for name in ('trace.json', 'views.json', 'sortie.jsonl'):
                Path(d, name+'.zst').write_bytes(packed)
                self.assertEqual(main.digest(work/name), hashlib.sha256(raw).hexdigest())
                Path(d, name).write_bytes(raw)
                with self.assertRaisesRegex(ValueError, 'Duplicate'):
                    main.digest(work/name)


if __name__ == '__main__':
    unittest.main()
