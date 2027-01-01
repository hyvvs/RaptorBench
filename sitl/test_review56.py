"""Integrity and denominator tests for the focused 5.6 SIH report."""
import unittest

if __package__:
    from . import review56 as r
else:
    import review56 as r


class Review(unittest.TestCase):
    def setUp(self):
        self.data = r.read(r.ARCHIVE)
        self.runs = self.data['trials']

    def test_published_results(self):
        self.assertEqual(self.data['summary'], r.summarize(self.data))
        self.assertEqual(sum(map(len, self.runs.values())), 209)
        self.assertEqual(len(r.FULL), 38)

    def test_rejects_repeated_log_across_different_flights(self):
        self.runs['follow56d'][3]['ulog_sha256'] = self.runs['baseline56'][0]['ulog_sha256']
        with self.assertRaisesRegex(ValueError, 'ULog'):
            r.checked(self.data)

    def test_rejects_missing_case_and_changed_seed(self):
        self.runs['follow56a'].pop()
        with self.assertRaisesRegex(ValueError, 'Wrong case set'):
            r.checked(self.data)
        self.setUp()
        self.runs['follow56d'][4]['seed'] += 1
        with self.assertRaisesRegex(ValueError, 'seed'):
            r.checked(self.data)

    def test_landing_alone_cannot_grant_a_pass(self):
        row = next(x for x in self.runs['baseline56'] if x.get('last_phase') == r.LAND
                   and x['outcome'] == 'FAIL')
        row['outcome'] = 'PASS'
        with self.assertRaisesRegex(ValueError, 'failure detail'):
            r.checked(self.data)

    def test_rejects_unknown_clearance_or_excessive_gap(self):
        row = next(x for x in self.runs['follow56d'] if x['outcome'] == 'PASS')
        for field, value in [('maximum', 251), ('padding', row['minimum_horizontal_m']),
                             ('seconds', row['follow_s'] + 1)]:
            key = {'maximum': 'max_request_interval_ms', 'padding': 'padded_horizontal_m',
                   'seconds': 'supported_s'}[field]
            with self.subTest(key=key):
                with self.assertRaisesRegex(ValueError, 'Incomplete'):
                    r.check_flight(dict(row, **{key: value}))

    def test_rejects_missing_early_return_evidence_or_ground_takeoff(self):
        self.runs['blockedOld56'][0]['recovery']['no_guidance_after_rejection'] = False
        with self.assertRaisesRegex(ValueError, 'return'):
            r.checked(self.data)
        self.setUp()
        self.runs['ground56d'][0]['takeoff'] = True
        with self.assertRaisesRegex(ValueError, 'Ground'):
            r.checked(self.data)

    def test_pairs_by_id_and_pools_time_only_for_common_passes(self):
        a = dict(id=1, outcome='PASS', mae_m=1., follow_s=1., supported_s=0.,
                 speed_shortfall_s=0., minimum_horizontal_m=8., min_mps=11.,
                 max_request_interval_ms=105., interruptions=2)
        b = dict(a, id=2, mae_m=3., follow_s=9., supported_s=8.)
        c = dict(a, id=3, mae_m=99., follow_s=99.)
        data = r.paired([a, b, c], [dict(c, outcome='FAIL'), b, dict(a, mae_m=.5)])
        self.assertEqual(data['ids'], [1, 2])
        self.assertEqual(data['before']['mean_flight_mae_m'], 2.)
        self.assertEqual(data['after']['mean_flight_mae_m'], 1.75)
        self.assertEqual(data['before']['supported_percent'], 80.)
        self.assertEqual(data['improved'], 1)
        self.assertIsNone(r.paired([a], [b])['before'])


if __name__ == '__main__':
    unittest.main()
