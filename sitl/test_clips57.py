"""Integrity checks for the 5.7 B wind observation table."""
import unittest

if __package__:
    from . import clips57 as audit
else:
    import clips57 as audit


class Clips(unittest.TestCase):
    def setUp(self):
        self.data = audit.read(audit.HERE/'clips57.json')
        self.rows = self.data['flights']

    def test_published_summary_and_scope(self):
        summary = audit.verify(self.data)
        self.assertEqual(len(self.rows), 10)
        self.assertEqual(summary['weak_track']['clips'], 13)
        self.assertEqual(summary['vertical']['clips'], 20)
        self.assertEqual(summary['all_flights']['qualified_s'], 737.28)
        self.assertEqual(summary['all_flights']['share_percent'], 61.49)

    def test_cannot_duplicate_flight_or_swap_hashes(self):
        with self.assertRaisesRegex(ValueError, 'repeated'):
            audit.summarize(self.rows[1:]+[self.rows[1]])
        self.rows[0]['ulog_sha256'] = self.rows[1]['ulog_sha256']
        with self.assertRaisesRegex(ValueError, 'wind log'):
            audit.summarize(self.rows)

    def test_rejects_bad_duration_or_changed_threshold(self):
        self.data['minimum_s'] = 1
        with self.assertRaisesRegex(ValueError, 'settings'):
            audit.verify(self.data)
        self.rows[0]['qualified_s'] = 1.
        with self.assertRaisesRegex(ValueError, 'durations'):
            audit.summarize(self.rows)

    def test_pooled_time_includes_zero_clip_flights(self):
        self.rows[0].update(clips=0, qualified_s=0.)
        summary = audit.summarize(self.rows)['all_flights']
        self.assertEqual(summary['flights_without_clips'], 1)
        self.assertEqual(summary['active_s'], 1198.985)
        self.assertEqual(summary['share_percent'],
                         round(100*sum(r['qualified_s'] for r in self.rows)/1198.985, 2))


if __name__ == '__main__':
    unittest.main()
