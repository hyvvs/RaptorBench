"""Integrity, duration and denominator checks for the wind study."""
from pathlib import Path
import tempfile
import unittest

if __package__:
    from . import study58 as s
else:
    import study58 as s


class WindStudy(unittest.TestCase):
    def setUp(self):
        self.data=s.read(s.REFERENCE)
        self.rows=self.data['attempts']

    def copies(self):
        # Distinguish an in-memory test matrix from the published logs.
        for i,r in enumerate(self.rows):
            r['ulog_sha256']=f'{i:064x}'

    def test_reference_cross_checks_original_observations(self):
        s.check_reference(self.data)
        self.assertEqual(len(self.rows),15)
        self.assertEqual(sum(r['air_samples'] for r in self.rows),14217)
        totals=s.group(self.rows,self.rows)
        self.assertEqual(totals['paired_flights'],10)
        self.assertEqual(totals['before']['mean_flight_mae_m'],2.787)
        self.assertEqual(totals['before']['qualified_pct'],61.49)
        self.assertEqual(totals['before']['min_mps'],9.3669)
        self.rows[0]['sortie_sha256']='a'*64
        with self.assertRaisesRegex(ValueError,'observation'):
            s.check_reference(self.data)

    def test_missed_flight_keeps_both_denominators_aligned(self):
        self.copies()
        self.rows[0]=dict(mode='weak_track',wind='calm',outcome='MISSING',
                          landed=False,ulog_sha256=None,reason='No mission report')
        self.rows.reverse()
        self.data['summary']=s.comparison(self.data)
        all_flights=s.verify(self.data)
        self.assertEqual((all_flights['attempts'],all_flights['passed'],all_flights['landed']),(15,14,14))
        calm=self.data['summary']['by_wind']['calm']
        self.assertEqual((calm['observation_attempts'],calm['paired_flights']),(2,1))
        self.assertEqual(calm['before'],calm['after'])
        self.assertEqual(calm['before']['qualified_s'],102.43)
        self.rows[-1]['active_s']=1.
        with self.assertRaisesRegex(ValueError,'Failure'):
            s.verify(self.data)

    def test_rejects_reused_or_missing_logs(self):
        with self.assertRaisesRegex(ValueError,'Reused'):
            s.comparison(self.data)
        self.rows[0]['ulog_sha256']=None
        with self.assertRaisesRegex(ValueError,'evidence'):
            s.check(self.data)
        self.rows[0]['ulog_sha256']=self.rows[1]['ulog_sha256']
        with self.assertRaisesRegex(ValueError,'reused'):
            s.check(self.data)

    def test_cannot_treat_blocked_return_as_observation(self):
        self.rows[2]['mae_m']=0.
        with self.assertRaisesRegex(ValueError,'search-only'):
            s.check(self.data)

    def test_summary_cannot_mask_changed_measurements(self):
        self.copies()
        self.data['summary']=s.comparison(self.data)
        self.rows[0]['mae_m']=5.
        with self.assertRaisesRegex(ValueError,'summary'):
            s.verify(self.data)
        self.rows[0]['clips']=400
        with self.assertRaisesRegex(ValueError,'measurements'):
            s.check(self.data)

    def test_missing_speed_audit_or_battery_reading_is_visible(self):
        self.copies()
        r=self.rows[0]
        for k in ('min_mps','max_mps','air_samples','air_outside'):
            r.pop(k)
        r.update(air_problem='Missing measurements',battery_end_pct=None)
        result=s.comparison(self.data)['by_wind']['all']
        self.assertEqual(result['air_audited'],14)
        self.assertEqual(result['after']['air_audited'],9)
        self.assertEqual(result['after']['battery_pairs'],9)

    def test_check_changed_log_even_on_failure(self):
        with tempfile.TemporaryDirectory() as name:
            folder=Path(name)
            log=folder/'trial1/log/1/log.ulg'
            log.parent.mkdir(parents=True)
            log.write_bytes(b'changed')
            r=dict(self.rows[0],outcome='AUDIT_FAILED')
            with self.assertRaisesRegex(ValueError,'PX4 log'):
                s.attempt(folder,r)
            r['ulog_sha256']=s.digest(log)
            self.assertEqual(s.attempt(folder,r)['reason'],'AUDIT_FAILED')


if __name__=='__main__':
    unittest.main()
