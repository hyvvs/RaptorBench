"""Sensor timeline fixtures and checks of the archived 5.6 B effort analysis."""
from pathlib import Path
from types import SimpleNamespace
import unittest

import numpy as np

if __package__:
    from . import thrust57 as audit
else:
    import thrust57 as audit


class Effort(unittest.TestCase):
    def setUp(self):
        self.rows = [dict(sent_s=i/10, vision='tracking',
                          command=dict(state='FOLLOW', distance=61., eas=17.),
                          pose=dict(alt=520.-i/10, eas=15.)) for i in range(31)]
        stamps = np.arange(31, dtype=np.int64)*100_000
        self.topics = {
            'tecs_status': dict(timestamp=stamps[::2], throttle_sp=np.ones(16),
                                equivalent_airspeed_sp=np.full(16, 16.5)),
            'actuator_motors': {'timestamp': stamps.copy(), 'control[0]': np.ones(31)},
            'airspeed_validated': dict(timestamp=stamps.copy(),
                                       calibrated_airspeed_m_s=np.full(31, 15.)),
        }
        self.log = SimpleNamespace(get_dataset=lambda name: SimpleNamespace(data=self.topics[name]))

    def run_analysis(self):
        return audit.samples(self.log, self.rows, 55., 5.)

    def test_sustained_shortfall_includes_boundary(self):
        self.assertEqual(audit.shortfalls(self.rows[:21], 55., 5.), [(0., 2.)])
        self.assertEqual(audit.shortfalls(self.rows[:20], 55., 5.), [])
        self.assertEqual(audit.shortfalls(self.rows, 56., 5.), [])
        result = self.run_analysis()
        self.assertEqual(result['shortfall_s'], 3.)
        self.assertEqual(result['motor_high'], 16)
        self.assertEqual(result['request_tecs_mae_mps'], .5)
        self.assertEqual(result['tecs_calibrated_mae_mps'], 1.5)
        self.assertEqual(result['drop_from_start_m'], 3.)

    def test_no_interpolation_through_gap_or_uncertain_view(self):
        self.assertEqual(audit.shortfalls(self.rows[:14]+self.rows[16:], 55., 5.), [])
        self.rows[15]['vision'] = 'uncertain'
        result = self.run_analysis()
        self.assertEqual(result['shortfall_samples'], 0)
        self.assertIsNone(result['tecs_sp_mps'])
        self.assertEqual(result['active_motor_high'], 16)

    def test_no_future_or_stale_measurement(self):
        for start in (.001, -.151):
            with self.assertRaisesRegex(ValueError, 'stale'):
                audit.prior(np.array([start]), np.array([0.]))

    def test_gap_and_invalid_values(self):
        self.topics['tecs_status']['timestamp'] = self.topics['tecs_status']['timestamp'].copy()
        self.topics['tecs_status']['timestamp'][7] += 150_000
        with self.assertRaisesRegex(ValueError, 'Incomplete'):
            self.run_analysis()
        self.topics['tecs_status']['timestamp'][7] -= 150_000
        self.topics['actuator_motors']['control[0]'][6] = float('nan')
        with self.assertRaisesRegex(ValueError, 'Invalid'):
            self.run_analysis()

    def test_conflicting_duplicate_poses_cannot_extend_window(self):
        self.rows[12]['sent_s'] = self.rows[11]['sent_s']
        with self.assertRaisesRegex(ValueError, 'request'):
            self.run_analysis()

    def test_published_report_matches_archived_inputs_and_summary(self):
        data = audit.read(Path(__file__).with_name('thrust57.json'))
        archive = audit.read(audit.review56.ARCHIVE)
        pins = audit.review56.checked(archive)['follow56b']
        self.assertEqual(data['px4_sha256'], archive['px4_sha256'])
        self.assertEqual(data['summary'], audit.summarize(data['attempts']))
        self.assertEqual(data['summary']['failed'], [662, 711, 830])
        self.assertEqual(len(data['attempts']), 38)
        for row, pin in zip(data['attempts'], sorted(pins, key=lambda x:x['id']), strict=True):
            for key in ('id', 'outcome', 'ulog_sha256'):
                self.assertEqual(row[key], pin[key])
            self.assertEqual(row['sortie_sha256'], pin['sortie.jsonl_sha256'])
            if row['outcome'] == 'PASS':
                self.assertEqual(row['mae_m'], pin['mae_m'])
                self.assertEqual(row['shortfall_s'], pin['speed_shortfall_s'])
            self.assertLessEqual(row['motor_high'], row['shortfall_samples'])
            self.assertLessEqual(row['tecs_high'], row['shortfall_samples'])
            self.assertLessEqual(row['shortfall_samples'], row['active_samples'])


if __name__ == '__main__':
    unittest.main()
