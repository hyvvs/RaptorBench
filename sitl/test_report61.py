"""Independent checks for the post-flight evidence and the offline reader."""
from copy import deepcopy
import unittest

import numpy as np

if __package__:
    from . import arrival61 as travel, brief61 as brief
else:
    import arrival61 as travel
    import brief61 as brief

trials = travel.trials


class Travel(unittest.TestCase):
    def test_constant_speed_reaches_horizon_and_truncates(self):
        time = np.arange(0., 4.01, .01)
        speed = np.full_like(time, 12.5)
        full = travel.interval(time, speed, 12.5, 12.5)
        self.assertTrue(full['complete'])
        self.assertEqual(full['mean_speed_mps'], 12.5)
        self.assertEqual(full['max_excursion_m'], 0.)
        partial = travel.interval(time[:120], speed[:120], 12.5, 12.5)
        self.assertFalse(partial['complete'])
        self.assertEqual(partial['max_excursion_m'], 0.)

    def test_upper_and_lower_limits(self):
        t = np.linspace(0., 2., 41)
        high = travel.interval(t, np.ones_like(t)*24., 12., 12.)
        low = travel.interval(t, np.ones_like(t)*10., 14., 14.)
        self.assertAlmostEqual(high['max_excursion_m'], 34./24., places=4)
        self.assertAlmostEqual(low['max_excursion_m'], 4.6, places=4)
        # Through one second the full low-speed range is retained.
        self.assertEqual(travel.interval(t[:21], np.ones(21)*10., 14., 14.)['max_excursion_m'], 0.)

    def test_transition_just_after_one_second(self):
        # The lower bound jumps to 12.25 m at one second. A flight at
        # 12.24 m/s has recovered at 1.05 s, the next reported sample.
        t = np.linspace(0., 1.05, 22)
        result = travel.interval(t, np.ones_like(t)*12.24, 13.2, 13.2)
        self.assertAlmostEqual(result['max_excursion_m'], .01, places=5)

    def test_missing_duplicate_and_nonfinite_data(self):
        for t, v in [([0., .2], [12., 12.]), ([0., 0.], [12., 12.]),
                     ([0., .05], [12., np.nan]), ([0.], [12.]), ([0., .05], [12.])]:
            with self.subTest(t=t, v=v), self.assertRaisesRegex(ValueError, 'Missing travel'):
                travel.interval(np.array(t), np.array(v), 12., 12.)

    def test_missing_crossing_and_invalid_incident(self):
        study = trials.read(trials.previous.REPEATS)
        logs = {k: [] for k in trials.logset(study)}
        self.assertEqual(travel.summarize(study, logs)['logs'], 30)
        logs.popitem()
        with self.assertRaisesRegex(ValueError, 'Missing crossing'):
            travel.summarize(study, logs)
        failures = {r['ulog_sha256']: [] for r in trials.index(study).values() if not trials.verified(r)}
        travel.validate_incidents(study, failures)
        broken = deepcopy(failures)
        next(iter(broken.values())).append(dict(offset_s=.5, candidates=4, withheld='stop',
                                                vetoes=dict(moving_contact=3)))
        with self.assertRaisesRegex(ValueError, 'Inconsistent turn'):
            travel.validate_incidents(study, broken)


class Published(unittest.TestCase):
    def test_full_report(self):
        self.assertEqual(brief.render().encode(), brief.OUTPUT.read_bytes())
        page = brief.OUTPUT.read_text()
        self.assertEqual(page.count('"points":'), 30)
        self.assertNotIn('src="http', page)
        self.assertIn('Tailwind crossings verified', page)
        self.assertIn('6.0 passed 890 of 900', page)
