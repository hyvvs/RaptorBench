"""Reproduce the headwind visual hold and detect altered evidence."""
import unittest

if __package__:
    from . import recovery62 as audit
else:
    import recovery62 as audit


class Recovery(unittest.TestCase):
    def setUp(self):
        self.data = audit.read(audit.trials.REPEATS)
        self.evidence = audit.read(audit.FILE)
        self.failed = self.evidence['clips']['cross2/1004']

    def test_three_headwind_decisions(self):
        summary = audit.verify(self.data, self.evidence)
        runs = summary['runs']
        self.assertEqual([runs[s]['span_ms'] for s in audit.SLOTS], [405, 305, 415])
        self.assertEqual([runs[s]['action'] for s in audit.SLOTS], ['released', 'withheld', 'released'])
        failure = runs['cross2/1004']
        self.assertGreater(failure['last_miss_horizontal_deg'], summary['horizontal_half_angle_deg'])
        self.assertLess(failure['last_miss_vertical_deg'], summary['vertical_half_angle_deg'])
        self.assertLess(failure['stationary_margin_m'], 0.)
        self.assertGreater(failure['moving_min_m'], failure['guard_m'])

    def test_no_extra_frame_or_early_release(self):
        last_miss = self.failed['samples'][-5]
        last_miss[2] = True
        with self.assertRaisesRegex(ValueError, 'View mismatch'):
            audit.verify(self.data, self.evidence)
        last_miss[2] = False
        self.failed['samples'][-2][3] = 0
        with self.assertRaisesRegex(ValueError, 'Hold mismatch'):
            audit.verify(self.data, self.evidence)

    def test_no_omissions_or_swaps(self):
        self.failed['trace'] = self.evidence['clips']['cross1/1004']['trace']
        with self.assertRaisesRegex(ValueError, 'Different recording'):
            audit.verify(self.data, self.evidence)
        del self.evidence['clips']['cross2/1004']
        with self.assertRaisesRegex(ValueError, 'Incomplete'):
            audit.verify(self.data, self.evidence)

    def test_summary_is_recomputed(self):
        self.evidence['summary']['runs']['cross2/1004']['span_ms'] = 350
        with self.assertRaisesRegex(ValueError, 'Different recovery'):
            audit.verify(self.data, self.evidence)
