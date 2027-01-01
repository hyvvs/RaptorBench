"""Known controls, fault source discrimination and mutation tests for the grid."""
import json
import random
import unittest
from unittest.mock import patch

if __package__:
    from . import fault_grid58 as grid
else:
    import fault_grid58 as grid


class FaultGrid(unittest.TestCase):
    def test_runs_every_fault_type_and_clean_controls(self):
        for group, cases in grid.CASES.items():
            for case in cases:
                with self.subTest(group=group, case=case):
                    result = grid._HANDLERS[group](random.Random(71771), case)
                    self.assertIs(result['passed'], True, result)
                    self.assertEqual(result['scenario'], case)
                    self.assertIn('Expected', result['detail'])
                    self.assertNotIn('/', result['detail'])
                    json.dumps(result, allow_nan=False)

    def test_reproducible_without_global_randomness(self):
        state = random.getstate()
        for group in grid.CASES:
            seed = 891141
            self.assertEqual(grid.run(group, seed), grid.run(group, seed))
        self.assertEqual(random.getstate(), state)
        for group, seed in [('x', 5), ('recovery', 4.5), ('telemetry', True)]:
            with self.assertRaises(ValueError):
                grid.run(group, seed)

    def test_wrong_exception_cannot_win_a_negative_control(self):
        with patch.object(grid.scan, 'continuity', side_effect=ValueError('unrelated')):
            row = grid._sensor(random.Random(0), 'scan_gap')
        self.assertFalse(row['passed'])
        with patch.object(grid.route_recovery, 'screen', side_effect=ValueError('unrelated')):
            row = grid._recovery(random.Random(0), 'lost_bird')
        self.assertFalse(row['passed'])
        with patch.object(grid.route_recovery, 'recheck', return_value=None):
            row = grid._recovery(random.Random(0), 'new_detection')
        self.assertFalse(row['passed'])

    def test_planner_exhaustion_is_a_prerequisite(self):
        with patch.object(grid.guidance.Planner, 'step', return_value=None):
            row = grid._recovery(random.Random(0), 'reviewed_route')
        self.assertFalse(row['passed'])
        self.assertIn('no local route', row['detail'])

    def test_missing_guards_and_unexpected_failure_are_retained(self):
        with patch.object(grid.flight_health.LinkWatch, 'check', return_value=None):
            for case in ('bridge_gap', 'queued_attitude', 'receipt_expiry'):
                self.assertFalse(grid._telemetry(random.Random(12), case)['passed'])
        with patch.dict(grid._HANDLERS, telemetry=lambda *args: 1/0):
            row = grid.run('telemetry', 5)
        self.assertFalse(row['passed'])
        self.assertIn('ZeroDivisionError', row['detail'])

    def test_single_false_rejection_is_a_failure(self):
        with patch.object(grid.flight_health.LinkWatch, 'check',
                          side_effect=ValueError('guidance age')):
            self.assertFalse(grid._telemetry(random.Random(0), 'steady')['passed'])
            self.assertFalse(grid._telemetry(random.Random(0), 'request_gap')['passed'])


if __name__ == '__main__':
    unittest.main()
