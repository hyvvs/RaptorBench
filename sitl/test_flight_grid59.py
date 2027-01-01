"""Property and detection checks for the launch and battery component grid."""
import json
import random
import unittest
from unittest.mock import patch

if __package__:
    from . import flight_grid59 as grid
else:
    import flight_grid59 as grid


class FlightGrid(unittest.TestCase):
    def test_seeded_grid_is_reproducible_and_finite(self):
        for group, kinds in [('launch', grid.LAUNCH), ('battery', grid.BATTERY)]:
            observed = set()
            for seed in range(160):
                first = grid.run(group, seed)
                self.assertEqual(grid.run(group, seed), first)
                self.assertIs(first['passed'], True, first)
                self.assertTrue(first['detail'].startswith('Expected '))
                self.assertIn('observed', first['detail'])
                self.assertNotIn('/', first['detail'])
                observed.add(first['scenario'])
                json.dumps(first, allow_nan=False)
            self.assertEqual(observed, set(kinds))

    def test_unknown_arguments_rejected(self):
        for args in [('unknown', 0), ('battery', None), ('launch', True)]:
            with self.assertRaises(ValueError):
                grid.run(*args)

    def test_wrong_launch_guard_cannot_count_as_success(self):
        with patch.object(grid.hand_launch, 'verify_parameters', side_effect=ValueError('bad input')):
            row = grid._release(random.Random(1), 'timing_mismatch')
        self.assertIs(row['passed'], False)
        self.assertIn('unexpected rejection', row['detail'])

    def test_invalid_stop_or_false_intercept_cannot_pass(self):
        with patch.object(grid.physics, 'surface_replay',
                          return_value=dict(status='model_stop', stop_distance_m=-.1)):
            for kind in ('descending_ground', 'belly_slide'):
                self.assertFalse(grid._belly(random.Random(2), kind)['passed'])

    def test_missed_return_and_unlatched_return_are_detected(self):
        with patch.object(grid.flight_health.Budget, 'update', return_value=False):
            self.assertFalse(grid._charge(random.Random(3), 'low_charge')['passed'])
        with patch.object(grid.flight_health.Budget, 'update', side_effect=[False, True, False]):
            row = grid._charge(random.Random(3), 'short_time')
            self.assertFalse(row['passed'])
            self.assertIn('return latch lost', row['detail'])

    def test_battery_history_checks_computed_values(self):
        with patch.object(grid.physics, 'capacity', return_value=200.):
            for kind in ('cold_pack', 'capacity_history', 'out_of_history'):
                self.assertFalse(grid._pack(random.Random(4), kind)['passed'])


if __name__ == '__main__':
    unittest.main()
