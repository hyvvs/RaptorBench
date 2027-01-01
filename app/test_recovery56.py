"""Regression cases for ranked diversion and the bounded local retry."""
import math
import unittest

import numpy as np
from shapely import points

if __package__:
    from . import test_vertical_guidance as vt
    from . import test_local_guidance as lt
else:
    import test_vertical_guidance as vt
    import test_local_guidance as lt


class Recovery(unittest.TestCase):
    def setUp(self):
        self.v = vt.Vertical()
        self.v.setUp()
        self.planner = self.v.planner

    def step(self, forward, right, *, tag=0, east=0., bird=None):
        sweep = self.v.evidence((forward, -right, 0.), tag=tag)
        pose = vt.pose(t=sweep.midpoint, east=east, north=0., eas=12., north_mps=12.)
        return self.planner.step(pose, sweep, vt.camera(xyz=bird), 100.)

    def test_rounding_dead_end_rechecks_both_sides_without_erasing_cells(self):
        for side in (-1, 1):
            with self.subTest(side=side):
                self.setUp()
                cmd = self.step(8., side*7.25)
                feedback = self.planner.feedback
                self.assertEqual(cmd.state, 'AVOID')
                self.assertAlmostEqual(cmd.course, 0.)
                self.assertLessEqual(cmd.eas, 12.)
                self.assertTrue(feedback['column_retry'])
                self.assertEqual(feedback['refinement'], 3)
                # The persistent map still has the full cell and sensor radius.
                radius = self.planner.contacts[side*2, 3]
                self.assertGreaterEqual(radius, 3./math.sqrt(2)+1.)
                self.assertGreaterEqual(self.planner.vertical.columns[side*2, 3][2], 3./math.sqrt(2)+1.)

    def test_retry_cannot_clear_a_real_obstruction(self):
        with self.assertRaises(lt.g.NoLocalRoute):
            self.step(8., 3.85)
        self.assertTrue(self.planner.feedback['column_retry'])
        self.assertIsNone(self.planner.last)
        self.assertLessEqual(self.planner.feedback['candidates_checked'], 102)

    def test_no_retry_for_untrusted_height_or_missing_height_window(self):
        with self.assertRaises(lt.g.NoLocalRoute):
            self.step(8., 7.25, tag=5)
        self.assertFalse(self.planner.feedback['column_retry'])
        self.planner.vertical.window = None
        self.assertIsNone(self.planner.vertical.retry_columns(lt.pose()))

    def test_retry_cannot_bypass_target_exclusion(self):
        with self.assertRaises(lt.g.NoLocalRoute):
            self.step(8., 7.25, bird=(24., 0., 0.))
        self.assertTrue(self.planner.feedback['column_retry'])
        self.assertIsNone(self.planner.last)

    def test_early_diversion_is_symmetric_and_does_not_accelerate(self):
        for side in (-1, 1):
            with self.subTest(side=side):
                self.setUp()
                cmd = self.step(20., side*7., east=side*1.)
                self.assertTrue(self.planner.feedback['reserve_turn'])
                self.assertFalse(self.planner.feedback['column_retry'])
                self.assertEqual(cmd.state, 'AVOID')
                self.assertLess(cmd.course*side, 0.)
                self.assertLessEqual(cmd.eas, 12.)

    def test_side_cue_excludes_uncertain_and_receding_obstacles(self):
        contacts = points([[6., 30.], [-6., 30.], [1., 30.], [-5., -20.]])
        left, right = lt.g.crossing_angles((contacts, np.full(4, 3.)), lt.pose(), 0., self.v.l)
        self.assertAlmostEqual(right, math.atan2(6., 30.))
        self.assertAlmostEqual(left, -right)
        self.assertEqual(lt.g.crossing_angles((contacts[2:], np.full(2, 3.)),
                                             lt.pose(), 0., self.v.l), (-math.inf, math.inf))

    def test_exploration_turn_is_not_an_avoidance_event(self):
        planner = lt.g.Planner(lt.area(), lt.limits(), lt.cfg())
        planner.visits[planner._cell(0., lt.limits().horizon_m)] = 3.
        cmd = planner.step(lt.pose(eas=8.), lt.sweep(), lt.camera(), 100.)
        self.assertGreater(abs(cmd.course), .01)
        self.assertEqual(cmd.state, 'SEARCH')
        self.assertFalse(planner.feedback['reserve_turn'])
        self.assertGreater(cmd.eas, 8.)


if __name__ == '__main__':
    unittest.main()
