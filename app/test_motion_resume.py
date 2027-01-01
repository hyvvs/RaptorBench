"""Resuming a ground course after a diversion still requires a clear route."""
from dataclasses import replace
import unittest
from unittest.mock import patch

if __package__:
    from .test_local_guidance import area, camera, cfg, g, limits, pose, sweep
else:
    from test_local_guidance import area, camera, cfg, g, limits, pose, sweep


class Resume(unittest.TestCase):
    def planner(self, **kw):
        plan=g.Planner(area(),limits(),cfg())
        plan._diversion=replace(g._Diversion(.4,102.,True),**kw)
        return plan

    def test_return_to_measured_direction_on_search_only(self):
        plan=self.planner()
        command=plan.step(pose(),sweep(),camera(),100.)
        self.assertEqual(command.state,'SEARCH')
        self.assertAlmostEqual(command.course,.4)
        self.assertTrue(plan.feedback['resume_survey_course'])
        self.assertIsNone(command.distance)
        self.assertIsNone(command.track)

    def test_never_resume_on_uncertain_evidence(self):
        for state in ('ambiguous','uncertain','lost'):
            plan=self.planner()
            cmd=plan.step(pose(),sweep(),replace(camera(),state=state),100.)
            self.assertEqual(cmd.state,'LOST')
            self.assertFalse(plan.feedback['resume_survey_course'])
            self.assertAlmostEqual(cmd.course,0.)
        plan=self.planner()
        cmd=plan.step(pose(),sweep(),camera(0,(55.,0.,0.)),100.)
        self.assertEqual(cmd.state,'ACQUIRE')
        self.assertFalse(plan.feedback['resume_survey_course'])
        cmd=plan.step(pose(100.1),sweep(),camera(1),100.1)
        self.assertTrue(plan.pending)
        self.assertFalse(plan.feedback['resume_survey_course'])
        self.assertEqual(cmd.state,'LOST')

    def test_inactive_and_expired_directions_are_ignored(self):
        for params in (dict(moving=False),dict(until=99.99)):
            plan=self.planner(**params)
            cmd=plan.step(pose(),sweep(),camera(),100.)
            self.assertFalse(plan.feedback['resume_survey_course'])
            self.assertAlmostEqual(cmd.course,0.)
        self.assertIsNone(plan._diversion)

    def test_interception_still_refuses_course_and_does_not_extend_expiry(self):
        plan=self.planner()
        with patch.object(plan.motion,'blocks',return_value=True):
            with self.assertRaises(g.NoLocalRoute):
                plan.step(pose(),sweep(),camera(),100.)
        self.assertEqual(plan._diversion.until,102.)
        self.assertIsNone(plan.last)
        self.assertEqual(set(plan.feedback['turn_vetoes']),{'moving_contact'})

    def test_no_preference_armed_by_boundary_or_static_contact_alone(self):
        plan=g.Planner(area(),limits(),cfg())
        cmd=plan.step(pose(),sweep(26.),camera(),100.)
        self.assertEqual(cmd.state,'AVOID')
        self.assertFalse(plan._diversion and plan._diversion.moving)
        plan=g.Planner(area(),limits(),cfg())
        with patch.object(plan,'_exit',side_effect=lambda end,course: abs(course)>.05):
            cmd=plan.step(pose(),sweep(),camera(),100.)
        self.assertEqual(cmd.state,'AVOID')
        self.assertIsNone(plan._diversion)


if __name__=='__main__':
    unittest.main()
