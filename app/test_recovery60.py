"""Soft steering preferences, tested without a vehicle."""
from dataclasses import replace
import math
import unittest
from unittest.mock import patch

if __package__:
    from . import test_vertical_guidance as fixture
else:
    import test_vertical_guidance as fixture

g=fixture.g


class CourseReview(unittest.TestCase):
    def setUp(self):
        self.v=fixture.Vertical()
        self.v.setUp()
        self.l=self.v.l
        self.p=fixture.pose(eas=12.,north_mps=12.)

    def test_rollout_predicts_widening_on_both_sides_of_south(self):
        for side in (-1,1):
            p=replace(self.p,yaw=side*(math.pi-.04),roll=-side*.32)
            line=g.wrap(p.yaw+side*.34)
            pressure=g.rollout_view(line,p,12.,self.l)
            self.assertGreater(pressure,0.)
            self.assertLess(pressure,1.)
            self.assertEqual(g.rollout_view(line,replace(p,roll=-p.roll),12.,self.l),0.)
            self.assertEqual(g.rollout_view(p.yaw,p,12.,self.l),0.)

    def test_declines_ambiguous_moving_or_untimely_side_cues(self):
        hist=[(100+i*.1,g.Echo(6.,35.,1.)) for i in range(4)]
        check=lambda series:g.steady_diversion(series,self.p,0.,self.l)
        self.assertLess(check([hist]),0.)
        for series in ([],[hist,hist],[hist[:-1]],
                       [[(100.+i*.03,v) for i,(_,v) in enumerate(hist)]],
                       [[(100.+i*.2,v) for i,(_,v) in enumerate(hist)]],
                       [[(t,g.Echo(.5,35.,1.)) for t,_ in hist]],
                       [[(t,g.Echo(6.,-35.,1.)) for t,_ in hist]],
                       [[(t,g.Echo(6.+.4*i,35.,1.)) for i,(t,_) in enumerate(hist)]]):
            self.assertEqual(check(series),0.)

    def step(self,i,side,*,missing=False):
        point=(39.-1.2*(i-5)+.6,-6.*side,0.)
        scan=self.v.evidence(*([point] if i>=5 else []),i=i)
        p=replace(self.p,stamp=100.+.1*i,north=1.2*i)
        image=fixture.camera(i,None if missing else (55.,8.*side,0.))
        return self.v.planner.step(p,scan,image,p.stamp)

    def test_steady_turn_waits_for_evidence_on_either_side(self):
        for side in (-1,1):
            self.setUp()
            for i in range(8):
                previous=self.step(i,side)
                self.assertEqual(self.v.planner.feedback['steady_diversion_rad'],0.)
            current=self.step(8,side)
            self.assertLess(self.v.planner.feedback['steady_diversion_rad']*side,0.)
            self.assertEqual(current.state,'AVOID')
            self.assertLess(current.course*side,0.)
            self.assertLessEqual(current.eas,previous.eas)
            self.step(9,side,missing=True)
            self.assertEqual(self.v.planner.feedback['steady_diversion_rad'],0.)
            self.assertEqual(self.v.planner.feedback['rollout_view_weight'],0.)

    def test_static_preference_cannot_override_motion_veto(self):
        for i in range(8):
            last=self.step(i,1)
        with patch.object(self.v.planner.motion,'blocks',return_value=True):
            with self.assertRaises(g.NoLocalRoute):
                self.step(8,1)
        self.assertIs(self.v.planner.last,last)
        self.assertIn('moving_contact',self.v.planner.feedback['turn_vetoes'])

    def test_no_bearing_weight_during_visual_interruption(self):
        planner=self.v.planner
        for i in range(6):
            p=replace(self.p,stamp=100.+i*.1,north=1.2*i)
            planner.step(p,self.v.evidence(i=i),fixture.camera(i,(55.,27.,0.)),p.stamp)
        self.assertGreater(planner.feedback['rollout_view_weight'],0.)
        lost=replace(fixture.camera(6),state='ambiguous')
        p=replace(p,stamp=100.6,north=7.2)
        planner.step(p,self.v.evidence(i=6),lost,p.stamp)
        self.assertEqual(planner.feedback['rollout_view_weight'],0.)
        self.assertEqual(planner.feedback['last_positions_held'],1)


if __name__=='__main__':
    unittest.main()
