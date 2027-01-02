"""Reproduce the off-axis approach preceding a turn and a visual interruption."""
from dataclasses import replace
import math
import unittest
from unittest.mock import patch

if __package__:
    from . import test_local_guidance as local
else:
    import test_local_guidance as local

g=local.g


class FramingReserve(unittest.TestCase):
    def setUp(self):
        self.l=local.limits()
        self.planner=g.Planner(local.area(),self.l,local.cfg())

    def test_symmetric_bound_with_crab_and_wrapped_headings(self):
        for heading in (0., math.pi-.04, -math.pi+.04):
            for side in (-1.,1.):
                p=local.pose(yaw=heading)
                course=g.wrap(heading+side*.12)
                line=g.wrap(heading+side*.31)
                initial=g.wrap(heading+side*.14)
                result=g.framing_reserve(initial,line,course,p,9.,self.l)
                self.assertAlmostEqual(g.wrap(result-initial),side*.14)
                self.assertLessEqual(abs(g.wrap(result-line)),.35)

    def test_declines_centred_closing_and_already_corrected_view(self):
        for line,roll,request in ((.1,0.,.01), (.28,.4,.01), (.27,0.,.22), (.27,0.,.42)):
            self.assertEqual(g.framing_reserve(request,line,0.,local.pose(roll=roll),9.,self.l),
                             request)

    def approach(self,i,*,sweep=None,missing=False,forward=55.):
        p=local.pose(t=100.+.1*i)
        img=local.camera(i,None if missing else (forward,8.+.7*i,0.))
        if missing:
            img=replace(img,state='ambiguous')
        return self.planner.step(p,sweep or local.sweep(),img,p.stamp)

    def test_only_continuing_track_and_no_steering_on_lost_frame(self):
        for i in range(5):
            self.approach(i)
            self.assertEqual(self.planner.feedback['framing_reserve_rad'],0.)
        for i in range(5,11):
            self.assertEqual(self.approach(i).state,'FOLLOW')
            self.assertGreater(self.planner.feedback['framing_reserve_rad'],0.)
        hold=self.approach(11,missing=True)
        self.assertEqual(self.planner.feedback['framing_reserve_rad'],0.)
        self.assertEqual(hold.state,'LOST')
        self.assertIsNone(self.planner.track.velocity)
        for i in range(12,17):
            self.assertNotEqual(self.approach(i).state,'FOLLOW')
            self.assertEqual(self.planner.feedback['framing_reserve_rad'],0.)
            self.assertEqual(len(self.planner.pending),1)

    def test_no_framing_at_close_range_or_with_a_contact(self):
        for i in range(7):
            self.approach(i,forward=35.)
            self.assertEqual(self.planner.feedback['framing_reserve_rad'],0.)
        self.setUp()
        for i in range(7):
            self.approach(i)
        self.assertGreater(self.planner.feedback['framing_reserve_rad'],0.)
        self.approach(7,sweep=local.sweep(25.))
        self.assertEqual(self.planner.feedback['framing_reserve_rad'],0.)

    def test_screening_still_blocks_every_turn(self):
        for i in range(7):
            previous=self.approach(i)
        with patch.object(self.planner.motion,'blocks',return_value=True):
            with self.assertRaises(g.NoLocalRoute):
                self.approach(7)
        self.assertGreater(self.planner.feedback['framing_reserve_rad'],0.)
        self.assertIn('moving_contact',self.planner.feedback['turn_vetoes'])
        self.assertIs(self.planner.last,previous)


if __name__=='__main__':
    unittest.main()
