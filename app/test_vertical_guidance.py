"""Integration of full sweeps, persistent altitude exclusions and local steering."""
from dataclasses import replace
import unittest

import numpy as np

if __package__:
    from .test_local_guidance import area, camera, cfg, g, pose, scan, sweep
    from .test_horizon_scan import fixture, rays
else:
    from test_local_guidance import area, camera, cfg, g, pose, scan, sweep
    from test_horizon_scan import fixture, rays


class Vertical(unittest.TestCase):
    def setUp(self):
        self.l = g.Limits(9.1,15.,20.,23.,1.5,65.,6.,65.,100.,143.,22.,.35,
                          3.,4.,34.,45.,14.,3.,1.,120.,20.)
        self.planner = g.Planner(area(),self.l,cfg())

    def evidence(self,*extra,i=0,tag=0,slope=.75):
        fan=rays(np.arange(0.,360.,2.5)+1.25,np.arange(-slope,slope+.001,.025),57.)
        cloud=fixture(fan+list(extra),[0]*len(fan)+[tag]*len(extra))
        cloud=replace(cloud,received=100.+.1*i,ordinal=i+1)
        return scan.evidence(cloud,roll=0.,pitch=0.,now=cloud.received,max_m=45.,
                             half_height_m=4.,cell_m=3.,uncertainty_m=1.,start_m=14.)

    def step(self,obs,i=0,**kw):
        p=pose(100.+.1*i,eas=12.,north_mps=12.,**kw)
        return self.planner.step(p,obs,camera(i),p.stamp)

    def test_position_overlaps_only_the_rounded_edge_of_a_cell(self):
        # The coarse cell is 6.09 m away. A radius of 3/sqrt(2) plus
        # sensor uncertainty and the aircraft margin needs 6.12 m.
        # The original measured point remains clearly outside that disk.
        obs=self.evidence((0.,-7.3,0.))
        p=pose(t=obs.midpoint,east=-.09,north=0.,eas=12.,north_mps=12.)
        cmd=self.planner.step(p,obs,camera(),100.)
        self.assertEqual(self.planner.feedback['refined_columns'],1)
        self.assertEqual(cmd.state,'AVOID')
        self.assertLessEqual(cmd.eas,p.eas)
        self.assertGreaterEqual(self.planner.contacts[(2,0)],3./np.sqrt(2)+1.)
        points,r=self.planner.vertical._contacts(p,100.,100.)
        self.assertAlmostEqual(points[0].x,7.21,places=5)
        self.assertGreaterEqual(r[0],self.l.uncertainty_m)
        self.assertLessEqual(abs(points[0].x-7.21)+self.l.uncertainty_m,r[0])

    def test_refined_column_covers_earlier_points_and_keeps_worst_timing_error(self):
        obs=self.evidence((0.,-7.35,0.),(.3,-7.2,0.))
        p=pose(t=obs.midpoint,east=-.09,north=0.,eas=12.,north_mps=12.)
        m=self.planner.vertical
        m._remember(obs,p,self.planner.contacts)
        m._remember(self.evidence((0.,-6.75,0.),i=1),replace(p,stamp=p.stamp+.09),self.planner.contacts)
        points,r=m._contacts(p,100.,100.)
        self.assertEqual(m.refined,1)
        for x,y in [(7.35,0.),(7.2,.3),(6.75,0.)]:
            self.assertLessEqual(np.hypot(points[0].x-(x-.09),points[0].y-y)
                                 +1.+.01*self.l.max_ground,r[0])
        m._remember(self.evidence(i=2),replace(p,stamp=p.stamp+.2),self.planner.contacts)
        self.assertAlmostEqual(m._contacts(p,100.,100.)[1][0],r[0])

    def test_refinement_never_erases_real_contact_unknown_or_tagged_data(self):
        for x,tag in [(3.9,0),(7.3,5)]:
            self.setUp()
            obs=self.evidence((0.,-x,0.),tag=tag)
            p=pose(t=obs.midpoint,east=-.09,north=0.,eas=12.,north_mps=12.)
            with self.assertRaises(ValueError):
                self.planner.step(p,obs,camera(),100.)
            self.assertEqual(self.planner.vertical.refined,0)

    def test_segment_refinement_is_opt_in_and_conservative(self):
        obs=self.evidence((8.,-7.25,0.))
        p=pose(t=obs.midpoint,east=0.,north=0.,eas=12.,north_mps=12.)
        m=self.planner.vertical
        m._remember(obs,p,self.planner.contacts)
        points,r=m._contacts(p,100.,100.,0.)
        self.assertEqual(m.refined,0)
        self.assertEqual(points[0].x,6.)
        m.refine_lead=True
        points,r=m._contacts(p,100.,100.,0.)
        self.assertEqual(m.refined,1)
        self.assertAlmostEqual(points[0].x,7.25)
        self.assertGreaterEqual(r[0],self.l.uncertainty_m)
        m._contacts(p,100.,100.,-1.6)
        self.assertEqual(m.refined,0)
        # A previous real endpoint on the segment cannot be refined away.
        m._remember(self.evidence((8.,-.1,0.)),p,self.planner.contacts)
        points,r=m._contacts(p,100.,100.,0.)
        self.assertTrue(any(abs(point.x)<=radius for point,radius in zip(points,r)))

    def test_climb_and_keep_a_lateral_alternative(self):
        cmd=self.step(self.evidence((32.,0.,-4.5)))
        self.assertEqual(self.planner.feedback["vertical_action"],"CLIMB")
        self.assertEqual(cmd.state,'AVOID')
        self.assertGreater(abs(cmd.course),.05)
        self.assertAlmostEqual(cmd.altitude,100.3)
        self.assertLessEqual(cmd.eas,12.)
        # Disappearance does not erase the previous low obstacle.
        cmd=self.step(self.evidence(i=1),i=1)
        self.assertGreater(abs(cmd.course),.05)
        self.assertGreater(cmd.altitude,100.3)
        self.assertTrue(self.planner.contacts)

    def test_descent_never_relies_on_the_requested_altitude(self):
        cmd=self.step(self.evidence((32.,0.,4.5)))
        self.assertEqual(self.planner.feedback["vertical_action"],"DESCEND")
        self.assertLess(cmd.altitude,100.)
        self.assertGreater(abs(cmd.course),.05)
        self.assertLessEqual(cmd.eas,12.)
        self.assertEqual(self.planner.vertical.goal,self.planner.feedback['vertical_goal_amsl_m'])

    def test_measured_clearance_removes_lateral_veto_but_keeps_memory(self):
        self.step(self.evidence((32.,0.,-4.5)))
        # Hold enough time for both the aircraft AND previous request to clear.
        for i in range(1,7):
            self.step(self.evidence(i=i),i=i,alt=100.+min(i*.5,2.2))
        m=self.planner.vertical
        self.assertIsNone(m._contacts(pose(),102.,103.))
        self.assertIsNotNone(m._contacts(pose(),100.,103.))
        self.assertGreater(len(self.planner.contacts),0)

    def test_tagged_and_opposing_contacts_allow_only_lateral(self):
        for obs in (self.evidence((32.,0.,-4.5),tag=5),
                    self.evidence((32.,0.,-4.5),(32.,0.,4.5)),
                    self.evidence((32.,0.,0.))):
            self.setUp()
            cmd=self.step(obs)
            self.assertEqual(cmd.altitude,100.)
            self.assertIsNone(self.planner.feedback['vertical_action'])
            self.assertGreater(abs(cmd.course),.05)

    def test_no_blind_climb_on_missing_witnesses(self):
        # The upper ceiling is sampled at 5.25 m at the inner gate.
        cmd=self.step(self.evidence((32.,0.,-4.5),slope=.375))
        self.assertAlmostEqual(cmd.altitude,100.)
        self.assertEqual(self.planner.feedback['vertical_action'],'HOLD')
        self.assertGreater(abs(cmd.course),.05)

    def test_follow_reserves_room_for_the_next_sweep(self):
        for i in range(6):
            p=pose(100.+.1*i,eas=12.,north_mps=12.,alt=99.-.01*i)
            obs=self.evidence(i=i,slope=.5)
            cmd=self.planner.step(p,obs,camera(i,(60.,0.,-5.)),p.stamp)
            self.assertLessEqual(cmd.altitude-p.alt,1.1+1e-8)
            self.assertIsNone(self.planner.feedback['vertical_action'])

    def test_ceiling_and_floor(self):
        for alt,sign in ((139.,-1),(69.,1)):
            self.setUp()
            self.step(self.evidence((32.,0.,sign*4.5)),alt=alt)
            self.assertIsNone(self.planner.feedback['vertical_action'])

    def test_no_escape_through_obstacle_before_altitude_response(self):
        with self.assertRaises(g.NoLocalRoute):
            self.step(self.evidence((10.,0.,-4.5)))

    def test_flat_legacy_contact_not_cleared_by_switching_inputs(self):
        self.step(sweep(32.))
        cmd=self.step(self.evidence((32.,0.,-10.),i=1),i=1)
        self.assertGreater(abs(cmd.course),.05)
        self.assertIsNone(self.planner.feedback['vertical_action'])

    def test_previous_altitude_command_and_projected_climb_are_screened(self):
        with self.assertRaisesRegex(ValueError,'Response leaves'):
            self.step(self.evidence(),alt=138.5,climb=3.)
