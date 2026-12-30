"""Small synthetic envelopes for geometry regression only. No craft calibration."""
import math
from dataclasses import replace
from types import SimpleNamespace as NS
import unittest

if __package__:
    from . import local_guidance as g, horizon_scan as scan, bird_stream, field_area
    from .test_horizon_scan import ring, fixture
else:
    import local_guidance as g, horizon_scan as scan, bird_stream, field_area
    from test_horizon_scan import ring, fixture

def limits():
    return g.Limits(7,9,11,13,1.5,50,2,70,100,130,13,.4,2,1,29,39,12,2,.25,180,25)

def area():
    return field_area.Area((field_area.Shape(True,((41.,2.),),500.),))

def cfg():
    return NS(selection=NS(digest='f'*64,class_id=3,label='kite'),desired=55.,minimum=12.)

def pose(t=100.,**kw):
    d=dict(stamp=t,east=0.,north=(t-100)*9,alt=100.,east_mps=0.,north_mps=9.,climb=0.,
           eas=9.,roll=0.,pitch=0.,yaw=0.)
    if __package__:
        from .flight_input import Pose
    else:
        from flight_input import Pose
    return Pose(**(d|kw))

def camera(i=0,xyz=None,t=None):
    if t is None:
        t=100.+.1*i
    args=(i,t,'tracking' if xyz else 'searching',1,'f'*64,3,'kite')
    if xyz is None:
        return bird_stream.Sample(*args)
    length=math.hypot(*xyz)
    return bird_stream.Sample(*args,(1,1),tuple(x/length for x in xyz),xyz,
                              length,length-.5,length+.5,.98)

def sweep(hit=None):
    ranges=[36.]*72
    hits=[None]*72
    if hit is not None:
        hits[0]=ranges[0]=hit
    return scan.Evidence(tuple(ranges),hit,72,tuple(hits))

class Local(unittest.TestCase):
    def setUp(self):
        self.planner=g.Planner(area(),limits(),cfg())

    def seq(self,xyz,obs=None):
        for i in range(7):
            p=pose(100.+i*.1)
            cmd=self.planner.step(p,obs or sweep(),camera(i,xyz(i)),p.stamp)
        return cmd

    def test_crosswind_view_offset_and_heading_wrap(self):
        # Recorded geometry before the missed crosswind diversion.
        for direction in (1.,-1.):
            for rotation in (0.,math.pi,-math.pi,4.35):
                def angle(deg):
                    return g.wrap(rotation+direction*math.radians(deg))
                args=angle(-66.),angle(-61.4),angle(-67.7),angle(-77.2)
                self.assertAlmostEqual(g.wrap(g.center_visible_course(*args,False)-args[0]),0.)
                wanted=g.center_visible_course(*args,True)
                self.assertAlmostEqual(g.wrap(wanted-args[0]),direction*math.radians(5.44))
                self.assertLessEqual(abs(g.wrap(wanted-args[1])),.35)

    def test_crosswind_correction_only_when_nose_points_away(self):
        self.assertAlmostEqual(g.center_visible_course(0.,.3,-.25,0.,True),0.)
        self.assertAlmostEqual(g.center_visible_course(0.,.1,.2,0.,True),0.)
        self.assertAlmostEqual(g.center_visible_course(.94,.6,.4,0.,True),.95)
        self.assertAlmostEqual(g.center_visible_course(.5,.6,.4,0.,True),.5+math.radians(8))

    def test_change_in_course_and_speed(self):
        cmd=self.seq(lambda i:(70+.1*i,8+.25*i,-3.))
        self.assertEqual(cmd.state,'FOLLOW')
        self.assertGreater(cmd.course,.03)
        self.assertGreater(cmd.eas,9.)
        self.assertGreater(cmd.altitude,100.)
        self.assertAlmostEqual(self.planner.track.velocity[0],2.5)
        self.assertAlmostEqual(self.planner.track.velocity[1],10.)
        self.assertLessEqual(cmd.eas,9.+.31*limits().slew)

    def test_distance_feedback_slow(self):
        cmd=self.seq(lambda i:(48.,0.,0.))
        self.assertLess(cmd.eas,9.)
        self.assertGreaterEqual(cmd.eas,7.)

    def test_nominal_parallel_track(self):
        cmd=self.seq(lambda i:(55.,0.,0.))
        self.assertAlmostEqual(cmd.eas,9.)
        self.assertAlmostEqual(cmd.course,0.)

    def test_actual_synthetic_ring(self):
        l=limits()
        cloud=fixture(ring())
        evidence=scan.evidence(cloud,roll=0.,pitch=0.,now=100.01,max_m=l.scan_range_m,
                               half_height_m=l.half_height_m,cell_m=l.cell_m,
                               uncertainty_m=l.uncertainty_m,start_m=l.mapped_m)
        cmd=self.planner.step(pose(),evidence,camera(),100.01)
        self.assertEqual(cmd.state,'SEARCH')

    def test_avoid_then_remember(self):
        first=self.planner.step(pose(),sweep(25.),camera(),100.)
        self.assertEqual(first.state,'AVOID')
        self.assertGreater(abs(first.course),.1)
        again=self.planner.step(pose(100.1),sweep(),camera(1),100.1)
        self.assertEqual(again.state,'AVOID')

    def test_diversion_preserves_room_for_next_scan(self):
        # A shallow feasible turn grazes the inflated map cell in this
        # scene. A wider legal turn can keep one more cell in reserve.
        from shapely.geometry import LineString, Point
        cmd=self.planner.step(pose(),sweep(26.),camera(),100.)
        l=limits()
        self.assertEqual(cmd.state,'AVOID')
        def extra(course):
            route=LineString([(x,y) for x,y,_ in g._arc(0.,course,l.radius_m,l.horizon_m,l.lead)])
            return min(route.distance(Point(i*l.cell_m,j*l.cell_m))-radius-l.margin_m
                       for (i,j),radius in self.planner.contacts.items())
        self.assertTrue(0<extra(math.radians(16))<l.cell_m)
        self.assertGreaterEqual(extra(cmd.course),l.cell_m+l.uncertainty_m)

    def test_uncertain_space_and_dead_end(self):
        for ev in (replace(sweep(),ranges=(0.,)*72,known=0),sweep(1),sweep(6),
                   replace(sweep(),ranges=(0.,)*72,known=1)):
            with self.assertRaises(ValueError):
                g.Planner(area(),limits(),cfg()).step(pose(),ev,camera(),100.)
        with self.assertRaises(ValueError):
            self.planner.step(pose(north=490),sweep(),camera(),100.)

    def test_track_changes_and_loss(self):
        self.seq(lambda i:(65.,0.,0.))
        for i,typ in enumerate(['ambiguous','lost','uncertain','searching'],7):
            p=pose(100+i*.1)
            cmd=self.planner.step(p,sweep(),replace(camera(i),state=typ),p.stamp)
            self.assertEqual(cmd.state,'LOST')
            self.assertIsNone(self.planner.track.velocity)
        cmd=self.planner.step(pose(101.1),sweep(),camera(11,(70.,3.,1.)),101.1)
        self.assertEqual(cmd.state,'ACQUIRE')

    def test_wrong_label_and_minimum(self):
        for s in (replace(camera(),class_id=4),camera(0,(12.,0.,0.)),replace(camera(),capture_s=99.)):
            with self.assertRaises(ValueError):
                g.Planner(area(),limits(),cfg()).step(pose(),sweep(),s,100.)

    def test_pitch_yaw_and_units(self):
        pt=g.world_fix(pose(yaw=math.pi/2),camera(0,(10.,2.,-3.)))
        self.assertAlmostEqual(pt[0],10.)
        self.assertAlmostEqual(pt[1],-2.)
        self.assertAlmostEqual(pt[2],103.)

    def test_limits_and_envelope(self):
        for override in [dict(horizon_m=40.),dict(radius_m=2.),dict(min_eas=float('nan')),
                         dict(mapped_m=28.),dict(min_battery_pct=100),dict(response_s=.02),
                         dict(low_amsl=101.),dict(cell_m=40),dict(cruise_eas=12)]:
            with self.assertRaises(ValueError):
                replace(limits(),**override)
        for override in [dict(north_mps=25.),dict(alt=69.),dict(eas=20.),dict(roll=2.)]:
            with self.assertRaises(ValueError):
                self.planner.step(pose(**override),sweep(),camera(),100.)

    def test_hole_and_boundary_override_track(self):
        from shapely.geometry import Point
        self.planner.zone=self.planner.zone.difference(Point(0,25).buffer(2))
        cmd=self.planner.step(pose(),sweep(),camera(),100.)
        self.assertEqual(cmd.state,'AVOID')
