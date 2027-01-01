"""Sensor-only checks for conservative partial-span and missed-echo handling."""
import math
import unittest

import numpy as np
from shapely.geometry import Point

if __package__:
    from . import horizon_scan as scan
    from .avoidance_motion import Echo, MotionMap
    from .test_horizon_scan import assess, fixture, ring
else:
    import horizon_scan as scan
    from avoidance_motion import Echo, MotionMap
    from test_horizon_scan import assess, fixture, ring


def rails(direction=0, step=0., height=0., depth=17.):
    # FLU, two measurements on each side of a gap centred on a native sector.
    a = math.radians(direction)
    c, s = math.cos(a), math.sin(a)
    return [(x*c-y*s, -x*s-y*c, z) for x,y,z in
            [(depth,-4.5,0.), (depth,-3.,0.), (depth+step,3.,height), (depth+step,4.5,height)]]


class Span(unittest.TestCase):
    def examine(self, points):
        return assess(fixture(points), uncertainty_m=.15)

    def test_only_clip_background_and_log(self):
        for heading in (0,5,90,175,180,270,355):
            ev = self.examine(ring()+rails(heading))
            k = heading//5
            self.assertEqual(ev.span_veto,(k,))
            self.assertGreater(ev.hits[k],30.)  # No invented wire hit.
            self.assertTrue(10. < ev.ranges[k] < 17.)
            self.assertAlmostEqual(ev.ranges[(k+36)%72],27.865)
            self.assertEqual(len(ev.echoes),4)
            self.assertEqual(len(scan.occupied(ev)),4)
            self.assertEqual(scan.log_fields(ev,30.,1.)['span_veto'], (k,))

    def test_one_side_or_two_isolated_points_are_insufficient(self):
        p = rails()
        for points in (p[:2], p[1:3], p[:3], rails(step=3.), rails(height=3.)):
            e = self.examine(ring()+points)
            self.assertFalse(e.span_veto)
            self.assertGreater(e.ranges[0],27.)

    def test_only_within_occupied_altitude_interval(self):
        # The background is intentionally tall enough to support the high band.
        far = [(40.*math.cos(a), -40.*math.sin(a),40.*s) for a in
               np.radians(np.arange(0.,360.,1.25)+.625) for s in np.arange(-.5,.51,.025)]
        e = self.examine(far+rails())
        self.assertIn(0,scan.layer(e,0.).span_veto)
        high = scan.layer(e,2.)
        self.assertNotIn(0,high.span_veto)
        self.assertGreater(high.ranges[0],22.)
        self.assertIn(0,scan.layer(e,0.,2.).span_veto)

    def test_no_new_support_or_points_from_a_gap(self):
        e = self.examine(rails())
        self.assertFalse(e.known)
        self.assertEqual(e.hits[0],None)
        self.assertFalse(e.span_veto)
        for points in (ring(), ring()+rails(), rails(), ring()+rails(step=3.)):
            ev = self.examine(points)
            self.assertEqual(ev.known,sum(r>0 for r in ev.ranges))
            self.assertEqual(len(scan.occupied(ev)),len(points) if len(points)<5 else len(points)-len(ring()))


class Intermittent(unittest.TestCase):
    def track(self,final,*,gap=.1,miss=None):
        m = MotionMap()
        fixed = Echo(12.,-10.,.12)
        for i in range(3):
            t = 10.+i*.1
            m.update(t,[fixed,Echo(8.-i,4.,.12)],t,1.)
        m.update(10.3,[fixed]+(miss or []),10.3,1.)
        t = 10.3+gap
        m.update(t,[fixed]+final,t,1.)
        return m

    def test_positive_requires_four_real_measurements_then_expires(self):
        m = self.track([Echo(4.,4.,.12)])
        self.assertTrue(m.blocks(Point(0.,4.)))
        self.assertEqual(len(m.shadows),1)
        self.assertAlmostEqual(m.shadows[0].velocity[0],-10.)
        self.assertFalse(m.blocks(Point(0.,5.)))
        # A fresh series starts at the reappearing echo. Its history never
        # contains a guessed point for the missed sweep.
        self.assertEqual(len(m._series[-1]),1)
        m.update(11.5,[],11.5,1.)
        self.assertFalse(m.shadows)

    def test_no_interpolation_ambiguity_or_conflicting_motion(self):
        for observations in ([],[Echo(4.,4.,.12),Echo(4.,4.1,.12)],[Echo(4.,6.,.12)]):
            self.assertFalse(self.track(observations).shadows)
        self.assertFalse(self.track([Echo(4.,4.,.12)],gap=.16).shadows)

    def test_three_updates_cannot_become_four(self):
        m = MotionMap()
        for i in range(4):
            t = i*.1
            m.update(t,[] if i==2 else [Echo(8.-i,4.,.12)],t,1.)
        self.assertFalse(m.shadows)

    def test_ambiguous_missed_sweep_not_treated_as_silence(self):
        m = self.track([Echo(4.,4.,.12)],miss=[Echo(5.,4.,.12),Echo(5.01,4.,.12)])
        self.assertFalse(m.shadows)
