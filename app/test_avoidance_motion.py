"""Stationary and crossing returns, curved observations and bounded paths.

These scenes use invented geometry in metres and a synthetic Livox cloud.
"""
from dataclasses import replace
import math
import unittest

from shapely.geometry import MultiPoint, Point

if __package__:
    from . import local_guidance as g, horizon_scan
    from .avoidance_motion import Echo, MotionMap
    from .test_horizon_scan import ring, fixture
    from .test_local_guidance import limits, cfg, camera, area, pose, sweep
else:
    import local_guidance as g, horizon_scan
    from avoidance_motion import Echo, MotionMap
    from test_horizon_scan import ring, fixture
    from test_local_guidance import limits, cfg, camera, area, pose, sweep


class Forecasts(unittest.TestCase):
    def motion(self):
        track = MotionMap()
        for i in range(4):
            t = 10. + i/10
            track.update(t, [Echo(10-i, 6., .1)], t+.05, 2.)
        return track

    def test_constant_speed_tapered_error(self):
        track = self.motion()
        self.assertEqual(len(track.shadows), 1)
        shadow, = track.shadows
        self.assertAlmostEqual(shadow.velocity[0], -10.)
        self.assertAlmostEqual(shadow.velocity[1], 0.)
        # At x=0, .7 seconds later, the radius is .1 + .2*.7/.3.
        self.assertTrue(track.blocks(Point(0., 6.55)))
        self.assertFalse(track.blocks(Point(0., 6.7)))
        self.assertFalse(track.blocks(Point(12., 6.)))

    def test_signal_loss_keeps_previous_exclusion_until_expiry(self):
        track = self.motion()
        end = track.shadows[0].end
        for now in (10.4, 10.5, end):
            track.update(now, [], now, 2.)
            self.assertTrue(track.blocks(Point(0., 6.)))
        track.update(end+.01, [], end+.01, 2.)
        self.assertFalse(track.blocks(Point(0., 6.)))

    def test_ambiguity_and_inconsistent_displacement(self):
        track = self.motion()
        original = track.shadows[0]
        track.update(10.4, [Echo(6., 6., .1), Echo(6.01, 6., .1)], 10.4, 2.)
        self.assertEqual(track.shadows, (original,))
        for xx in [(5., 5.1, 5., 4.93), (6., 4., 7., 8.)]:
            track = MotionMap()
            for i, x in enumerate(xx):
                t = 10. + i/10
                track.update(t, [Echo(x, 6., .1)], t, 2.)
            self.assertFalse(track.shadows)

    def test_bad_timing_and_input(self):
        track = self.motion()
        for stamp, now, obs in [(10.29,10.4,[]),(10.4,10.9,[]),
                                (10.4,10.4,[Echo(float("nan"),1.,.1)]),
                                (10.4,10.4,[Echo(1.,1.,0.)])]:
            with self.assertRaises(ValueError):
                track.update(stamp, obs, now, 2.)


class SensorToGuidance(unittest.TestCase):
    def setUp(self):
        self.plan = g.Planner(area(), limits(), cfg())

    def cloud(self, pts, t, tags=None):
        raw = replace(fixture(pts,tags),received=t+.0495)
        l = limits()
        return horizon_scan.evidence(raw, roll=0.,pitch=0.,now=t+.05,
                                     max_m=l.scan_range_m,half_height_m=l.half_height_m,
                                     cell_m=l.cell_m,uncertainty_m=l.uncertainty_m,
                                     start_m=l.mapped_m)

    def test_unsmeared_echoes_preserve_heading_and_tagged_vetoes(self):
        result = self.cloud([(15., .1, 0.), (18., .4, 2.), (0., -10., 0.)],
                            100., [2,0,0])
        self.assertGreater(sum(x is not None for x in result.hits), 2)
        self.assertEqual(len(result.echoes), 2)
        self.assertAlmostEqual(result.echoes[0][0], 15.)
        self.assertAlmostEqual(result.echoes[0][1], -.1)
        self.assertAlmostEqual(result.echoes[1][1], 10.)
        self.assertAlmostEqual(result.midpoint, 100.)
        self.assertEqual(result.known, 0)

    def test_crossing_echo_turns_before_direct_path_blocked(self):
        background = ring()
        reports = []
        for i in range(4):
            p = pose(100.+i*.1)
            echo = (32.-p.north, -(14.-i*.4), 0.)
            scan = self.cloud(background + [echo], p.stamp)
            reports.append(self.plan.step(p,scan,camera(i),p.stamp+.05))
        self.assertEqual([cmd.state for cmd in reports], ["SEARCH"]*3+["AVOID"])
        self.assertIn("moving contact", reports[-1].detail)
        self.assertGreater(abs(reports[-1].course), .1)
        vx,vy = self.plan.motion.shadows[0].velocity
        self.assertAlmostEqual(vx, -4.)
        self.assertAlmostEqual(vy, 0.)
        # The present sector is clear. Only the motion forecast intercepts it.
        control = g.Planner(area(), limits(), cfg())
        now = control.step(p,scan,camera(i),p.stamp+.05)
        self.assertEqual(now.state, "SEARCH")
        self.assertAlmostEqual(now.course, 0.)
        self.assertTrue(self.plan.contacts)

    def test_stationary_world_return_during_rotating_sensor(self):
        background = ring()
        for i in range(6):
            p = pose(100.+i*.1,yaw=i*.075)
            e,n = 14., 32.-p.north
            c,s = math.cos(p.yaw), math.sin(p.yaw)
            echo = (n*c+e*s,n*s-e*c,0.)
            scan = self.cloud(background+[echo],p.stamp)
            self.plan.step(p,scan,camera(i),p.stamp+.05)
        self.assertFalse(self.plan.motion.shadows)

    def test_sparse_scan_and_conflicting_clock_fail_closed(self):
        with self.assertRaisesRegex(ValueError, "coverage"):
            self.plan.step(pose(),self.cloud([(20.,3.,5.)],100.),camera(),100.05)
        with self.assertRaisesRegex(ValueError, "timestamp"):
            self.plan.step(pose(100.1),replace(sweep(),midpoint=99.),camera(1),100.15)

    def test_intermediate_turn_when_full_coarse_grid_blocked(self):
        l = limits()
        mid = math.radians(4.)
        arcs = [g._arc(0.,mid,l.radius_m,l.horizon_m,t) for t in (0.,l.lead/2,l.lead)]
        hull = MultiPoint([(x,y) for arc in arcs for x,y,_ in arc]).convex_hull
        self.plan.zone = hull.buffer(l.margin_m+.06)
        cmd = self.plan.step(pose(),sweep(),camera(),100.)
        self.assertEqual(cmd.state,"AVOID")
        self.assertAlmostEqual(cmd.course,mid)
        self.plan = g.Planner(area(),l,cfg())
        self.plan.zone = hull.buffer(l.margin_m-.01)
        with self.assertRaisesRegex(ValueError,"No local path"):
            self.plan.step(pose(),sweep(),camera(),100.)


class MotionFit(unittest.TestCase):
    def test_adapt_to_curving_and_diving_bird(self):
        track = g.Track(cfg())
        for i in range(11):
            t = i*.1
            p = pose(100.+t)
            track.update(p,camera(i,(55.,2*t*t,t*t)),p.stamp)
        # Exact terminal tangent is east +4 and vertical -2 m/s.
        self.assertAlmostEqual(track.linear_velocity[0],2.)
        self.assertGreater(track.velocity[0],3.)
        self.assertLess(track.velocity[0],4.)
        self.assertLess(track.velocity[2],-1.5)
        self.assertAlmostEqual(track.velocity[1],9.)
        track.update(pose(101.1),camera(11),101.1)
        self.assertIsNone(track.linear_velocity)
        self.assertIsNone(track.velocity)

    def test_still_checks_basic_linear_separation(self):
        plan = g.Planner(area(),limits(),cfg())
        plan.track.velocity = (0.,12.,0.)
        plan.track.linear_velocity = (0.,0.,0.)
        path = [[(0.,0.,0.),(0.,29.,29.)]]
        target = g.Fix(100.,(0.,28.,105.),28.,.25,(1,1,1))
        self.assertFalse(plan._separation(pose(),target,path,100.,9.,9.,9.))
        plan.track.linear_velocity = (0.,12.,0.)
        self.assertTrue(plan._separation(pose(),target,path,100.,9.,9.,9.))


if __name__ == "__main__":
    unittest.main()
