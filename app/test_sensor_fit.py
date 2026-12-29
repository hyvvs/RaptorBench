"""Sensor range screening on synthetic search geometry. No device or flight."""
from dataclasses import replace
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

if __package__:
    from . import sensor_fit as fit
    from . import test_diversion as fixture
    from .test_search_plan import sample
else:
    import sensor_fit as fit
    import test_diversion as fixture
    from test_search_plan import sample


class RangeChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Same inputs as the synthetic two-port demonstration.
        source = sample()
        source["geoFence"]["circles"][0]["circle"] = dict(center=[42,12],radius=240)
        source["mission"]["plannedHomePosition"] = [42,12,100]
        with TemporaryDirectory() as work:
            path = Path(work)/"sample.plan"
            path.write_text(json.dumps(source),encoding="utf-8")
            cls.generated = fixture.make(path,bearing_deg=0,launch_m=75,altitude_m=70,
                spacing_m=90,margin_m=8,radius_m=18,cruise_mps=15,budget_m=80000)
        cls.limits = fit.Envelope(18,8,20,.4,130,4)

    def test_scanner_vs_demonstration(self):
        f = fit.assess(self.generated,self.limits,45)
        self.assertEqual((f.eligible,f.total,f.trigger_floor_m,f.response_m),(0,13,138.,26.))
        self.assertAlmostEqual(f.required_m,213.26,places=1)
        self.assertEqual(f.leg_bounds_m[-3:],(math.inf,)*3)
        self.assertIn("138",f.message)
        long_range = fit.assess(self.generated,self.limits,450)
        self.assertEqual(long_range.eligible,6)
        self.assertLess(long_range.leg_bounds_m[3-2],450)
        self.assertIn("does not establish clearance",long_range.message)

    def test_range_alone_can_fail_even_past_trigger(self):
        f = fit.assess(self.generated,self.limits,180)
        self.assertEqual(f.eligible,0)
        self.assertGreater(f.required_m,f.trigger_floor_m)
        f = fit.assess(self.generated,replace(self.limits,trigger_m=36),45)
        self.assertLess(f.trigger_floor_m,45)
        self.assertEqual(f.eligible,0)

    def test_trigger_threshold_strict(self):
        limits=replace(self.limits,trigger_m=500)
        self.assertEqual(fit.assess(self.generated,limits,508).eligible,0)
        self.assertGreater(fit.assess(self.generated,limits,509).eligible,0)

    def test_common_view_for_both_exit_endpoints(self):
        self.assertAlmostEqual(fit._joint_distance(1,2,9,2,12),math.hypot(4,2))
        self.assertAlmostEqual(fit._joint_distance(1,2,9,2,3),math.hypot(6,2))
        self.assertAlmostEqual(fit._joint_distance(4,3,4,0,9),3.)
        self.assertAlmostEqual(fit._joint_distance(0,0,0,0,0),0.)

    def test_angular_interval_wrap(self):
        self.assertAlmostEqual(fit._distance_to_angles(-3.1,3.,3.2),0)
        self.assertAlmostEqual(fit._distance_to_angles(1.,-.1,.2),.8)
        self.assertAlmostEqual(fit._distance_to_angles(-2.,-.8,.2),1.2)

    def test_unreachable_and_steep_following_turns(self):
        points = ((0,-200),(0,-100),(0,100),(30,-160),(60,-160),(110,-150))
        self.assertTrue(math.isinf(fit._chord_bound(points,2,self.limits)))
        reversal = points[:3] + ((70,100),(220,100),(70,100))
        self.assertTrue(math.isinf(fit._chord_bound(reversal,2,self.limits)))
        limits = replace(self.limits,radius_m=500,trigger_m=550)
        f = fit.assess(replace(self.generated,radius_m=500),limits,600)
        self.assertTrue(math.isinf(f.required_m))
        self.assertEqual(f.eligible,0)
        self.assertIn("No eligible",f.message)

    def test_invalid_limits(self):
        for v in (0,-1,None,"50",True,math.nan,math.inf,656,10**500):
            with self.subTest(v=v), self.assertRaises(ValueError):
                fit.assess(self.generated,self.limits,v)
        for limits in (None,replace(self.limits,margin_m=11),replace(self.limits,radius_m=14)):
            with self.assertRaises(ValueError):
                fit.assess(self.generated,limits,45)

    def test_lower_bound_on_screened_diversions(self):
        # Check that actual modeled candidates are never excluded by the precheck.
        origin=fixture.ORIGIN
        inv=fixture._inverse(origin)
        area=fixture.Area((fixture.Shape(True,(origin,),450.),))
        points=tuple(inv(*p) for p in fixture.XY)
        p=SimpleNamespace(takeoff=points[0],route=SimpleNamespace(points=points[1:]),
                          area=area,altitude_m=70,radius_m=18,margin_m=8)
        screen=fit.Screen(area,[(*point,70) for point in points],self.limits)
        seen=0
        for distance in (150,180,210,220,250):
            result=fit.assess(p,self.limits,distance)
            for direction in (-6,0,6):
                a=math.radians(direction)
                for pos in (-25,0,40,60):
                    state=fixture.Motion(2,inv(0,pos),70,15*math.sin(a),15*math.cos(a),a,True)
                    decision=screen.evaluate(state,fixture.sweep((0,66),maximum=distance))
                    if decision.state=="divert":
                        seen+=1
                        self.assertLess(result.leg_bounds_m[0],distance)
        self.assertGreater(seen,0)


if __name__=="__main__":
    unittest.main()
