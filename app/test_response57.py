"""Speed response memory and the upper demand bound. All measurements are invented."""
import math
import unittest
from dataclasses import replace
if __package__:
    from . import flight_dynamics as d, test_local_guidance as local
else:
    import flight_dynamics as d, test_local_guidance as local


class Response(unittest.TestCase):
    def setUp(self):
        self.air = d.AirMotion()
        self.limits = replace(local.limits(),max_eas=13.,max_ground=16.,radius_m=20.,
                              horizon_m=31.,scan_range_m=39.)

    def update(self,i,*,loss=.5,eas=9.,request=13.,identity=2,gap=15.,bank=0.,descending=False):
        p = local.pose(100.+i*.1,alt=100.-loss*i*.1,climb=-loss,roll=bank,
                       eas=eas,north_mps=eas)
        self.air.observe(p)
        key=(3,1,7)
        cmd=local.g.Command(0.,p.alt+(-.5 if descending else .5),request,'FOLLOW',55.+gap,key,'')
        fix=local.g.Fix(p.stamp,(0.,p.north+55.+gap,100.),55.+gap,.5,key,identity)
        return self.air.airspeed(p,(0.,55.+gap,0.),(0.,eas,0.),gap,.5,55.,0.,
                                 previous=cmd,fix=fix,limits=self.limits)[0]

    def test_sustained_lag_and_height_cost_limit_demand(self):
        for i in range(12):
            self.update(i)
        self.assertIsNone(self.air.lag_limit)
        for i in range(12,40):
            ask=self.update(i)
        self.assertTrue(self.air.report()['response_limited'])
        self.assertAlmostEqual(self.air.speed_trend,0.)
        self.assertGreater(self.air.height_spent,1.)
        self.assertGreater(ask,9.)
        self.assertLess(ask,13.)
        self.assertLessEqual(ask,9.+self.air.lag_limit)
        for sign in (-1,1):
            # Smallest arc across the north/south wrap. No new direction on loss.
            preferred=sign*(math.pi-.15)
            bearing=-sign*(math.pi-.10)
            out=self.air.efficient_course(preferred,bearing,12.,55.)
            self.assertLess(abs(math.remainder(out-bearing,math.tau)),.25)
            self.assertLessEqual(abs(math.remainder(out-preferred,math.tau)),.14+1e-8)
        self.air.clear_track()
        self.assertAlmostEqual(self.air.efficient_course(.2,.7,12.,55.),.2)
        self.assertIsNone(self.air.lag_limit)

    def test_no_response_memory_survives_bad_evidence(self):
        for change in (dict(bank=.6),dict(request=9.),dict(gap=.1),dict(identity=4),
                       dict(descending=True)):
            with self.subTest(change=change):
                self.setUp()
                for i in range(36):
                    self.update(i)
                self.assertGreater(self.air.response_weight,.5)
                self.update(36,**change)
                self.assertEqual(self.air.response_weight,0.)
                self.assertIsNone(self.air.lag_limit)
                self.assertEqual(self.air.response_time,0.)

    def test_loss_of_height_is_required_for_tighter_cap(self):
        for i in range(40):
            self.update(i,loss=0.)
        self.assertAlmostEqual(self.air.lag_limit,4.)
        self.assertEqual(self.air.height_spent,0.)
        self.assertGreater(self.air.response_weight,.5)

    def test_acceleration_is_not_persistent_shortfall(self):
        for i in range(25):
            self.update(i,eas=8.+i*.09)
        self.assertAlmostEqual(self.air.speed_trend,.9)
        self.assertEqual(self.air.response_weight,0.)

    def test_repeated_observation_does_not_accumulate_time(self):
        for i in range(34):
            self.update(i)
        recorded=self.air.report()
        for _ in range(10):
            self.update(33)
        self.assertEqual(recorded,self.air.report())
        self.update(45)
        self.assertEqual(self.air.response_time,0.)

    def test_either_duplicate_prevents_a_new_response_sample(self):
        for repeated in ('pose','frame'):
            self.setUp()
            for i in range(23):
                self.update(i)
            before=self.air.report()
            p=local.pose(102.2 if repeated=='pose' else 102.3,alt=98.9,climb=-.5)
            key=(3,1,7)
            fix=local.g.Fix(102.3 if repeated=='pose' else 102.2,
                            (0.,p.north+70.,100.),70.,.5,key,2)
            cmd=local.g.Command(0.,99.4,13.,'FOLLOW',70.,key,'')
            self.air.observe(p)
            self.air.airspeed(p,(0.,70.,0.),(0.,9.,0.),15.,.5,55.,0.,
                              previous=cmd,fix=fix,limits=self.limits)
            after=self.air.report()
            for field in ('response_weight','speed_response_s','height_spent_m','lag_cap_mps'):
                self.assertEqual(before[field],after[field],(repeated,field))


if __name__=='__main__':
    unittest.main()
