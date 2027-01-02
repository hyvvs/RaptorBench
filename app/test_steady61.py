"""Banked approaches to a persistent point, in both directions."""
from collections import deque
from dataclasses import replace
import math
import unittest
from unittest.mock import patch

if __package__:
    from .steady61 import bank_compensation, counter_roll
    from . import test_vertical_guidance as fixture
else:
    from steady61 import bank_compensation, counter_roll
    import test_vertical_guidance as fixture

camera, g, pose = fixture.camera, fixture.g, fixture.pose


class BankedApproach(unittest.TestCase):
    def setUp(self):
        self.fixture = fixture.Vertical()
        self.fixture.setUp()
        self.l = self.fixture.l

    def trial(self, side=1, course=0., drift=1.2, bank=.25):
        s,c = math.sin(course), math.cos(course)
        poses = deque(pose(t=100.+dt, east=12.*dt*s+drift*dt*c*side,
                           north=12.*dt*c-drift*dt*s*side, eas=12.,
                           east_mps=12.*s, north_mps=12.*c, roll=side*(bank-dt))
                      for dt in (0.,.1,.2,.3,.4))
        post = g.Echo(39.*s+6.*c*side,39.*c-6.*s*side,1.)
        history = [(p.stamp-.05,post) for p in poses]
        return [history],poses

    def test_symmetric_drift_while_rolling_out(self):
        for side in (-1,1):
            for course in (0.,math.pi-.04,-math.pi+.04):
                series,poses = self.trial(side,course)
                base = g.steady_diversion(series,poses[-1],course,self.l)
                self.assertLess(base*side,0.)
                self.assertLess(poses[-1].roll*side,0.)
                result = bank_compensation(base,series,poses,course,self.l)
                self.assertAlmostEqual(result,base-side*.18)

    def test_no_addition_without_both_bank_and_lateral_motion(self):
        for kw in (dict(bank=0.),dict(bank=-.2),dict(drift=.2),dict(drift=-1.)):
            series,poses = self.trial(**kw)
            self.assertEqual(bank_compensation(-.2,series,poses,0.,self.l),-.2)

    def test_exclude_movement_or_incomplete_histories(self):
        (history,),poses = self.trial()
        t,last = history[-1]
        shifted = history[:-1]+[(t,replace(last,east=last.east+1.01))]
        dropped = [(history[0][0]-.2,last)]+history[1:]
        for series in ([],[history,history],[history[:-2]],[shifted],[dropped]):
            self.assertEqual(bank_compensation(-.2,series,poses,0.,self.l),-.2)
        for invalid in ([],list(poses)[3:],list(poses)[:-1],
                        [poses[0],replace(poses[-1],stamp=101.)]):
            self.assertEqual(bank_compensation(-.2,[history],invalid,0.,self.l),-.2)
        self.assertEqual(bank_compensation(-.2,[history],poses,math.pi,self.l),-.2)
        self.assertEqual(bank_compensation(0.,[history],poses,0.,self.l),0.)

    def test_initial_roll_preference_with_single_near_hit(self):
        for side in (-1,1):
            for course in (0.,math.pi-.04,-math.pi+.04):
                (history,),poses=self.trial(side,course,bank=.4)
                for n in (1,2,3):
                    now=replace(poses[n-1],roll=.4*side)
                    result=counter_roll([history[:n]],now,course,self.l)
                    self.assertLess(result*side,-.3)
                    self.assertLessEqual(abs(result),.42)
                self.assertEqual(counter_roll([history[:4]],replace(poses[3],roll=.4*side),
                                              course,self.l),0.)

    def test_decline_initial_preference_with_far_or_ambiguous_side(self):
        (history,),poses=self.trial(bank=.4)
        p=poses[0]
        t,hit=history[0]
        for series in ([],[[]],[history[:1],history[:1]], [[(t-.4,hit)]],
                       [[(t,g.Echo(11.,39.,1.))]], [[(t,g.Echo(6.,-15.,1.))]],
                       [[(t,g.Echo(.5,39.,1.))]], [[(t,g.Echo(-6.,39.,1.))]]):
            self.assertEqual(counter_roll(series,p,0.,self.l),0.)
        for roll in (-.40,0.,.20):
            self.assertEqual(counter_roll([history[:1]],replace(p,roll=roll),0.,self.l),0.)
        # A shallow angle and short remaining distance leave enough room.
        self.assertEqual(counter_roll([[(t,g.Echo(7.,23.,1.))]],replace(p,roll=.27),0.,self.l),0.)

    def step(self,i,side,bank=.20):
        # A roll reversal has started while the measured positions still
        # drift toward the post, despite the northbound velocity estimate.
        dt=max(0.,.1*(i-5))
        point=(39.-1.2*(i-5)+.6,-(6.-dt)*side,0.)
        scan=self.fixture.evidence(*([point] if i>=5 else []),i=i)
        p=pose(t=100.+.1*i,north=1.2*i,east=dt*side,eas=12.,north_mps=12.,
               roll=side*(bank-.38*dt))
        return self.fixture.planner.step(p,scan,camera(i,(55.,8.*side,0.)),p.stamp)

    def test_preference_only_changes_an_admissible_turn_after_confirmation(self):
        for side in (-1,1):
            self.setUp()
            with patch.object(g,'bank_compensation',side_effect=lambda steady,*args:steady):
                base=[self.step(i,side) for i in range(9)]
            self.setUp()
            changed=[self.step(i,side) for i in range(9)]
            self.assertEqual(changed[:-1],base[:-1])
            self.assertEqual(changed[-1].state,'AVOID')
            self.assertLess(changed[-1].course*side,base[-1].course*side)
            self.assertLessEqual(changed[-1].eas,changed[-2].eas)
            planner=self.fixture.planner
            with patch.object(planner.motion,'conflict',return_value=True):
                with self.assertRaises(g.NoLocalRoute):
                    self.step(9,side)
            self.assertIs(planner.last,changed[-1])

    def test_strong_bank_ranks_earlier_on_both_sides(self):
        for side in (-1,1):
            self.setUp()
            with patch.object(g,'counter_roll',return_value=0.):
                base=[self.step(i,side,bank=.39) for i in range(6)]
            self.setUp()
            changed=[self.step(i,side,bank=.39) for i in range(6)]
            self.assertEqual(changed[:-1],base[:-1])
            self.assertEqual(changed[-1].state,'AVOID')
            self.assertLess(changed[-1].course*side,base[-1].course*side)
            self.assertLessEqual(changed[-1].eas,changed[-2].eas)


if __name__=='__main__':
    unittest.main()
