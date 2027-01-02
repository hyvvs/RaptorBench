"""Exercise the arrival-time and course preferences independently of PX4."""
import math
from dataclasses import replace
import unittest

import numpy as np

if __package__:
    from . import avoidance_motion as motion
    from .test_timed_motion60 import pose, settings, track
else:
    import avoidance_motion as motion
    from test_timed_motion60 import pose, settings, track


class Arrival(unittest.TestCase):
    def test_slowdown_reaches_floor_once(self):
        v,floor=13.,9.
        elapsed=(v-floor)/motion.LOSS_MPS2
        boundary=elapsed*(v+floor)/2
        for t in (0.,.1,1.,elapsed-.00001,elapsed,elapsed+.00001,5.):
            a=min(t,elapsed)
            distance=v*a-.5*motion.LOSS_MPS2*a*a+floor*(t-a)
            self.assertAlmostEqual(motion.latest_arrival(distance,v,floor),t)
        self.assertAlmostEqual(motion.latest_arrival(boundary+9.,v,floor),elapsed+1.)
        self.assertAlmostEqual(motion.latest_arrival(18.,floor,floor),2.)

    def test_no_credit_for_shaky_approach(self):
        poses=[pose(t=10.+j*.10,north_mps=12.,east_mps=0.) for j in range(7)]
        self.assertTrue(motion.steady_approach(poses,10.64))
        self.assertFalse(motion.steady_approach(poses,10.72))
        self.assertFalse(motion.steady_approach(poses[3:],10.64))
        self.assertFalse(motion.steady_approach(poses[:2]+poses[-2:],10.64))
        for speed in [13.,float('nan')]:
            prior=replace(poses[-2],north_mps=speed)
            self.assertFalse(motion.steady_approach(poses[:-2]+[prior,poses[-1]],10.64))

    def test_only_continue_a_single_compatible_motion(self):
        for side in (-1,1):
            mm=track(side)
            self.assertTrue(mm.continuing(0.,-side))
            self.assertFalse(mm.continuing(0.,side))
            self.assertFalse(mm.continuing(math.pi,-side))
            mm.update(100.1,[],100.15,4.2)
            self.assertFalse(mm.continuing(0.,-side))

    def test_matched_time_bounds_cover_integrated_slowdowns(self):
        # Integrate random speed histories at 10 ms without inverting
        # the braking equation. Downward changes obey the model bound.
        rng=np.random.default_rng(610)
        for _ in range(32):
            h=.01
            t=np.arange(501)*h
            start=rng.uniform(11.,16.)
            floor=rng.uniform(7.,10.)
            rates=rng.uniform(-motion.LOSS_MPS2,1.8,10)
            v=np.clip(start+np.r_[0.,np.cumsum(np.repeat(rates,50)*h)],floor,23.)
            s=np.r_[0.,np.cumsum((v[:-1]+v[1:])*.5*h)]
            for j in (0,10,20,35):
                initial=np.maximum(start-motion.SPEED_ALLOWANCE_MPS,
                                   np.where(s>=s[j],s[j]/.35,0.))
                bound=motion.latest_arrival(s,initial,floor)
                self.assertTrue(np.all(t<=bound+1e-10))

    def test_speed_model_cannot_open_intersecting_route(self):
        p=pose(north_mps=12.5,eas=13.0)
        l=settings()
        for side in (-1,1):
            sh=track(side).shadows[0]
            self.assertFalse(motion.timed_clearance(sh,p,l,0.,100.05,braking=True))
            self.assertFalse(motion.timed_clearance(replace(sh,error=20.),p,l,
                                                   -side*1.17,100.05,braking=True))
            self.assertFalse(motion.timed_clearance(replace(sh,end=100.25),p,l,
                                                   -side*1.17,100.05,braking=True))


if __name__=='__main__':
    unittest.main()
