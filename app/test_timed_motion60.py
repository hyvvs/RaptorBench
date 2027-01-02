"""Independent fitted-motion, time-of-arrival and route checks without a vehicle."""
from dataclasses import replace
import math
import unittest

import numpy as np
from shapely.geometry import MultiPoint

if __package__:
    from . import avoidance_motion as motion
    from .test_local_guidance import pose, g, area, cfg, camera, sweep
else:
    import avoidance_motion as motion
    from test_local_guidance import pose, g, area, cfg, camera, sweep


def settings():
    return g.Limits(9.1,15.,20.,23.,1.5,65.,6.,69,100,150,22.,.35,3.,4.,34.,45.,14.,3.,1.,12.,20.)


def track(side=1,across=13.,forward=35.,count=7):
    m=motion.MotionMap()
    for i in range(count):
        t=100.+.1*(i+1-count)
        m.update(t,[motion.Echo(side*(across+4*(100.-t)),forward,1.)],t+.05,4.2)
    return m


class Timed(unittest.TestCase):
    def setUp(self):
        self.p=pose(north_mps=12.5,eas=12.5)
        self.l=settings()

    def test_preference_before_displacement_and_symmetric_direction(self):
        for side in (-1,1):
            m=track(side,count=2)
            self.assertFalse(m.shadows)
            m.anticipate(self.p,self.l,100.05)
            self.assertEqual(m.alert,-side)
            m.update(100.1,[],100.15,4.2)
            self.assertIsNone(m.alert)
        for kwargs in (dict(count=1),dict(count=2,across=7.),dict(count=2,forward=20.)):
            m=track(**kwargs)
            m.anticipate(self.p,self.l,100.05)
            self.assertIsNone(m.alert)

    def test_stationary_and_receding_echoes_do_not_bias(self):
        for displacement in (0.,.6):
            m=motion.MotionMap()
            for i in range(3):
                t=99.8+.1*i
                m.update(t,[motion.Echo(13.+i*displacement,35.,1.)],t+.05,4.2)
            m.anticipate(self.p,self.l,100.05)
            self.assertIsNone(m.alert)

    def test_refine_time_overlap_but_never_drop_lost_or_ambiguous_forecast(self):
        for side in (-1,1):
            m=track(side)
            delta=-1.15*side
            arc=MultiPoint([(x,y) for lag in (0.,4.,self.l.lead)
                            for x,y,_ in g._arc(0.,delta,22.,34.,lag)]).convex_hull.buffer(3.02)
            self.assertTrue(m.blocks(arc))
            self.assertFalse(m.conflict(arc,self.p,self.l,delta,100.05))
            self.assertTrue(m.conflict(arc,self.p,self.l,delta,100.3))
            self.assertTrue(m.conflict(arc,self.p,self.l,0.,100.05))
            m.update(100.1,[],100.15,4.2)
            self.assertTrue(m.conflict(arc,self.p,self.l,delta,100.15))

    def test_opposing_paths_without_time_clearance_still_fail(self):
        sh=track().shadows[0]
        for data,angle in [(sh,0.),(replace(sh,error=20.),-1.15),(replace(sh,end=100.25),-1.15),
                           (sh,math.pi/2),(replace(sh,origin=(0.,0.)),-1.15)]:
            self.assertFalse(motion.timed_clearance(data,self.p,self.l,angle,100.05))

    def test_compare_to_independent_kinematic_integration(self):
        # Integrate at random constant speeds and intermediate delays,
        # without calling the planner's path discretization or box helpers.
        rng=np.random.default_rng(606)
        n=0
        for _ in range(48):
            turn=rng.uniform(-1.17,1.17)
            sh=track(rng.choice([-1,1]),rng.uniform(7.,20.),rng.uniform(25.,42.)).shadows[0]
            if not motion.timed_clearance(sh,self.p,self.l,turn,100.05):
                continue
            n+=1
            v=rng.uniform(9.1,23.,(28,1))
            delay=rng.uniform(0.,.35,(28,1))
            step=34./1500
            s=np.arange(1500)*step+step/2
            course=np.sign(turn)*np.clip((s-v*delay)/22.,0.,abs(turn))
            x=np.cumsum(step*np.sin(course),axis=1)
            y=np.cumsum(step*np.cos(course),axis=1)
            t=.05+(s+step/2)/v
            distance=np.hypot(x-sh.origin[0]-sh.velocity[0]*t,y-sh.origin[1]-sh.velocity[1]*t)
            self.assertGreater(float((distance-sh.error-sh.growth*t).min()),self.l.margin_m)
        self.assertGreater(n,4)

    def test_intercept_returns_to_own_line_with_no_tracking_authority(self):
        a=g.Planner(area(),self.l,cfg())
        a._crossing=g._Crossing(98.,102.,1.,0.,-10.,0.,True)
        cmd=a.step(self.p,replace(sweep(),ranges=(44.,)*72),replace(camera(),state='lost'),100.)
        self.assertTrue(a.feedback['crossing_intercept'])
        self.assertLess(cmd.course,0.)
        self.assertIsNone(cmd.track)
        self.assertEqual(cmd.state,'LOST')
        a=g.Planner(area(),self.l,cfg())
        a._crossing=g._Crossing(95.,99.,1.,0.,-10.,0.,True)
        cmd=a.step(self.p,replace(sweep(),ranges=(44.,)*72),replace(camera(),state='lost'),100.)
        self.assertFalse(a.feedback['crossing_intercept'])
        self.assertFalse(a._crossing)


if __name__=='__main__':
    unittest.main()
