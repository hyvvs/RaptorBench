"""Crossing motion checks with a real 6.1 SIH refusal and negative controls."""
from dataclasses import replace
import math
import unittest

if __package__:
    from . import avoidance_motion as m
    from .test_timed_motion60 import g, pose, settings
else:
    import avoidance_motion as m
    from test_timed_motion60 import g, pose, settings


class Continuing(unittest.TestCase):
    def setUp(self):
        # The second left-to-right tailwind pass, 0.674 s after onset.
        self.l = settings()
        self.now = 59.36
        self.p = pose(t=59.35, east=-187.67666589004725, north=422.0815604183864,
                      east_mps=-9.79, north_mps=8.03, eas=13.028156280517578,
                      roll=.12132816761732101)
        self.samples = []
        for stamp, course, t, roll, east, north in [
                (59.05,.2958733378919972,59.03,-.048859599977731705,-9.75,8.0),
                (59.15,.29264030303065447,59.13,-.022335628047585487,-9.79,7.98),
                (59.26,.28991449357129095,59.25,.04366198554635048,-9.82,7.96)]:
            self.samples.append((stamp,g.Command(course,530.,15.6,'AVOID',62.,None,''),
                                 pose(t=t,east_mps=east,north_mps=north,roll=roll)))

    def test_tailwind_hold_rechecks_motion(self):
        remaining=m.continuing_response(self.samples,self.p,1,self.now,self.l)
        self.assertAlmostEqual(remaining,.25)
        shadow=m.Shadow(59.301,63.60292416099079,(2.7461271694734894,2.8344741595453775),
                        None,(-221.847669802,435.99665594022395),3.9215686274509958,1.)
        delta=self.samples[-1][1].course-math.atan2(self.p.east_mps,self.p.north_mps)
        held=replace(self.l,response_s=remaining)
        self.assertFalse(m.timed_clearance(shadow,self.p,self.l,delta,self.now,braking=True))
        self.assertTrue(m.timed_clearance(shadow,self.p,held,delta,self.now,braking=True))
        self.assertFalse(m.timed_clearance(shadow,self.p,held,0.,self.now,braking=True))
        self.assertFalse(m.timed_clearance(replace(shadow,error=2.),self.p,held,delta,self.now,braking=True))

    def test_no_credit_for_uncertain_or_reversing_motion(self):
        for p in (replace(self.p,roll=-.31),replace(self.p,roll=.03),
                  replace(self.p,east_mps=-10.3),replace(self.p,stamp=59.24)):
            self.assertIsNone(m.continuing_response(self.samples,p,1,self.now,self.l))
        self.assertIsNone(m.continuing_response(self.samples,self.p,-1,self.now,self.l))
        self.assertIsNone(m.continuing_response(self.samples[1:],self.p,1,self.now,self.l))
        t,c,p=self.samples[1]
        for new in [(t,replace(c,state='FOLLOW'),p),(t,replace(c,course=1.),p),
                    (t, c, replace(p,roll=.06)),(t+.13,c,p)]:
            rows=list(self.samples)
            rows[1]=new
            self.assertIsNone(m.continuing_response(rows,self.p,1,self.now,self.l))

    def test_symmetric_turn_and_unchanged_minimum_delay(self):
        cmds=[(t,replace(c,course=-c.course),replace(p,roll=-p.roll,east_mps=-p.east_mps))
              for t,c,p in self.samples]
        p=replace(self.p,roll=-self.p.roll,east_mps=-self.p.east_mps)
        self.assertAlmostEqual(m.continuing_response(cmds,p,-1,self.now,self.l),.25)
        self.assertIsNone(m.continuing_response(cmds,p,-1,self.now,replace(self.l,response_s=.25)))
