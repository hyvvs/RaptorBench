import math
from types import SimpleNamespace as NS
import unittest

if __package__:
    from . import observation_time as o, flight_dynamics as d
    from .test_local_guidance import pose, g, limits
else:
    import observation_time as o, flight_dynamics as d
    from test_local_guidance import pose, g, limits


def at(t,dist=55.,err=.5,state='FOLLOW',weak=False):
    return dict(t=t,d=dist,range_uncertainty=err,state=state,weak=weak)


class Review(unittest.TestCase):
    def test_time_not_frame_counts(self):
        rows=[at(0),at(.16),at(.26,59.9),at(.4,60),at(.45,None),at(.7),at(.81)]
        result=o.measure(rows,55.)
        self.assertEqual(result['within_s'],.51)
        self.assertEqual(result['supported_s'],.27)
        self.assertEqual(result['longest_s'],.16)
        self.assertEqual(o.measure(rows,55.,1.)['within_s'],.27)

    def test_no_bridge_over_loss_or_elapsed_gap(self):
        rows=[at(0),at(.1,weak=True),at(.2),at(.6),at(.7,state='AVOID')]
        result=o.measure(rows,55.)
        self.assertEqual(result['unknown_gap_s'],.4)
        self.assertEqual(result['visible_s'],.1)
        self.assertEqual(result['follow_s'],0.)

    def test_persistent_speed_shortfall(self):
        rows=[dict(at(i/10,65.),requested=17.,actual=14.) for i in range(24)]
        self.assertEqual(o.measure(rows,55.)['speed_shortfall_s'],2.3)
        rows[10]['weak']=True
        self.assertEqual(o.measure(rows,55.)['speed_shortfall_s'],0.)
        rows[10]['weak']=False
        self.assertEqual(o.measure(rows,55.,11.)['speed_shortfall_s'],0.)
        rows[11]['actual']=None
        self.assertEqual(o.measure(rows,55.)['speed_shortfall_s'],0.)

    def test_missing_evidence(self):
        rows=[at(0),at(.14,err=None)]
        self.assertEqual(o.measure(rows,55.)['supported_s'],0.)
        self.assertIsNone(o.measure(rows,None)['within_s'])
        self.assertEqual(o.measure([],None)['visible_s'],0.)
        for t in (0,-1.,math.nan):
            with self.assertRaises(ValueError):
                o.measure(rows,55.,t)
        with self.assertRaises(ValueError):
            o.measure(rows[::-1],55.)

    def test_offset_is_bounded_and_reset(self):
        lim=limits()
        air=d.AirMotion()
        air.trust=True
        command=NS(state='FOLLOW',track=7,eas=lim.cruise_eas)
        def feed(t,gap=20,rate=.1):
            air._feedback(pose(),gap,.7,rate,command,NS(t=t,key=7,encounter=2),lim)
        for i in range(10):
            feed(i/10)
        self.assertGreater(air.distance_bias,0)
        self.assertLessEqual(air.distance_bias,.5*lim.response_s*lim.slew)
        feed(1.,.6)
        self.assertEqual(air.distance_bias,0.)
        feed(1.1)
        feed(1.2,rate=-.4)
        self.assertEqual(air.distance_bias,0.)
        feed(1.3)
        feed(1.8)
        self.assertEqual(air.distance_bias,0.)
        feed(1.9)
        command.eas=lim.max_eas
        feed(2.)
        self.assertEqual(air.distance_bias,0.)

    def test_reserve_cannot_raise_last_request(self):
        lim=limits()
        for v in (lim.min_eas,lim.cruise_eas,lim.max_eas):
            for roll in (-.41,.4,0.):
                floor=g.manoeuvre_floor(v,pose(roll=roll),lim)
                self.assertLessEqual(floor,min(v,lim.cruise_eas))
                self.assertGreaterEqual(floor,g.reference_floor(v,lim))
