"""Close approaches between camera interruptions, in local simulation only."""
import math
import unittest

if __package__:
    from . import test_local_guidance as local
else:
    import test_local_guidance as local

g=local.g


class RecoveryCourse(unittest.TestCase):
    def initial(self,side=1.,line=0.,drift=0.,near=None,far=None,desired=80.):
        lim=local.limits()
        minimum=12.
        limit=lim.horizon_m+minimum+lim.margin_m
        if near is None:
            near=limit-2*lim.margin_m
        return dict(preferred=g.wrap(line-side*.25),line=line,course=g.wrap(line+side*.24),
                    yaw=g.wrap(line+side*.24-drift),previous_course=g.wrap(line+side*.27),
                    near=near,far=near+1. if far is None else far,desired=desired,
                    minimum=minimum,limits=lim)

    def test_symmetric_on_both_sides_of_north_and_south(self):
        for line in (0.,math.pi-.02,-math.pi+.05):
            for side in (-1.,1.):
                args=self.initial(side,line)
                result=g.recovery_course(**args)
                self.assertAlmostEqual(g.wrap(result-line),side*.35)

    def test_does_not_invent_a_turn_when_aircraft_and_command_disagree(self):
        args=self.initial()
        for change in (dict(previous_course=-.1),dict(course=-.1),dict(course=0.),
                       dict(course=2.),dict(desired=args['far']),dict(near=100.,far=101.)):
            self.assertEqual(g.recovery_course(**{**args,**change}),args['preferred'])

    def test_crab_and_uncertainty_limit_the_bias(self):
        args=self.initial(drift=-.13)
        self.assertAlmostEqual(g.recovery_course(**args),.22)
        args=self.initial()
        half=args['far']+.5*args['limits'].margin_m
        self.assertAlmostEqual(g.recovery_course(**dict(args,desired=half)),.05)

    def test_no_adjustment_to_an_already_wider_offset(self):
        args=self.initial(drift=-.18)
        self.assertAlmostEqual(g.recovery_course(**dict(args,preferred=.29)),.29)
