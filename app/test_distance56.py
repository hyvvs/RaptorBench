"""Distance-limit tests with synthetic observations, no PX4 or device."""
from dataclasses import replace
import math
from statistics import mean
import unittest

if __package__:
    from .flight_dynamics import AirMotion
    from .test_local_guidance import area, camera, cfg, g, limits, pose, sweep
    from .test_guidance_flight import DT, advance, observe
else:
    from flight_dynamics import AirMotion
    from test_local_guidance import area, camera, cfg, g, limits, pose, sweep
    from test_guidance_flight import DT, advance, observe


class DistanceLimits(unittest.TestCase):
    def setUp(self):
        self.air=AirMotion()
        self.limits=replace(limits(),low_amsl=96.5,max_eas=13.,max_ground=16.,radius_m=20.,
                            horizon_m=31.,scan_range_m=39.)
        self.track=(1,1,1)

    def update(self, i, *, descent=0., demand=12., bird=9., gap=12., uncertainty=.5,
               state='FOLLOW', encounter=1, climb_request=.2):
        p=pose(t=100.+.1*i,alt=100.-descent*i*.1,climb=-descent)
        fix=g.Fix(p.stamp,(0.,p.north+55.+gap,p.alt),55.+gap,uncertainty,self.track,encounter)
        previous=g.Command(0.,p.alt+climb_request,demand,state,fix.distance,self.track,'')
        self.air.observe(p)
        ask,_=self.air.airspeed(p,(0.,fix.distance,0.),(0.,bird,0.),gap,uncertainty,55.,0.,
                                previous=previous,fix=fix,limits=self.limits)
        return ask

    def test_shortfall_and_uncommanded_descent_required(self):
        for descent,demand,climb_request in [(.2,12.,-.5),(.2,10.,.2),(0.,12.,.2)]:
            self.air.clear_track()
            for i in range(35):
                self.update(i,descent=descent,demand=demand,climb_request=climb_request)
                self.assertFalse(self.air.height_guard)

    def test_loss_of_height_bounds_demand_and_resets_correction(self):
        for i in range(16):
            self.update(i,descent=.25)
        self.assertFalse(self.air.height_guard)
        for i in range(16,25):
            guarded=self.update(i,descent=.25)
        self.assertTrue(self.air.height_guard)
        self.assertEqual(self.air.speed_bias,0.)
        self.assertEqual(self.air.distance_bias,0.)
        self.assertLessEqual(guarded,pose().eas+2.)
        # A small dip through the activation threshold should not chatter.
        self.update(25,descent=.25,demand=10.4)
        self.assertTrue(self.air.height_guard)
        self.update(26,descent=.25,demand=9.7)
        self.assertFalse(self.air.height_guard)

    def test_reset_on_identity_or_avoidance(self):
        for changes in (dict(state='AVOID'),dict(encounter=2),dict(gap=.2)):
            air=self.air=AirMotion()
            for i in range(30):
                self.update(i,descent=.25)
            self.assertTrue(air.height_guard)
            self.update(30,descent=.25,**changes)
            self.assertFalse(air.height_guard)

    def test_preview_uses_closure_and_slew(self):
        def approach(demand,bird=7.8):
            self.air=AirMotion()
            for i in range(24):
                target=self.update(i,demand=demand,bird=bird,gap=6.)
            return target,self.air.range_preview
        hold,brief=approach(9.)
        unwind,longer=approach(12.)
        self.assertGreater(brief,0.)
        self.assertGreater(longer,brief)
        self.assertLess(unwind,hold)
        self.assertLessEqual(longer,6.)
        self.assertEqual(approach(12.,9.2)[1],0.)
        self.assertEqual(approach(12.,9.)[1],0.)
        self.update(25,gap=.3,bird=8.)
        self.assertEqual(self.air.range_preview,0.)

    def trajectory(self,turn,enable):
        """Parallel travel with a synthetic floor above the commanded speed.

        The motion model cannot slow below 8.5 m/s, while the reference
        travels at 8 m/s. Only the course preference changes between runs.
        """
        l=limits()
        plan=g.Planner(area(),l,cfg())
        if not enable:
            plan.air.pace=lambda preferred,*unused:preferred
        p=pose(eas=8.5,north_mps=8.5)
        bird=(0.,55.)
        errors=[]
        adjustments=[]
        for i in range(300):
            cmd=plan.step(p,sweep(),observe(p,bird,i),p.stamp)
            self.assertIn(cmd.state,('ACQUIRE','FOLLOW'))
            self.assertGreater(cmd.distance,cfg().minimum)
            errors.append(abs(cmd.distance-cfg().desired))
            angle=math.atan2(bird[0]-p.east,bird[1]-p.north)
            self.assertLessEqual(abs(g.wrap(cmd.course-angle)),.35+1e-10)
            adjustments.append(plan.feedback['pace_adjustment_rad'])
            # Saturate the simulated actuator, without changing planner limits.
            p=advance(p,replace(cmd,eas=max(8.5,cmd.eas)),l)
            theta=turn*(i+.5)*DT
            bird=(bird[0]+8.*DT*math.sin(theta),bird[1]+8.*DT*math.cos(theta))
        previous=cmd.eas
        loss=plan.step(p,sweep(),replace(camera(i+1,t=p.stamp),state='ambiguous'),p.stamp)
        self.assertNotEqual(loss.state,'FOLLOW')
        self.assertLessEqual(loss.eas,previous)
        self.assertEqual(plan.feedback['pace_adjustment_rad'],0.)
        self.assertEqual(plan.feedback['range_preview_m'],0.)
        self.assertFalse(plan.feedback['height_guard'])
        return mean(errors),max(errors),adjustments

    def test_pacing_on_both_turn_directions(self):
        for turn in (.035,-.035):
            with self.subTest(turn=turn):
                typical,worst,_=self.trajectory(turn,False)
                adaptive,closest,adjustments=self.trajectory(turn,True)
                self.assertLess(adaptive,typical)
                self.assertLess(closest,worst)
                self.assertLess(turn*sum(adjustments),0.)

    def test_no_invented_turn_on_straight_track(self):
        _,_,adjustments=self.trajectory(0.,True)
        self.assertTrue(all(v==0. for v in adjustments))

    def test_pacing_expires_when_turn_stops_or_reverses(self):
        for later_sign in (-1,0):
            with self.subTest(later_sign=later_sign):
                air=AirMotion()
                air.trust=True
                air._settled=1.
                previous=g.Command(0.,100.,7.6,'FOLLOW',45.,self.track,'')
                adjustments=[]
                for i in range(120):
                    t=i*.1
                    heading=.2*(min(t,3.)+later_sign*max(0.,t-3.))
                    velocity=8.*math.sin(heading),8.*math.cos(heading),0.
                    fix=g.Fix(t,(0.,45.,100.),45.,.5,self.track,1)
                    def command():
                        return air.pace(0.,0.,0.,pose(),velocity,previous,
                                        fix,-10.,55.,limits(),7.6)
                    value=command()
                    self.assertEqual(value,command())
                    self.assertLessEqual(abs(value),.35)
                    adjustments.append(value)
                self.assertAlmostEqual(adjustments[29],-.35)
                for value in adjustments[70:]:
                    self.assertAlmostEqual(value,.35 if later_sign else 0.)

    def test_commanded_descent_cannot_prime_or_hold_height_guard(self):
        for i in range(30):
            self.update(i,descent=.25,climb_request=-.5)
            self.assertFalse(self.air.height_guard)
        for i in range(30,48):
            self.update(i,descent=.25,climb_request=.1)
            self.assertFalse(self.air.height_guard)
        for i in range(48,55):
            self.update(i,descent=.25,climb_request=.1)
        self.assertTrue(self.air.height_guard)
        for i in range(55,75):
            self.update(i,descent=.25,climb_request=-.5)
            self.assertFalse(self.air.height_guard)

    def test_sag_reserve_accounts_for_altitude_and_speed_unwind(self):
        def shortfall(low,slew):
            self.limits=replace(self.limits,low_amsl=low,slew=slew)
            self.air=AirMotion()
            for i in range(25):
                ask=self.update(i,descent=.25,gap=15.)
            return self.air.height_weight, min(ask,self.limits.max_eas)
        high,normal=shortfall(70.,1.5)
        self.assertEqual(high,0.)
        # At sample 24 the lower boundary plus half-band is 94.8 m,
        # leaving 4.6 m. The projected sag is larger with slower slew.
        quick,fast_ask=shortfall(93.8,2.)
        slower,limited_ask=shortfall(93.8,.5)
        self.assertEqual(quick,0.)
        self.assertTrue(0.<slower<1.)
        self.assertLess(limited_ask,fast_ask)
        full,guarded=shortfall(96.5,1.5)
        self.assertEqual(full,1.)
        self.assertLess(guarded,normal)
