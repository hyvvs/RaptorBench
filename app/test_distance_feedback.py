"""Distance controller regressions using synthetic measurements and a lagged aircraft."""
from collections import deque
from dataclasses import replace
import math
import statistics
import unittest

if __package__:
    from .flight_dynamics import AirMotion
    from .test_local_guidance import area, camera, cfg, g, limits, pose, sweep
else:
    from flight_dynamics import AirMotion
    from test_local_guidance import area, camera, cfg, g, limits, pose, sweep


class DistanceFeedback(unittest.TestCase):
    def test_floor_respects_response_time_cruise_cap_and_last_request(self):
        l=limits()
        self.assertAlmostEqual(g.reference_floor(9.,l),7.7)
        self.assertAlmostEqual(g.reference_floor(9.,replace(l,slew=.5)),7.4)
        self.assertEqual(g.reference_floor(7.2,l),7.2)
        self.assertAlmostEqual(g.reference_floor(9.,replace(l,cruise_eas=7.1)),7.035)
        sim=g.Limits(9.1,15.,20.,23.,1.5,65.,6.,495.,530.,573.,22.,.35,3.,4.,34.,45.,14.,3.,1.,12.,20.)
        self.assertAlmostEqual(g.reference_floor(15.,sim),10.15)

    def test_further_slowdown_requires_range_deficit_and_speed_headroom(self):
        l=limits()
        reference=g.reference_floor(9.,l)
        def relax(measured,gap,floor=reference):
            return g.closing_floor(floor,measured,gap,.5,55.,l)
        self.assertEqual(relax(7.7,-9.),reference)
        self.assertEqual(relax(9.,-.5),reference)
        self.assertEqual(relax(9.,9.),reference)
        self.assertAlmostEqual(relax(9.,-10.),7.+.75*(reference-7.))
        value=reference
        for measured in [9.,7.1,8.5,7.05]*20:
            next_value=relax(measured,-10.,value)
            self.assertLessEqual(next_value,value)
            self.assertGreaterEqual(next_value,7.+.75*(reference-7.))
            value=next_value
        self.assertEqual(relax(9.,-12.,7.2),7.2)

    def test_pitot_dips_during_interruption_do_not_lower_speed_floor(self):
        l=limits()
        planner=g.Planner(area(),l,cfg())
        first=pose(eas=8.)
        prev=planner.step(first,sweep(),camera(0,(55.,0.,0.)),first.stamp)
        for i,v in enumerate((7.3,7.2,7.1,7.6,7.2,8.5),1):
            p=pose(t=100.+.1*i,eas=v)
            sample=replace(camera(i),state='ambiguous')
            cmd=planner.step(p,sweep(),sample,p.stamp)
            self.assertLessEqual(cmd.eas,prev.eas)
            self.assertLessEqual(prev.eas-cmd.eas,.1*l.slew+1.e-8)
            self.assertGreaterEqual(cmd.eas,7.7-1.e-8)
            if v<7.7:
                self.assertTrue(planner.feedback['slowdown_limited'])
            self.assertIsNone(planner.feedback['range_rate_mps'])
            prev=cmd
        self.assertAlmostEqual(prev.eas,7.7)
        with self.assertRaisesRegex(ValueError,'outside the tested flight envelope'):
            planner.step(pose(t=100.7,eas=6.99),sweep(),camera(7),100.7)

    def test_bird_height_is_filtered_before_climb_rate_limit(self):
        planner=g.Planner(area(),limits(),cfg())
        for i in range(7):
            p=pose(t=100.+.1*i)
            cmd=planner.step(p,sweep(),camera(i,(55.,0.,-1.)),p.stamp)
            if cmd.state=='FOLLOW':
                self.assertAlmostEqual(cmd.altitude,100.-math.expm1(-.1/1.2))
                break
        else:
            self.fail('No independent motion fit')

    def test_slowdown_reserve_cannot_request_acceleration(self):
        l=limits()
        self.assertAlmostEqual(g.limit_slowdown(7.,9.,9.,l,4),8.)
        self.assertAlmostEqual(g.limit_slowdown(7.,7.4,8.,l,4),7.4)
        self.assertAlmostEqual(g.limit_slowdown(7.,9.,7.2,l,4),7.2)
        self.assertEqual(g.limit_slowdown(9.,8.,8.,l,4),9.)
        self.assertAlmostEqual(g.limit_slowdown(7.,9.,9.,replace(l,slew=.5),4),7.8)
        sim=g.Limits(9.1,15.,20.,23.,1.5,65.,6.,495.,530.,573.,22.,.35,3.,4.,34.,45.,14.,3.,1.,12.,20.)
        self.assertAlmostEqual(g.limit_slowdown(9.1,12.,13.,sim,4),11.2)
        self.assertAlmostEqual(g.limit_slowdown(9.1,12.,13.,sim,2),10.15)
        self.assertEqual(g.Planner.slowdown_intervals,0)

    def drive(self,offset,baseline):
        """40 s parallel flight. 400 ms transport delay and 1 s speed time constant."""
        l=limits()
        plan=g.Planner(area(),l,cfg())
        if baseline:
            # Compare the same planner, guards, measurements and aircraft to
            # the previous proportional and range-rate law.
            plan.air._feedback=lambda p,gap,error,rate,*args:.22*gap+.65*rate
        eas=9.
        north=0.
        target=58.
        queue=deque([eas]*4)
        errors=[]
        for i in range(400):
            p=pose(t=100+i*.1,north=north,eas=eas,north_mps=eas)
            sample=camera(i,(target-north,0.,0.))
            cmd=plan.step(p,sweep(),sample,p.stamp)
            if i>=6:
                self.assertEqual(cmd.state,'FOLLOW')
            self.assertLessEqual(abs(cmd.eas-queue[-1]),.1*l.slew+1.e-8)
            self.assertTrue(l.min_eas<=cmd.eas<=l.max_eas)
            self.assertGreater(target-north-.5,cfg().minimum)
            errors.append(abs(target-north-cfg().desired))
            queue.append(cmd.eas)
            eas+=(queue.popleft()+offset-eas)*(1.-math.exp(-.1))
            north+=eas*.1
            target+=.9
        return statistics.mean(errors),statistics.mean(errors[-100:])

    def test_lag_and_speed_bias(self):
        for offset in (-.3,.3):
            with self.subTest(offset=offset):
                old,last_old=self.drive(offset,True)
                new,last_new=self.drive(offset,False)
                self.assertLess(new,.8*old)
                self.assertLess(last_new,.8*last_old)

    def test_bias_requires_uninterrupted_observations(self):
        track=(1,3,'kite')
        previous=g.Command(0.,100.,9.5,'FOLLOW',58.,track,'')
        for case in ('encounter','track','state','missing','saturated','stale',
                     'deadband','closing','unsteady'):
            with self.subTest(case=case):
                air=AirMotion()
                for i in range(30):
                    p=pose(t=100.+.1*i)
                    air.observe(p)
                    fix=g.Fix(p.stamp,(0.,p.north+58.,100.),58.,.5,track,1)
                    air.airspeed(p,(0.,58.,0.),(0.,9.,0.),3.,.5,55.,0.,
                                 previous=previous,fix=fix,limits=limits())
                self.assertGreater(air.speed_bias,.1)
                self.assertLess(air.speed_bias,.55*.5)
                cmd=previous
                p=pose(t=103.)
                fix=replace(fix,t=p.stamp)
                gap=3.
                speed=9.
                if case=='encounter':
                    fix=replace(fix,encounter=2)
                elif case=='track':
                    fix=replace(fix,key=(2,3,'kite'))
                elif case=='state':
                    cmd=replace(cmd,state='AVOID')
                elif case=='missing':
                    cmd=None
                elif case=='saturated':
                    cmd=replace(cmd,eas=limits().max_eas)
                elif case=='stale':
                    fix=replace(fix,t=104.)
                    p=pose(t=104.)
                elif case=='deadband':
                    gap=0.
                elif case=='closing':
                    speed=8.
                elif case=='unsteady':
                    p=replace(p,roll=.55)
                air.observe(p)
                ask,_=air.airspeed(p,(0.,58.,0.),(0.,speed,0.),gap,.5,55.,0.,
                                   previous=cmd,fix=fix,limits=limits())
                self.assertEqual(air.report()['speed_bias_mps'],0.)
                if case=='deadband':
                    self.assertEqual(ask,p.eas)
