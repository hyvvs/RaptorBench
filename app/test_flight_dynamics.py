"""Small geometric and telemetry fixtures, independent of flight logs."""
from dataclasses import replace
import math
from types import SimpleNamespace as NS
import unittest

if __package__:
    from . import flight_dynamics as d, flight_health as health
    from .test_local_guidance import area, camera, cfg, g, limits, pose, sweep
else:
    import flight_dynamics as d, flight_health as health
    from test_local_guidance import area, camera, cfg, g, limits, pose, sweep


class Feedback(unittest.TestCase):
    def test_signed_range_rate_includes_vertical_motion(self):
        for climb,expected in [(5.,4.),(-5.,-4.),(0.,0.)]:
            self.assertAlmostEqual(d.range_rate(pose(),(0.,30.,40.),(0.,9.,climb)),expected)
        self.assertAlmostEqual(d.range_rate(pose(climb=1.),(0.,30.,40.),(0.,9.,5.)),3.2)
        self.assertEqual(d.range_rate(pose(),(0.,0.,0.),(1.,2.,3.)),0.)

    def test_wrap_does_not_reverse_course(self):
        turn=d.smoothed_course(math.radians(179),math.radians(-179),.1,.4)
        self.assertGreater(abs(turn),math.radians(178))

    def test_tailwind_after_turn_and_unstable_drift(self):
        air=d.AirMotion()
        for i in range(7):
            air.observe(pose(100+i*.1,yaw=-.3))
        self.assertTrue(air.trust)
        ask=lambda a,e:air.airspeed(pose(),(0,70,0),(0,9,0),15.,e,55.,a)[0]
        self.assertLess(ask(.4,.1),ask(-.4,.1))
        self.assertLess(ask(0,3.),ask(0,.1))
        self.assertAlmostEqual(ask(0.,0.),9.+.22*15)
        air.observe(pose(100.7,east_mps=-5.))
        self.assertFalse(air.trust)
        self.assertLess(ask(0.,0.),9.+.22*15)
        air.observe(pose(100.7,east_mps=5.))
        self.assertEqual(len(air.samples),8)
        air.observe(pose(105.))
        self.assertEqual(len(air.samples),1)

    def test_uncertainty_never_shrinks_during_loss(self):
        fix=g.Fix(100.,(10.,60.,100.),61.,.5,(1,1,1))
        prior=d.Lost(fix,((1,2,3),(4,6,3)))
        self.assertEqual(prior.expanded(100,limits()),.5)
        self.assertGreater(prior.expanded(101,limits()),5.5)


class Continuity(unittest.TestCase):
    def setUp(self):
        self.planner=g.Planner(area(),limits(),cfg())

    def step(self,i,xyz=None,state=None,version=1,token=1,**kw):
        p=pose(100.+.1*i,**kw)
        item=camera(i,xyz)
        item=replace(item,generation=version,encounter=token if xyz else None,
                     state=state or item.state)
        return self.planner.step(p,sweep(),item,p.stamp)

    def test_unprojectable_measurement_cannot_become_search(self):
        with self.assertRaisesRegex(ValueError,'align'):
            self.planner.step(pose(eas=8),sweep(),camera(0,(22.,0.,0.),99.83),100.)

    def test_no_acceleration_on_weak_image_or_before_confirmation(self):
        for i,typ in enumerate(('uncertain','ambiguous','lost')):
            cmd=self.step(i,state=typ,eas=8.)
            self.assertEqual(cmd.state,'LOST')
            self.assertLessEqual(cmd.eas,8.)
            self.assertIsNone(cmd.distance)
        cmd=self.step(3,(68.,0.,0.),eas=8.)
        self.assertEqual(cmd.state,'ACQUIRE')
        self.assertLessEqual(cmd.eas,8.)

    def test_one_second_does_not_clear_a_blocked_course(self):
        self.step(0,(45.,0.,0.))
        for i in range(1,11):
            command=self.step(i)
        self.assertEqual(command.state,'AVOID')
        self.assertGreater(abs(command.course),.1)
        self.assertEqual(len(self.planner.pending),1)
        with self.assertRaisesRegex(ValueError,'unresolved'):
            self.step(11,north=31.)

    def test_distant_loss_releases_only_after_gap(self):
        self.step(0,(82.,0.,0.))
        for i in range(1,10):
            self.assertEqual(self.step(i).state,'LOST')
        self.assertEqual(self.step(10).state,'SEARCH')

    def test_reacquisition_requires_fresh_motion_and_matching_encounter(self):
        for i in range(7):
            before=self.step(i,(49.,0.,0.))
        self.assertEqual(before.state,'FOLLOW')
        lost=self.step(7,state='ambiguous',version=2)
        self.assertEqual(lost.state,'LOST')
        self.assertIsNone(lost.track)
        self.assertLessEqual(lost.eas,before.eas)
        for i in range(8,12):
            self.assertEqual(self.step(i,(49.,0.,0.),version=2).state,'ACQUIRE')
        for i in range(12,18):
            cmd=self.step(i,(49.,0.,0.),version=2)
        self.assertEqual(cmd.state,'FOLLOW')
        self.assertEqual(cmd.track[0],2)
        self.assertFalse(self.planner.pending)

    def test_another_encounter_cannot_release_prior(self):
        for i in range(7):
            self.step(i,(49.,0.,0.))
        for i in range(7,18):
            self.step(i,(49.,0.,0.),token=2)
        self.assertEqual(len(self.planner.pending),1)

    def test_velocity_discontinuity_preserves_prior(self):
        for i in range(6):
            self.step(i,(60.,0.,0.))
        self.step(6,(73.,0.,0.))
        self.assertEqual(len(self.planner.pending),1)
        self.assertIsNone(self.planner.track.velocity)

    def test_unknown_state_rejected(self):
        with self.assertRaisesRegex(ValueError,'visual state'):
            self.step(0,state='invalid')


class Energy(unittest.TestCase):
    def test_history_quantisation_and_latched_return(self):
        b=health.Budget()
        for t in range(21):
            self.assertFalse(b.update(t,80-(t//20),20,35,180))
        self.assertIsNone(b.report['draw_pct_min'])
        for t in range(21,51):
            b.update(t,79.-(t-20)*.4,20,35,180)
        self.assertTrue(b.triggered)
        self.assertTrue(b.update(60,85,20,35,180))
        self.assertIsNone(b.report['time_to_reserve_s'])

    def test_reported_time_accounts_for_reserve_and_hard_threshold(self):
        b=health.Budget()
        self.assertFalse(b.update(0,80,20,35,70,0))
        self.assertTrue(b.update(1,80,20,35,70,90))
        self.assertEqual(b.report['time_to_reserve_s'],67.5)
        self.assertTrue(health.Budget().update(0,35,20,35,70,3000))

    def test_diagnostic_units_sentinels_and_expiry(self):
        seen={'BATTERY_STATUS':(99,1,NS(current_battery=1200,battery_remaining=61,temperature=32767)),
              'SYS_STATUS':(99,2,NS(voltage_battery=13000)),
              'GPS_RAW_INT':(97,3,NS(h_acc=300,satellites_visible=17)),
              'WIND_COV':(100,4,NS(wind_x=float('nan'),wind_y=2.))}
        r=health.diagnostics(NS(link=NS(seen=seen)),100.,pose(),99.94,99.93)
        self.assertEqual(r['electrical_w'],156)
        self.assertEqual(r['scan_age_ms'],60)
        self.assertEqual(r['wind_east_mps'],2)
        for k in ('gps_error_m','satellites','battery_temperature_c','wind_north_mps'):
            self.assertIsNone(r[k])
