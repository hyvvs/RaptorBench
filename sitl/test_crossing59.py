"""Small geometry, timestamp and archive tests. No PX4 process."""
import math
from pathlib import Path
import sys
import unittest
from dataclasses import replace
sys.path.insert(0,str(Path(__file__).resolve().parent))
import crossing59 as c
import turn_room59
from flight_input import Pose


class MovingScreen(unittest.TestCase):
    def setUp(self):
        self.p=Pose(10.,0.,0.,100.,0.,12.,0.,12.,0.,0.,0.)

    def test_crosses_the_unturned_course_without_adapting_to_motion(self):
        for side in (-1,1):
            f=c.placement(self.p,side,10.)
            t=10+43/12
            at=c.position(f,t)
            self.assertAlmostEqual(at[0],0.)
            self.assertAlmostEqual(at[1],43.)
            self.assertAlmostEqual(c.position(f,t+.1)[0],side*.4)

    def test_continuous_closest_point_between_samples_and_clipping(self):
        f=c.placement(self.p,1,10.)
        trajectory=[(t,0.,(t-10)*12.) for t in (9.99+.1*i for i in range(82))]
        d,t=c.clearance(f,trajectory)
        self.assertAlmostEqual(d,0.)
        self.assertAlmostEqual(t,10+43/12)
        with self.assertRaisesRegex(ValueError,'Missing crossing'):
            c.clearance(f,trajectory[:-2])
        with self.assertRaisesRegex(ValueError,'Broken truth'):
            c.clearance(f,trajectory[:15]+trajectory[19:])

    def test_midpoint_interpolates_short_way_around_pi(self):
        first=replace(self.p,yaw=math.pi-.04)
        last=replace(self.p,stamp=10.1,north=1.2,yaw=-math.pi+.04)
        mid=c.midpoint(first,last,10.05)
        self.assertAlmostEqual(abs(mid.yaw),math.pi)
        self.assertAlmostEqual(mid.north,.6)
        for t in (9.99,10.11):
            with self.assertRaisesRegex(ValueError,'bracket'):
                c.midpoint(first,last,t)

    def test_proof_distinguishes_blocked_from_inconclusive(self):
        data=dict(pose=[0,0,0,12],velocity=[3,2],bounds=[-17,18,17,52])
        result=turn_room59.prove(data,c.STANDARD())
        self.assertTrue(result['proved'])
        self.assertLessEqual(result['station_m'],c.STANDARD().horizon_m)
        self.assertFalse(turn_room59.prove(dict(data,bounds=[-3,32,3,38]),c.STANDARD())['proved'])
        for changes in (dict(velocity=[2,-2]),dict(bounds=[-17.,18.,18.,52.]),dict(pose=[0,0,0,0])):
            with self.assertRaisesRegex(ValueError,'Ambiguous'):
                turn_room59.prove(dict(data,**changes),c.STANDARD())

    def test_fixture_balance(self):
        rows=c.schedule()
        self.assertEqual(len(rows),10)
        self.assertEqual({(r['wind'],r['side']) for r in rows},
                         {(w,d) for w in c.sweep55.WINDS for d in (-1,1)})

    def test_trial_timing_distinguishes_echo_request_and_setpoint(self):
        point=dict(origin=[0.,42.],velocity=[4.,0.],t=10.)
        pose=dict(east=0.,north=.49,east_mps=0.,north_mps=10.,yaw=0.)
        env=dict(samples_fru_cm_tag=[[4200,40,-12,0]],half_height_m=4.,limit_m=45.)
        first=dict(pose=pose,environment=env,scan_mid_s=10.1,sent_s=10.16,
                   command=dict(state='AVOID',course=math.pi))
        end=dict(pose=pose,environment=env,scan_mid_s=10.6,
                 route_review=dict(turn_vetoes=dict(moving_contact=5)))
        requests=[(10.15,math.pi),(10.17,0.),(10.32,math.pi)]
        result=turn_room59.timeline([first,end],point,requests)
        self.assertEqual(result,dict(echo_s=.1,avoid_s=.16,motion_veto_s=.6))
        seen=turn_room59.timeline([first],point,[(10.18,-math.pi)])
        self.assertEqual(seen['px4_course_s'],.18)
        for sample in ([4200,40,401,0],[4200,40,1,1],[4200,300,0,0],[4600,0,0,0]):
            env['samples_fru_cm_tag']=[sample]
            self.assertNotIn('echo_s',turn_room59.timeline([first],point,[]))
