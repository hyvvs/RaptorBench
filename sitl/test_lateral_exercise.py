"""The first post must actually trigger a diversion in the recorded approach."""
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import lateral_exercise as test


class LateralExercise(unittest.TestCase):
    def setUp(self):
        self.pose=dict(east=0.,north=0.,east_mps=0.,north_mps=12.,yaw=0.)
        self.point,self.record=test.place(SimpleNamespace(**self.pose),5.,15.)
        self.rows=[]
        self.setpoints=[]
        self.truth=[]
        for i in range(-10,65):
            t=15.+i/10.
            north=i*1.2
            echo=[round((test.FORWARD_M-north+.049*12)*100),round(test.RIGHT_M*100),0,0]
            row=dict(sent_s=t,nearest_m=math.hypot(*echo[:2])/100-1.,
                     pose=dict(self.pose,north=north),
                     command=dict(course=0.,state='FOLLOW'),
                     feedback=dict(candidates_checked=1,vertical_action=None),
                     environment=dict(samples_fru_cm_tag=[echo]))
            if i==4:
                row['command'].update(course=-.15,state='AVOID')
                row['feedback']['candidates_checked']=5
                self.request=row
            self.rows.append(row)
            self.setpoints.append((t+.03,row['command']['course']))
            self.truth.append((t,-max(0.,min(i/10.,3.)),north))

    def check(self):
        return test._check(self.record,self.rows,self.setpoints,self.truth,10.)

    def test_ground_track_placement_ignores_yaw(self):
        p=SimpleNamespace(east=2.,north=4.,east_mps=11.,north_mps=0.,yaw=-.3)
        xy,record=test.place(p,5.,15.)
        self.assertAlmostEqual(xy[0],2.+test.FORWARD_M)
        self.assertAlmostEqual(xy[1],4.-test.RIGHT_M)
        self.assertEqual(list(xy),[record['east_m'],record['north_m']])
        json.dumps(record,allow_nan=False)
        p.east_mps=0.
        with self.assertRaisesRegex(ValueError,'track'):
            test.place(p,5.,15.)

    def test_flight_and_interpolated_clearance(self):
        result=self.check()
        self.assertEqual(result['requests_before_pass'],1)
        self.assertEqual(result['matched_course_requests'],1)
        self.assertAlmostEqual(result['horizontal_at_pass_m'],test.RIGHT_M+3.)
        self.assertEqual(result['minimum_horizontal_m'],result['horizontal_at_pass_m'])
        self.assertGreater(result['peak_course_change_deg'],8)
        self.assertAlmostEqual(result['left_at_pass_m'],3.)
        self.assertAlmostEqual(result['left_after_request_m'],2.57)
        json.dumps(result,allow_nan=False)

    def test_right_turn_cannot_certify_diversion_from_a_post_on_the_right(self):
        self.request['command']['course']=.15
        self.setpoints[14]=(self.setpoints[14][0],.15)
        with self.assertRaisesRegex(ValueError,'course change'):
            self.check()

    def test_course_request_without_flown_response_fails(self):
        original=self.truth
        for path in (lambda t:0.,lambda t:-max(0.,t-18.4),lambda t:-min(.4,max(0.,t-15.))):
            # Straight flight, movement after the pass, or a displacement
            # completed before PX4 publishes the request all clear the post.
            self.truth=[(t,path(t),y) for t,x,y in original]
            with self.assertRaisesRegex(ValueError,'flown leftward'):
                self.check()

    def test_wrapped_course_with_southbound_ground_track(self):
        for r in self.rows:
            r['pose'].update(yaw=math.pi,north=-r['pose']['north'],north_mps=-12.)
            r['command']['course']+=math.pi
        self.setpoints=[(t,c-math.pi) for t,c in self.setpoints]
        self.truth=[(t,-x,-y) for t,x,y in self.truth]
        p=SimpleNamespace(**dict(self.pose,north_mps=-12.))
        self.point,self.record=test.place(p,5.,15.)
        self.assertAlmostEqual(self.check()['left_at_pass_m'],3.)

    def test_report_independently_reads_controller_and_truth(self):
        topics={
            'fixed_wing_lateral_setpoint':dict(
                timestamp=[round(t*1e6) for t,_ in self.setpoints],
                course=[v for _,v in self.setpoints]),
            'vehicle_global_position_groundtruth':dict(
                timestamp=[round(t*1e6) for t,x,y in self.truth],
                lat=[47.397742+y/111180. for t,x,y in self.truth],
                lon=[8.545594+x/75490. for t,x,y in self.truth])}
        log=SimpleNamespace(get_dataset=lambda name:SimpleNamespace(data=topics[name]))
        with TemporaryDirectory() as root:
            trial=Path(root)
            (trial/'target.json').write_text(json.dumps(dict(activated_s=10.)))
            (trial/'lateral.json').write_text(json.dumps(self.record))
            (trial/'sortie.jsonl').write_text('\n'.join(
                json.dumps(dict(r,bridge='ACTIVE')) for r in self.rows))
            self.assertEqual(test.report(trial,log)['matched_course_requests'],1)
            topics['fixed_wing_lateral_setpoint']['course'][14]=0.
            with self.assertRaisesRegex(ValueError,'course change'):
                test.report(trial,log)

    def test_no_credit_for_late_or_vertical_avoidance(self):
        self.request['feedback']['vertical_action']='CLIMB'
        with self.assertRaisesRegex(ValueError,'diversion'):
            self.check()
        self.request['command']['state']='FOLLOW'
        self.rows[-4]['command'].update(course=-.2,state='AVOID')
        self.rows[-4]['feedback']['candidates_checked']=4
        with self.assertRaisesRegex(ValueError,'diversion'):
            self.check()

    def test_requires_matching_post_on_avoidance_sweep(self):
        self.request['environment']['samples_fru_cm_tag'][0][1]+=800
        with self.assertRaisesRegex(ValueError,'diversion'):
            self.check()

    def test_no_credit_for_unchanged_or_unpublished_request(self):
        self.setpoints=[(t,0.) for t,_ in self.setpoints]
        with self.assertRaisesRegex(ValueError,'course change'):
            self.check()
        self.request['command']['course']=0.
        with self.assertRaisesRegex(ValueError,'course change'):
            self.check()

    def test_rejects_glancing_contact_between_samples(self):
        self.truth[42:44]=[(18.2,test.RIGHT_M-3.99,test.FORWARD_M-.6),
                          (18.3,test.RIGHT_M-3.99,test.FORWARD_M+.6)]
        with self.assertRaisesRegex(ValueError,'clearance'):
            self.check()

    def test_rejects_loss_of_separation_after_pass(self):
        self.truth[-1]=(21.4,*self.point)
        with self.assertRaisesRegex(ValueError,'clearance'):
            self.check()

    def test_missing_truth_or_displaced_post(self):
        del self.truth[24:30]
        with self.assertRaisesRegex(ValueError,'truth'):
            self.check()
        self.record['east_m']+=3.
        with self.assertRaisesRegex(ValueError,'position'):
            self.check()

    def test_must_resume_tracking(self):
        for row in self.rows:
            if row['sent_s']>=18.:
                row['command']['state']='ACQUIRE'
        with self.assertRaisesRegex(ValueError,'return to tracking'):
            self.check()
