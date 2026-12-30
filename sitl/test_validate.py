"""Small deterministic tests for the landing audit, without PX4 installed."""
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

from validate import approach, contact, tracking_metrics, altitude_response

class Response(unittest.TestCase):
    def setUp(self):
        self.data={'position_setpoint_triplet':{'timestamp':[0],'current.valid':[True],'current.type':[4]},
                   'tecs_status':{'timestamp':list(range(0,20000000,100000)),
                                  'altitude_time_constant':[5.]*200}}
        self.log=SimpleNamespace(initial_parameters={'FW_T_ALT_TC':5.,'FW_LND_THRTC_SC':.2},
                                 get_dataset=lambda name:SimpleNamespace(data=self.data[name]))

    def test_parameter_alone_is_insufficient(self):
        self.assertFalse(altitude_response(self.log,20000000)['matches_requested_scale'])
        self.data['tecs_status']['altitude_time_constant'][100:171]=[1.]*71
        self.assertTrue(altitude_response(self.log,20000000)['matches_requested_scale'])

    def test_incomplete_records_fail(self):
        del self.data['tecs_status']['timestamp'][120:130]
        with self.assertRaisesRegex(ValueError,'TECS'):
            altitude_response(self.log,20000000)


class Tracking(unittest.TestCase):
    def row(self,t,state,d=None):
        return dict(sent_s=t,vision="ambiguous" if state=="LOST" else "tracking",
                    command=dict(state=state,track=[1] if d else None,distance=d,eas=12.),
                    pose=dict(eas=11.))

    def test_only_confirmed_observations_enter_range_error(self):
        rows=[self.row(0,"FOLLOW",51.),self.row(.1,"LOST"),self.row(.3,"ACQUIRE",64.),
              self.row(.8,"FOLLOW",57.)]
        m=tracking_metrics(rows,55.)
        self.assertEqual(m["observed_follow_samples"],2)
        self.assertEqual(m["interruption_to_follow_s"],[.7])
        self.assertEqual(m["follow_mean_signed_error_m"],-1)
        self.assertEqual(m["peak_absolute_follow_error_m"],4)
        self.assertEqual(m["mean_absolute_request_minus_observed_eas_mps"],1.)

    def test_interruption_without_recovery_and_nonfinite_data_fail(self):
        for rows in ([self.row(0,"FOLLOW",51.),self.row(.1,"LOST")],
                     [self.row(0,"FOLLOW",float("nan"))]):
            with self.assertRaises(ValueError):
                tracking_metrics(rows,55.)


class Audit(unittest.TestCase):
    def setUp(self):
        temp=TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.work=Path(temp.name)
        self.review={
            'plan':{'land':[0,0,20],'approach_deg':90,'approach_m':200,'margin_m':2},
            'site':{'landing_height_m':20,'approach_width_m':40,'patch_before_m':15}}
        self.data={
            'position_setpoint_triplet':{
                'timestamp':[1000000],'current.valid':[True],'current.type':[4],
                'previous.valid':[True],'previous.lat':[0],'previous.lon':[-.0018]},
            'vehicle_global_position':{
                'timestamp':[900000,1100000,1200000,1300000],
                'lat':[.01,0,0,0],'lon':[-.003,-.0018,-.0006,0],'alt':[42,36,29,20]}}
        self.log=SimpleNamespace(get_dataset=lambda name:SimpleNamespace(data=self.data[name]))

    def run_check(self):
        return approach(self.log,self.review,self.work)

    def test_only_final_segment_counts(self):
        r=self.run_check()
        self.assertTrue(r['inside_lateral_limit'])
        self.assertEqual(r['ulog_samples'],3)
        self.assertLess(r['previous_point_error_from_tangent_m'],1)
        self.assertEqual(len((self.work/'approach.csv').read_text().splitlines()),4)

    def test_correct_endpoint_does_not_hide_deviation(self):
        self.data['vehicle_global_position']['lat'][2]=.0018
        r=self.run_check()
        self.assertFalse(r['inside_lateral_limit'])
        self.assertGreater(r['peak_abs_cross_track_m'],190)
        self.assertEqual(r['lateral_limit_after_margin_m'],18)

    def test_missing_data_never_passes(self):
        self.data['vehicle_global_position']['timestamp'][3]+=900000
        with self.assertRaisesRegex(ValueError,'Incomplete'):
            self.run_check()

    def test_missing_setpoint_never_passes(self):
        self.data['position_setpoint_triplet']['current.valid'][0]=False
        with self.assertRaisesRegex(ValueError,'LAND'):
            self.run_check()

    def test_slide_cannot_mask_an_early_touchdown(self):
        self.review['site'].update(scatter_m=35.,slide_m=65.)
        self.data['vehicle_global_position_groundtruth']={
            'timestamp':[1100000,1200000,1300000,1400000],'lat':[0]*4,
            'lon':[-.0018,-.0005,-.0001,0],'alt':[40,20,20,20]}
        result=contact(self.log,self.review)
        self.assertFalse(result['inside_touchdown_radius'])
        self.assertTrue(result['inside_slide_limit'])
        self.assertAlmostEqual(result['radial_error_m'],55.66,places=1)

    def test_ground_truth_must_reach_ground(self):
        self.review['site'].update(scatter_m=35.,slide_m=65.)
        self.data['vehicle_global_position_groundtruth']={
            'timestamp':[1100000,1200000,1300000],'lat':[0]*3,
            'lon':[-.0018,-.0005,0],'alt':[40,25,22]}
        with self.assertRaisesRegex(ValueError,'ground contact'):
            contact(self.log,self.review)


class NoRoute(unittest.TestCase):
    def setUp(self):
        self.events=[dict(seq=1,sent_s=10.),dict(seq=2,sent_s=10.1),
                     dict(monotonic_s=10.2,rejected="No local path meets test",sampled_sectors=7,
                          nearest_m=56.,sweep=3)]
        self.phases=[dict(reason='No local route during survey',monotonic_s=10.22),
                     dict(monotonic_s=10.5),dict(monotonic_s=62.)]
        self.fixture=dict(blocked_return=True,survey_seconds=.2,duration_s=10.2)

    def verify(self):
        from validate import review_return
        return review_return(self.events,self.phases,self.events[:2],self.fixture)

    def test_return_requires_evidence(self):
        self.assertEqual(self.verify()['return_confirmation_s'],.28)
        for key,value in [('sampled_sectors',0),('nearest_m',40.),('rejected','clock failure')]:
            before=self.events[2][key]
            self.events[2][key]=value
            with self.assertRaises(ValueError):
                self.verify()
            self.events[2][key]=before

    def test_no_new_sequence_after_rejection(self):
        self.events.append(dict(seq=3,sent_s=10.21))
        with self.assertRaises(ValueError):
            self.verify()

    def test_time_limit_is_not_a_recovery_test(self):
        self.phases[0]['reason']='Survey complete'
        with self.assertRaises(ValueError):
            self.verify()


if __name__=='__main__':
    unittest.main()
