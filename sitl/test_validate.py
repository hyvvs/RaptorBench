"""Small deterministic tests for the landing audit, without PX4 installed."""
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

from validate import approach, contact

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

if __name__=='__main__':
    unittest.main()
