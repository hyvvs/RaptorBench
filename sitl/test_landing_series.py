"""Small tests of the landing audit without a simulator or physical aircraft."""
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import landing_series as series


class Series(unittest.TestCase):
    def setUp(self):
        self.one = dict(ulog_sha256='1',scenario='vertical',contact=(3.,4.),stop=(12.,5.),mission_validation='PASS')
        self.two = dict(ulog_sha256='2',scenario='blocked_return',contact=(0.,-10.),stop=(0.,-1.),mission_validation='PASS')

    def test_radial_errors_are_not_signed_averages(self):
        report = series.summarize([self.one,self.two,dict(self.two,ulog_sha256='3',contact=(0.,3.))])
        self.assertEqual(report['contact']['mean_m'],6.)
        self.assertEqual(report['contact']['median_m'],5.)
        self.assertEqual(report['contact']['worst_m'],10.)
        self.assertEqual(report['contact']['mean_offset_m_east_north'],[1.,-1.])
        self.assertEqual(report['by_scenario'],{'blocked_return':2,'vertical':1})
        self.assertEqual(report['stop']['worst_m'],13.)
        self.assertTrue(report['all_within_precision'])

    def test_threshold_uses_unrounded_contact(self):
        self.two['contact'] = (10.0001,0.)
        report = series.summarize([self.one,self.two])
        self.assertEqual(report['within_precision'],1)
        self.assertFalse(report['all_within_precision'])
        self.assertFalse(report['runs'][1]['within_precision'])
        self.assertFalse(report['series_passed'])

    def test_incomplete_coverage_fails_even_with_accurate_landing(self):
        self.one['mission_validation']='FAIL_OBSTACLE_COVERAGE'
        report=series.summarize([self.one,self.two])
        self.assertTrue(report['all_within_precision'])
        self.assertEqual(report['contact']['mean_m'],7.5)
        self.assertEqual(report['missions_passed'],1)
        self.assertFalse(report['series_passed'])

    def test_repeated_log_cannot_count_as_multiple_trials(self):
        for inputs in ([],[self.one],[self.one,self.one]):
            with self.assertRaises(ValueError):
                series.summarize(inputs)

    def test_require_matching_repeats(self):
        flights=[dict(self.one,ulog_sha256=str(i),scenario=scenario)
                 for i,scenario in enumerate(['weak_track','blocked_return','vertical']*2)]
        for n in (2,3,5):
            with self.assertRaisesRegex(ValueError,'three scenarios'):
                series.summarize(flights[:n],repeated=True)
        self.assertEqual(series.summarize(flights,repeated=True)['within_precision'],6)


class Flight(unittest.TestCase):
    def setUp(self):
        self.truth = dict(timestamp=list(range(100000,1000001,100000)),
                          alt=[490.,489.]+[488.]*8,
                          lat=[47.3962129]*10,
                          lon=[8.5479784]*3+[8.5480]*7)
        self.data = {'vehicle_global_position_groundtruth':self.truth,
                     'vehicle_status':dict(timestamp=[1,1000000],arming_state=[2,1],failsafe=[0,0],nav_state=[3,23,5]),
                     'vehicle_land_detected':dict(landed=[1]),
                     'position_setpoint_triplet':{'timestamp':[1],'current.type':[4],'current.valid':[True]}}
        self.log = SimpleNamespace(dropouts=[],get_dataset=lambda name:SimpleNamespace(data=self.data[name]))
        self.point = dict(first_ground_sample_us=300000,offset_m_east_north=[0.,0.],radial_error_m=0.)

    def test_interpolates_speed_above_surface_before_ground_reset(self):
        vel=dict(timestamp=[240000,260000,280000],z=[-.12,-.08,.005],
                 vx=[2.,4.,0.],vy=[4.,4.,0.],vz=[.6,.8,0.])
        self.data['vehicle_local_position_groundtruth']=vel
        self.assertEqual(series.approach_speed(self.log,300000),
                         dict(height_m=.1,horizontal_mps=5.,down_mps=.7))
        vel['z'][1]=0.
        with self.assertRaisesRegex(ValueError,'airborne'):
            series.approach_speed(self.log,300000)
        vel['timestamp'][0]=100000
        with self.assertRaisesRegex(ValueError,'speed history'):
            series.approach_speed(self.log,300000)

    def test_contact_and_stop_are_separate(self):
        contact,stop = series.positions(self.log,self.point,23)
        self.assertEqual(contact,(0.,0.))
        self.assertGreater(stop[0],1.5)

    def test_rejects_motion_at_log_end(self):
        self.truth['lon'][-1] += .0001
        with self.assertRaisesRegex(ValueError,'settled'):
            series.positions(self.log,self.point,23)

    def test_sih_ground_offset_is_visible_and_must_be_stable(self):
        self.truth['alt'][-7:]=[487.84]*7
        plane={}
        series.positions(self.log,self.point,23,diagnostics=plane)
        self.assertFalse(plane['stop_within_1cm'])
        self.assertEqual(plane['deepest_below_plane_m'],.16)
        for last in (487.81,488.1):
            self.truth['alt'][-1]=last
            with self.assertRaisesRegex(ValueError,'settled'):
                series.positions(self.log,self.point,23)

    def test_rejects_missing_truth_and_arming(self):
        self.truth['timestamp'][-1] += 550000
        with self.assertRaisesRegex(ValueError,'Incomplete SIH'):
            series.positions(self.log,self.point,23)
        self.data['vehicle_status']['arming_state'][-1] = 2
        with self.assertRaisesRegex(ValueError,'disarm'):
            series.positions(self.log,self.point,23)

    def test_rejects_wrong_contact(self):
        self.point['first_ground_sample_us'] += 100000
        with self.assertRaisesRegex(ValueError,'contact'):
            series.positions(self.log,self.point,23)

    def test_requires_passing_audit_and_its_original_log(self):
        with TemporaryDirectory() as path,patch.dict('sys.modules',pyulog=SimpleNamespace(ULog=None)):
            root = Path(path)
            audit = json.loads(Path(__file__).with_name('blocked51.json').read_text())
            fake = root/'log/session/test.ulg'
            fake.parent.mkdir(parents=True)
            fake.write_bytes(b'wrong log')
            for mismatch in ('hash','audit'):
                if mismatch == 'audit':
                    audit.update(validation='FAIL_SLIDE',ulog_sha256=hashlib.sha256(fake.read_bytes()).hexdigest())
                (root/'result.json').write_text(json.dumps(audit))
                with self.assertRaisesRegex(ValueError,'flight audit'):
                    series.read(root)
