"""Verify repeat handling and observation boundaries without launching PX4."""
import unittest

import numpy as np

import test_physics55
import test_startup_health
import test_terrain_report
from test_telemetry56 import duplicate
from ulog_timeline import TopicView


class Coverage(unittest.TestCase):
    def setUp(self):
        self.flight=test_startup_health.Verify()
        self.flight.setUp()
        self.air=self.flight.data['vehicle_air_data']

    def test_arming_both_edges_included_and_counted_only_once(self):
        duplicate(self.air,150)
        duplicate(self.air,80)
        result=self.flight.run_check()['streams']['vehicle_air_data']
        self.assertEqual(result,dict(samples=71,max_gap_ms=100.,identical_repeats_removed=2))
        self.assertEqual(len(self.air['timestamp']),202)
        for i in [80,151]:
            with self.subTest(i=i):
                self.air['timestamp_sample'][i]-=1
                with self.assertRaisesRegex(ValueError,'Conflicting vehicle_air_data.*timestamp_sample'):
                    self.flight.run_check()
                self.air['timestamp_sample'][i]+=1

    def test_duplicates_cannot_cover_gap(self):
        for k,v in self.air.items():
            self.air[k]=np.delete(v,slice(90,94))
        duplicate(self.air,89)
        with self.assertRaisesRegex(ValueError,'maximum gap 500000 us'):
            self.flight.run_check()

    def test_trajectory_conflicts_even_outside_interpolation_must_fail(self):
        terrain=test_terrain_report.TerrainReport()
        terrain.setUp()
        expected=terrain.run_check()
        for topic in ['vehicle_local_position','vehicle_global_position',
                      'vehicle_global_position_groundtruth']:
            with self.subTest(topic=topic):
                data=terrain.log.get_dataset(topic).data
                orig=data.copy()
                data['timestamp_sample']=data['timestamp'].copy()
                duplicate(data,1)
                result=terrain.run_check()
                self.assertEqual(result,dict(expected,identical_repeats_removed={topic:1}))
                data['timestamp_sample'][1]-=1
                with self.assertRaisesRegex(ValueError, 'Conflicting .*timestamp_sample at 100000 us'):
                    terrain.run_check()
                data.clear()
                data.update(orig)

    def test_loiter_altitude_and_servo_source_conflicts_retained(self):
        for topic,field in [('position_setpoint_triplet','current.alt'),
                            ('actuator_servos','timestamp_sample')]:
            with self.subTest(topic=topic):
                f=test_physics55.Flight()
                data=f.topics[topic].data
                data[field]=data['timestamp'].copy()
                duplicate(data,1)
                data[field][1]-=1
                with self.assertRaisesRegex(ValueError, 'Conflicting '+topic+' timestamp in '+field):
                    TopicView(f).read(topic)
